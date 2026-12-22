#!/usr/bin/env python3
"""Analyse the same D-term filter chain as the Rust firmware.

This mirrors src/filters/dterm_filter.rs:
  1. discrete PT1: y[n] = y[n-1] + alpha * (x[n] - y[n-1])
     with alpha = 2*pi*f_lpf1/fs
  2. biquad low-pass following biquad-rs Coefficients::from_params(Type::LowPass, ...)
     with Q = 1/sqrt(2) (Butterworth)

Pure standard library on purpose, so no extra Python packages are needed.
"""

from __future__ import annotations

import argparse
import cmath
import math
from dataclasses import dataclass


@dataclass
class Biquad:
    a1: float
    a2: float
    b0: float
    b1: float
    b2: float
    s1: float = 0.0
    s2: float = 0.0

    @classmethod
    def lowpass(cls, fs: float, f0: float, q: float) -> "Biquad":
        # biquad-rs::from_params normalizes by fs/2, then uses omega = pi * normalized.
        normalized = 2.0 * f0 / fs
        omega = math.pi * normalized
        omega_s = math.sin(omega)
        omega_c = math.cos(omega)
        alpha = omega_s / (2.0 * q)
        b0 = (1.0 - omega_c) / 2.0
        b1 = 1.0 - omega_c
        b2 = (1.0 - omega_c) / 2.0
        a0 = 1.0 + alpha
        a1 = -2.0 * omega_c
        a2 = 1.0 - alpha
        div = 1.0 / a0
        return cls(
            a1=a1 * div,
            a2=a2 * div,
            b0=b0 * div,
            b1=b1 * div,
            b2=b2 * div,
        )

    def run(self, x: float) -> float:
        out = self.s1 + self.b0 * x
        self.s1 = self.s2 + self.b1 * x - self.a1 * out
        self.s2 = self.b2 * x - self.a2 * out
        return out

    def response(self, z_inv: complex) -> complex:
        return (self.b0 + self.b1 * z_inv + self.b2 * z_inv * z_inv) / (
            1.0 + self.a1 * z_inv + self.a2 * z_inv * z_inv
        )


class DtermFilterModel:
    def __init__(self, fs: float, lpf1_hz: float, lpf2_hz: float, q: float) -> None:
        self.fs = fs
        self.lpf1_hz = lpf1_hz
        self.lpf2_hz = lpf2_hz
        self.alpha = 2.0 * math.pi * lpf1_hz / fs
        self.biquad = Biquad.lowpass(fs, lpf2_hz, q)
        self.prev_pt1 = 0.0

    def reset(self) -> None:
        self.prev_pt1 = 0.0
        self.biquad.s1 = 0.0
        self.biquad.s2 = 0.0

    def run(self, x: float) -> float:
        pt1 = self.prev_pt1 + self.alpha * (x - self.prev_pt1)
        self.prev_pt1 = pt1
        return self.biquad.run(pt1)

    def response(self, freq_hz: float) -> complex:
        omega = 2.0 * math.pi * freq_hz / self.fs
        z_inv = cmath.exp(-1j * omega)
        h_pt1 = self.alpha / (1.0 - (1.0 - self.alpha) * z_inv)
        return h_pt1 * self.biquad.response(z_inv)


def unwrap_phase(phases: list[float]) -> list[float]:
    out = [phases[0]]
    for phase in phases[1:]:
        prev = out[-1]
        while phase - prev > math.pi:
            phase -= 2.0 * math.pi
        while phase - prev < -math.pi:
            phase += 2.0 * math.pi
        out.append(phase)
    return out


def frequency_table(
    model: DtermFilterModel, freqs: list[float]
) -> dict[float, tuple[float, float, float]]:
    # Dense grid is used for group delay so numerical phase differences stay clean.
    grid = []
    n = 4000
    for i in range(1, n + 1):
        grid.append((model.fs / 2.0) * i / n)

    responses = [model.response(f) for f in grid]
    magnitudes = [abs(h) for h in responses]
    phases = unwrap_phase([cmath.phase(h) for h in responses])
    dw = 2.0 * math.pi * (grid[1] - grid[0]) / model.fs
    group_delays = []
    for i in range(len(grid)):
        if i == 0:
            dphi = phases[1] - phases[0]
            domega = dw
        elif i == len(grid) - 1:
            dphi = phases[-1] - phases[-2]
            domega = dw
        else:
            dphi = phases[i + 1] - phases[i - 1]
            domega = 2.0 * dw
        group_delays.append(-dphi / domega / model.fs * 1000.0)  # ms

    result = {}
    for f in freqs:
        idx = max(0, min(len(grid) - 1, round(f / grid[-1] * (len(grid) - 1))))
        h = responses[idx]
        gain_db = 20.0 * math.log10(max(abs(h), 1e-12))
        phase_deg = math.degrees(cmath.phase(h))
        result[f] = (gain_db, phase_deg, group_delays[idx])
    return result


def quick_metrics(
    fs: float, lpf1: float, lpf2: float, q: float, throttle: float = 0.5
) -> dict[str, float]:
    """Compact metrics used by the sweep mode."""
    model = DtermFilterModel(fs, lpf1, lpf2, q)

    def delay_ms(freq: float) -> float:
        df = 0.25
        h1 = model.response(max(0.01, freq - df))
        h2 = model.response(freq + df)
        dphi = cmath.phase(h2) - cmath.phase(h1)
        while dphi > math.pi:
            dphi -= 2.0 * math.pi
        while dphi < -math.pi:
            dphi += 2.0 * math.pi
        dw = 2.0 * math.pi * (2.0 * df) / fs
        return -dphi / dw / fs * 1000.0

    ref_db = 20.0 * math.log10(max(abs(model.response(10.0)), 1e-12))

    def gain_at(freq: float) -> float:
        return 20.0 * math.log10(max(abs(model.response(freq)), 1e-12))

    step = step_response(model, duration_s=0.02)
    return {
        "delay50_ms": delay_ms(50.0),
        "delay100_ms": delay_ms(100.0),
        "atten500_db": ref_db - gain_at(500.0),
        "atten1000_db": ref_db - gain_at(1000.0),
        "settle2_ms": step["settle_2pct_ms"],
        "t95_ms": step["t95_ms"],
        "overshoot_pct": step["overshoot_pct"],
    }


def dynamic_cutoff(lpf1_min: float, lpf1_max: float, expo: float, throttle: float) -> float:
    t = min(1.0, max(0.0, throttle))
    expof = min(1.0, max(0.0, expo / 10.0))
    curve = t * (1.0 - t) * expof + t
    return lpf1_min + (lpf1_max - lpf1_min) * curve


def run_sweep(
    fs: float,
    lpf2: float,
    q: float,
    throttle: float,
    max_delay_ms: float | None,
    min_atten_db: float | None,
    top: int,
) -> None:
    mins = [50.0, 75.0, 100.0, 125.0]
    maxs = [125.0, 150.0, 200.0, 250.0]
    lpf2s = [150.0, 200.0, 250.0, 300.0]
    expos = [0.0, 5.0, 10.0]

    candidates = []
    for lpf1_min in mins:
        for lpf1_max in maxs:
            if lpf1_max < lpf1_min:
                continue
            for expo in expos:
                eff = dynamic_cutoff(lpf1_min, lpf1_max, expo, throttle)
                for lpf2_hz in lpf2s:
                    m = quick_metrics(fs, eff, lpf2_hz, q, throttle)
                    if max_delay_ms is not None and m["delay50_ms"] > max_delay_ms:
                        continue
                    if min_atten_db is not None and m["atten500_db"] < min_atten_db:
                        continue
                    candidates.append(
                        (lpf1_min, lpf1_max, expo, lpf2_hz, eff, m)
                    )

    if not candidates:
        print("Geen kandidaten binnen de opgegeven grenzen.")
        return

    # Pareto-front op lage latency (delay50) en hoge 500Hz-demping.
    frontier = []
    for i, cand in enumerate(candidates):
        _, _, _, _, _, mi = cand
        dominated = False
        for j, other in enumerate(candidates):
            if i == j:
                continue
            mj = other[5]
            if (
                mj["delay50_ms"] <= mi["delay50_ms"]
                and mj["atten500_db"] >= mi["atten500_db"]
                and (
                    mj["delay50_ms"] < mi["delay50_ms"]
                    or mj["atten500_db"] > mi["atten500_db"]
                )
            ):
                dominated = True
                break
        if not dominated:
            frontier.append(cand)

    frontier.sort(key=lambda c: c[5]["delay50_ms"])
    print(
        f"Sweep (throttle={throttle:.2f}, fs={fs:.1f}, Q={q:.3f}); "
        f"Pareto-front op delay50 vs atten500, {len(frontier)} punten:"
    )
    print(
        f"{'min':>5} {'max':>5} {'expo':>5} {'lpf2':>5} "
        f"{'cut@t':>7} {'d50ms':>6} {'d100ms':>6} {'att500':>7} "
        f"{'att1k':>6} {'settle2':>7} {'t95ms':>6}"
    )
    for lpf1_min, lpf1_max, expo, lpf2_hz, eff, m in frontier[:top]:
        print(
            f"{lpf1_min:5.0f} {lpf1_max:5.0f} {expo:5.1f} {lpf2_hz:5.0f} "
            f"{eff:7.1f} {m['delay50_ms']:6.2f} {m['delay100_ms']:6.2f} "
            f"{m['atten500_db']:7.1f} {m['atten1000_db']:6.1f} "
            f"{m['settle2_ms']:7.2f} {m['t95_ms']:6.2f}"
        )


def step_response(model: DtermFilterModel, duration_s: float = 0.05) -> dict[str, float]:
    model.reset()
    n = int(duration_s * model.fs)
    ys = []
    for _ in range(n):
        ys.append(model.run(1.0))

    final = ys[-1]
    peak = max(ys)
    overshoot = max(0.0, (peak - 1.0) * 100.0)

    def first_time_at(level: float) -> float:
        for i, y in enumerate(ys):
            if y >= level:
                return i / model.fs * 1000.0
        return n / model.fs * 1000.0

    def settling_time(band: float) -> float:
        last_out = 0
        for i, y in enumerate(ys):
            if abs(y - 1.0) > band:
                last_out = i
        return (last_out + 1) / model.fs * 1000.0

    return {
        "final": final,
        "peak": peak,
        "overshoot_pct": overshoot,
        "t10_ms": first_time_at(0.1),
        "t90_ms": first_time_at(0.9),
        "t95_ms": first_time_at(0.95),
        "t99_ms": first_time_at(0.99),
        "settle_2pct_ms": settling_time(0.02),
        "settle_5pct_ms": settling_time(0.05),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fs", type=float, default=3401.8464, help="PID/sample rate in Hz")
    parser.add_argument("--lpf1", type=float, default=150.0, help="static PT1 cutoff in Hz")
    parser.add_argument("--lpf1-min", type=float, help="dynamic PT1 min cutoff in Hz")
    parser.add_argument("--lpf1-max", type=float, help="dynamic PT1 max cutoff in Hz")
    parser.add_argument("--expo", type=float, default=5.0, help="dynamic curve expo (0..10)")
    parser.add_argument("--throttle", type=float, default=0.0, help="throttle for dynamic cutoff (0..1)")
    parser.add_argument("--lpf2", type=float, default=250.0, help="biquad cutoff in Hz")
    parser.add_argument("--q", type=float, default=1.0 / math.sqrt(2.0), help="biquad Q")
    parser.add_argument("--sweep", action="store_true", help="scan min/max/expo/lpf2 combinations")
    parser.add_argument("--sweep-throttle", type=float, default=0.5)
    parser.add_argument("--max-delay-ms", type=float)
    parser.add_argument("--min-atten-db", type=float)
    parser.add_argument("--sweep-top", type=int, default=25)
    args = parser.parse_args()

    if args.sweep:
        run_sweep(
            args.fs,
            args.lpf2,
            args.q,
            args.sweep_throttle,
            args.max_delay_ms,
            args.min_atten_db,
            args.sweep_top,
        )
        return

    lpf1 = args.lpf1
    dynamic_desc = ""
    if args.lpf1_min is not None and args.lpf1_max is not None:
        t = min(1.0, max(0.0, args.throttle))
        expo = min(1.0, max(0.0, args.expo / 10.0))
        curve = t * (1.0 - t) * expo + t
        lpf1 = args.lpf1_min + (args.lpf1_max - args.lpf1_min) * curve
        dynamic_desc = (
            f" (dynamic min={args.lpf1_min:g} max={args.lpf1_max:g} "
            f"expo={args.expo:g} throttle={t:.2f})"
        )

    model = DtermFilterModel(args.fs, lpf1, args.lpf2, args.q)
    freqs = [10, 20, 50, 100, 150, 200, 250, 500, 1000]
    table = frequency_table(model, freqs)
    step = step_response(model)

    print(
        f"fs={args.fs:.2f} Hz  LPF1(PT1)={lpf1:.2f} Hz{dynamic_desc}  "
        f"LPF2(biquad)={args.lpf2:g} Hz  Q={args.q:.4f}"
    )
    print("\nFrequency response / group delay:")
    print(f"{'freq Hz':>8}  {'gain dB':>9}  {'phase deg':>10}  {'delay ms':>9}")
    for f in freqs:
        gain, phase, delay = table[f]
        print(f"{f:8.1f}  {gain:9.2f}  {phase:10.2f}  {delay:9.3f}")

    print("\nStep response:")
    for key, value in step.items():
        print(f"  {key:15s}: {value:.4f}")

    print("\nAttenuation vs low-frequency passband (using 10 Hz as reference):")
    ref = table[10][0]
    for f in [100, 150, 200, 250, 500, 1000]:
        print(f"  {f:5g} Hz: {table[f][0] - ref:7.2f} dB")


if __name__ == "__main__":
    main()
