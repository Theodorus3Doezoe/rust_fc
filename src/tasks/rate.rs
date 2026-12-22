use core::sync::atomic::Ordering;

use embassy_time::Instant;

use crate::{
    config::{Frame, frame},
    controllers::rate_pid::RatePID,
    state::{SYSTEM, State},
    sync::{
        AtomicF32, AtomicPid, AtomicRates, CONTROL_SAMPLE_SIGNAL, ESC_RAW_SAMPLES, INPUT_TS_US,
        MAX_INPUT_AGE_US, MAX_SP_AGE_US, MISSED_CONTROL_TICKS, RATE_COMPUTE_SUM_US,
        RATE_MAX_COMPUTE_US, RATE_SAMPLES, RATE_SLOW_UPDATES, SP_TS_US, Sender,
    },
    types::{ControlSample, Rates},
};

#[cfg(feature = "motor-bench")]
use crate::sync::MOTOR_BENCH_STOP;

struct RateContext {
    frame: frame::Concrete,
    rate_pids: RatePID,
    rate_setpoints: &'static AtomicRates,
    throttle: &'static AtomicF32,
    rate_dt: f32,
    cycles_per_us: u32,
    last_seq: Option<u32>,
    telem_tx: Sender<'static, (usize, u64)>,
    #[cfg(feature = "motor-bench")]
    motor_bench_start: Option<Instant>,
}

impl RateContext {
    /// Volledige per-sample rate-hotpath in RAM, zodat flash-layout/cache geen
    /// invloed heeft op de rate-timing.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn handle_sample(&mut self, sample: ControlSample) {
        let start_cycles = cortex_m::peripheral::DWT::cycle_count();

        if let Some(last) = self.last_seq {
            let delta = sample.seq.wrapping_sub(last);
            if delta > 1 {
                MISSED_CONTROL_TICKS.fetch_add(delta - 1, Ordering::Relaxed);
            }
        }
        self.last_seq = Some(sample.seq);
        RATE_SAMPLES.fetch_add(1, Ordering::Relaxed);

        match SYSTEM.get_state() {
            State::Armed => {
                let sp = self.rate_setpoints.get();
                let now_us = Instant::now().as_micros() as u32;
                let sp_ts = SP_TS_US.load(Ordering::Relaxed);
                if sp_ts != 0 {
                    MAX_SP_AGE_US.fetch_max(now_us.wrapping_sub(sp_ts), Ordering::Relaxed);
                }
                let in_ts = INPUT_TS_US.load(Ordering::Relaxed);
                if in_ts != 0 {
                    MAX_INPUT_AGE_US.fetch_max(now_us.wrapping_sub(in_ts), Ordering::Relaxed);
                }
                let throttle_now = self.throttle.get();
                let pid = self
                    .rate_pids
                    .update(sp, sample.gyro, self.rate_dt, throttle_now);
                let _ = self.frame.apply(throttle_now, pid);
            }
            State::Failsafe => {
                self.rate_pids.reset();
                let _ = self.frame.stop_all();
            }
            State::Disarmed | State::Init => {
                // Bench-testpad: doorloop PID + mixer + DShot met nul-input.
                // Met `motor-bench`: eerst 1 s throttle 0 zodat de ESC's kunnen
                // armen, daarna langzaam ramp naar 15% throttle (PROPS ERAF!).
                #[cfg(feature = "motor-bench")]
                let bench_throttle = {
                    if MOTOR_BENCH_STOP.load(Ordering::Acquire) {
                        0.0
                    } else {
                        let now = Instant::now();
                        let start = *self.motor_bench_start.get_or_insert(now);
                        let elapsed_us = now.duration_since(start).as_micros();
                        if elapsed_us < 1_000_000 {
                            0.0
                        } else {
                            let ramp =
                                ((elapsed_us - 1_000_000) as f32 / 1_000_000.0).min(1.0);
                            ramp * 0.15
                        }
                    }
                };
                #[cfg(not(feature = "motor-bench"))]
                let bench_throttle = 0.0;

                self.rate_pids.reset();
                let pid = self
                    .rate_pids
                    .update(Rates::default(), sample.gyro, self.rate_dt, bench_throttle);
                let _ = self.frame.apply(bench_throttle, pid);
            }
        }

        // DShot-telemetrie altijd pollen en offloaden naar esc_task.
        let raw_telemetry = self.frame.poll_telemetry();
        for (index, raw_opt) in raw_telemetry.iter().enumerate() {
            if let Some(raw) = raw_opt {
                ESC_RAW_SAMPLES.fetch_add(1, Ordering::Relaxed);
                let _ = self.telem_tx.try_send((index, *raw));
            }
        }

        let elapsed_cycles =
            cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start_cycles);
        let compute_us = elapsed_cycles / self.cycles_per_us;
        RATE_MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
        if compute_us > 30 {
            RATE_SLOW_UPDATES.fetch_add(1, Ordering::Relaxed);
        }
        RATE_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);
    }
}

/// Rate-loop: PID + mixer + DShot-actuatie.
///
/// In `Disarmed` draait dezelfde control-pipeline met nul-setpoints en
/// throttle 0, zodat de timing van PID/mixer/DShot op de bench gemeten kan
/// worden zonder motoroutput.
#[embassy_executor::task]
pub async fn rate_task(
    frame: frame::Concrete,
    rate_setpoints: &'static AtomicRates,
    throttle: &'static AtomicF32,
    telem_tx: Sender<'static, (usize, u64)>,
    control_rate_hz: f32,
) {
    let rate_dt = 1.0 / control_rate_hz;
    let pid_conf = AtomicPid::pid_configs(control_rate_hz);
    let rate_pids =
        RatePID::new(pid_conf[0], pid_conf[1], pid_conf[2]).expect("Pid config invalid");

    let mut ctx = RateContext {
        frame,
        rate_pids,
        rate_setpoints,
        throttle,
        rate_dt,
        cycles_per_us: (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1),
        last_seq: None,
        telem_tx,
        #[cfg(feature = "motor-bench")]
        motor_bench_start: None,
    };

    loop {
        let sample = CONTROL_SAMPLE_SIGNAL.wait().await;
        #[cfg(feature = "rate-solo")]
        cortex_m::interrupt::free(|_| ctx.handle_sample(sample));
        #[cfg(not(feature = "rate-solo"))]
        ctx.handle_sample(sample);
    }
}
