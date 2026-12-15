use core::sync::atomic::AtomicU32;
use core::sync::atomic::Ordering;

use super::receiver::{RcChannels, Receiver};
use crate::state::FlightMode;
use crate::state::SYSTEM;
use crate::state::State;
use crate::sync::FILTER_CUTOFFS;
use crate::sync::LAST_SMP;
use crate::sync::PING_SIGNAL;
use crate::sync::PidTune;
use crate::sync::STREAM_ATOMICBOOL;
use crate::sync::TUNE_DIRTY;
use crate::sync::TUNING_CHANNEL;
use crate::sync::TunAck;
use crate::types::Rates;
use crate::{boards::UartRead, sync::PID_VALS};
use crc::{CRC_8_DVB_S2, Crc};
use crsf::{Packet, PacketAddress, PacketParser, RcChannels as RawChannels};
use defmt::println;
use strum::FromRepr;

pub struct CrsfReceiver<U: UartRead> {
    uart: U,
    framer: CrsfFramer,
    buf: [u8; READ_CHUNK],
}

/// Kleinere leesblokken dan 64 bytes: de framer hoeft dan niet op een volgend
/// frame te wachten voordat hij het huidige kan afleveren.
const READ_CHUNK: usize = 32;

/// Eigen CRSF-framer. De `crsf`-crate parser (2.0.1) popt altijd 64 bytes per
/// frame, ook bij korte frames; daardoor raakt de stream uit sync. Deze framer
/// zoekt de address-byte, wacht op de volledige lengte en valideert de CRC,
/// en geeft daarna precies één frame aan de crate-parser.
struct CrsfFramer {
    buf: [u8; 512],
    len: usize,
}

impl CrsfFramer {
    fn new() -> Self {
        Self {
            buf: [0; 512],
            len: 0,
        }
    }

    fn push(&mut self, bytes: &[u8]) {
        crate::sync::RC_BYTES.fetch_add(bytes.len() as u32, Ordering::Relaxed);
        let space = self.buf.len() - self.len;
        let n = bytes.len().min(space);
        self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
        self.len += n;
        if n < bytes.len() {
            // Framer liep vol; tel als fout en laat de rest vallen.
            crate::sync::RC_BAD.fetch_add(1, Ordering::Relaxed);
        }
        crate::sync::RC_MAX_BACKLOG.fetch_max(self.len as u32, Ordering::Relaxed);
    }

    fn next(&mut self, out: &mut [u8; 64]) -> Option<usize> {
        loop {
            let start = match self.buf[..self.len]
                .iter()
                .position(|&b| PacketAddress::from_u8(b).is_some())
            {
                Some(s) => s,
                None => {
                    self.len = 0;
                    return None;
                }
            };

            if start > 0 {
                self.buf.copy_within(start..self.len, 0);
                self.len -= start;
            }
            if self.len < 2 {
                return None;
            }

            let len_byte = self.buf[1] as usize;
            if !(2..=62).contains(&len_byte) {
                self.buf.copy_within(1..self.len, 0);
                self.len -= 1;
                continue;
            }

            let total = 2 + len_byte;
            if self.len < total {
                return None;
            }

            let crc = self.buf[total - 1];
            let calculated = Crc::<u8>::new(&CRC_8_DVB_S2).checksum(&self.buf[2..total - 1]);
            if crc != calculated {
                // Valse sync; schuif één byte op en zoek opnieuw.
                crate::sync::RC_BAD.fetch_add(1, Ordering::Relaxed);
                self.buf.copy_within(1..self.len, 0);
                self.len -= 1;
                continue;
            }

            out[..total].copy_from_slice(&self.buf[..total]);
            self.buf.copy_within(total..self.len, 0);
            self.len -= total;
            return Some(total);
        }
    }
}

#[derive(Debug, defmt::Format)]
pub enum CrsfError<E> {
    Uart(E),
}

impl<U: UartRead> CrsfReceiver<U> {
    pub fn new(uart: U) -> Self {
        Self {
            uart,
            framer: CrsfFramer::new(),
            buf: [0; READ_CHUNK],
        }
    }
}

#[derive(Debug, PartialEq, Clone, Copy, FromRepr)]
#[repr(u16)]
pub enum TuningCmd {
    Postcard = 0x7F00,
    StreamOn = 0x7F01,
    StreamOff = 0x7F02,
    Ping = 0x7F03,
}

#[derive(Debug, Clone, Copy, serde::Deserialize)]
pub enum TuneMsg {
    SetPid { axis: u8, kp: f32, ki: f32, kd: f32 },
    SetFilter { gyro: f32, lpf1: f32, lpf2: f32 },
}

impl<U: UartRead> Receiver for CrsfReceiver<U> {
    type Error = CrsfError<U::Error>;
    async fn receive(&mut self) -> Result<RcChannels, Self::Error> {
        loop {
            // Verwerk eerst alles wat al in de framer staat. Zo loopt de
            // buffer niet vol en krijgt de besturing het nieuwste frame.
            let mut latest: Option<RcChannels> = None;
            let mut frame = [0u8; 64];

            while let Some(len) = self.framer.next(&mut frame) {
                let mut parser = PacketParser::<128>::new();
                parser.push_bytes(&frame[..len]);
                let Some(res) = parser.next_raw_packet() else {
                    continue;
                };
                match res {
                    Ok(raw) => {
                        let data_id = raw.data().get(2);
                        match data_id {
                            Some(0x16) => {
                                let ch = Packet::from_raw(&raw);
                                match ch {
                                    Ok(Packet::RcChannels(ch)) => latest = Some(map_channels(&ch)),
                                    Ok(_) => {}
                                    Err(e) => {
                                        if !SYSTEM.is_armed() {
                                            defmt::warn!("crsf: {}", defmt::Debug2Format(&e))
                                        }
                                    }
                                }
                            }
                            Some(0x7a) => {
                                // Frame: [addr][len][type][dest][orig][func_lo][func_hi][payload..][crc]
                                let b = raw.data();
                                let data = b.split_last();
                                if let Some((crc_ref, body)) = data {
                                    let crc: u8 = *crc_ref;

                                    let calculated_crc =
                                        Crc::<u8>::new(&CRC_8_DVB_S2).checksum(&body[2..]);

                                    if crc == calculated_crc {
                                        LAST_SMP.store(
                                            embassy_time::Instant::now().as_millis() as u32,
                                            core::sync::atomic::Ordering::Relaxed,
                                        );
                                        if body.len() >= 7 {
                                            let func = u16::from_le_bytes([body[5], body[6]]);
                                            match TuningCmd::from_repr(func) {
                                                Some(TuningCmd::Postcard) => {
                                                    let msg = match postcard::from_bytes::<TuneMsg>(
                                                        &body[7..],
                                                    ) {
                                                        Ok(msg) => msg,
                                                        Err(e) => {
                                                            defmt::warn!(
                                                                "crsf: postcard decode mislukt: {}",
                                                                defmt::Debug2Format(&e)
                                                            );
                                                            continue;
                                                        }
                                                    };

                                                    match msg {
                                                        TuneMsg::SetPid { axis, kp, ki, kd } => {
                                                            let idx = axis as usize;
                                                            let axis_ok = idx < PID_VALS.len();
                                                            let armed =
                                                                SYSTEM.get_state() == State::Armed;
                                                            let ok = axis_ok && !armed;

                                                            if !axis_ok {
                                                                defmt::warn!(
                                                                    "crsf: SetPid as buiten bereik: {}",
                                                                    axis
                                                                );
                                                            } else if armed {
                                                                defmt::warn!(
                                                                    "crsf: SetPid genegeerd (armed), as: {}",
                                                                    axis
                                                                );
                                                            }

                                                            let current_vals = if ok {
                                                                PID_VALS[idx].set(PidTune {
                                                                    kp,
                                                                    ki,
                                                                    kd,
                                                                });
                                                                TUNE_DIRTY
                                                                    .store(true, Ordering::Release);

                                                                PID_VALS[idx].get()
                                                            } else {
                                                                PidTune { kp, ki, kd }
                                                            };
                                                            let ack = TunAck::Pid {
                                                                axis,
                                                                kp: current_vals.kp,
                                                                ki: current_vals.ki,
                                                                kd: current_vals.kd,
                                                                ok,
                                                            };
                                                            if TUNING_CHANNEL.try_send(ack).is_err()
                                                            {
                                                                defmt::warn!(
                                                                    "tunack dropped (channel full)"
                                                                );
                                                            }
                                                        }
                                                        TuneMsg::SetFilter { gyro, lpf1, lpf2 } => {
                                                            // TODO To be further implemented
                                                            // for (slot, v) in FILTER_CUTOFFS
                                                            //     .iter()
                                                            //     .zip([gyro, lpf1, lpf2])
                                                            // {
                                                            //     slot.set(v);
                                                            // }
                                                            // TUNE_DIRTY
                                                            //     .store(true, Ordering::Release);
                                                            defmt::warn!(
                                                                "crsf: SetFilter genegeerd (niet live): gyro {}, lpf1 {}, lpf2 {}",
                                                                gyro,
                                                                lpf1,
                                                                lpf2
                                                            );

                                                            let ack = TunAck::Filter {
                                                                gyro: FILTER_CUTOFFS[0].get(),
                                                                lpf1: FILTER_CUTOFFS[1].get(),
                                                                lpf2: FILTER_CUTOFFS[2].get(),
                                                                ok: false,
                                                            };

                                                            if TUNING_CHANNEL.try_send(ack).is_err()
                                                            {
                                                                defmt::warn!(
                                                                    "tunack dropped (channel full)"
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                                Some(TuningCmd::StreamOn) => {
                                                    STREAM_ATOMICBOOL.store(
                                                        true,
                                                        core::sync::atomic::Ordering::Relaxed,
                                                    );
                                                }
                                                Some(TuningCmd::StreamOff) => {
                                                    STREAM_ATOMICBOOL.store(
                                                        false,
                                                        core::sync::atomic::Ordering::Relaxed,
                                                    );
                                                }
                                                Some(TuningCmd::Ping) => {
                                                    let payload_len = body.len() - 7;
                                                    if payload_len <= 8 {
                                                        let mut buf = [0u8; 8];
                                                        buf[..payload_len]
                                                            .copy_from_slice(&body[7..]);
                                                        PING_SIGNAL.signal((body.len() - 7, buf));
                                                    }
                                                }
                                                None => {
                                                    defmt::warn!(
                                                        "crsf: onbekende sub-id: {:#06x}",
                                                        func
                                                    );
                                                }
                                            }
                                        }
                                    } else {
                                        defmt::warn!(
                                            "crsf: Crc does not match in cusom calls: crc: {}, calculated_crc: {}",
                                            crc,
                                            calculated_crc
                                        );
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                    Err(e) => {
                        crate::sync::RC_BAD.fetch_add(1, Ordering::Relaxed);
                        if !SYSTEM.is_armed() {
                            defmt::warn!("CRSF: PacketError: {}", defmt::Debug2Format(&e))
                        }
                    }
                }
            }

            if let Some(ch) = latest {
                return Ok(ch);
            }

            // Geen compleet frame in de buffer: lees een nieuw blok.
            match self.uart.read_exact(&mut self.buf).await {
                Ok(()) => self.framer.push(&self.buf),
                Err(e) => Err(CrsfError::Uart(e))?,
            }
        }
    }
}

// ch1=roll, ch2=pitch, ch3=thr, ch4=yaw (AETR), ch5=mode(SA),
// ch9=arm(SE)
fn map_channels(raw: &RawChannels) -> RcChannels {
    let roll = norm_stick(raw[0]);
    let pitch = norm_stick(raw[1]);
    let throttle = ((raw[2] as f32 - 172.0) / (1811.0 - 172.0)).clamp(0.0, 1.0);
    let yaw = norm_stick(raw[3]);

    // switches
    let armed = raw[8] > 1500;
    let mode = if raw[4] > 1500 {
        FlightMode::Rate
    } else {
        FlightMode::Angle
    };

    RcChannels {
        rates: Rates { roll, pitch, yaw },
        throttle,
        armed,
        mode,
    }
}

fn norm_stick(v: u16) -> f32 {
    let span = 1811.0 - 992.0;
    ((v as f32 - 992.0) / span).clamp(-1.0, 1.0)
}

pub(crate) fn build_frame(addr: u8, frame_type: u8, payload: &[u8]) -> ([u8; 64], usize) {
    let mut buf = [0; 64];
    let payload_len = payload.len();
    buf[0] = addr;
    buf[1] = payload_len as u8 + 2;
    buf[2] = frame_type;
    buf[3..3 + payload_len].copy_from_slice(payload);
    buf[3 + payload_len] = Crc::<u8>::new(&CRC_8_DVB_S2).checksum(&buf[2..3 + payload_len]);
    (buf, 4 + payload_len)
}
