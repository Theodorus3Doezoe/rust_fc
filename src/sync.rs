//types for Imu queue
use crate::{
    config::pid::{self, I_LIMIT, PidGains},
    controllers::pid_controller::PidConfig,
    types::{ControlSample, ImuBurst, Rates},
};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use embassy_sync::signal::Signal;
use embassy_sync::{
    blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex},
    channel::Channel,
};
use heapless::spsc::{Consumer, Producer, Queue};

pub static PING_SIGNAL: Signal<CriticalSectionRawMutex, (usize, [u8; 8])> = Signal::new();

pub static CONTROL_SAMPLE_SIGNAL: Signal<CriticalSectionRawMutex, ControlSample> = Signal::new();
pub static MISSED_CONTROL_TICKS: AtomicU32 = AtomicU32::new(0);
pub static IMU_ALIVE: AtomicBool = AtomicBool::new(false);
/// Aantal keren dat de rate-task een IMU-burst heeft afgerond (diagnose).
pub static IMU_TICKS: AtomicU32 = AtomicU32::new(0);
/// Hoe vaak de 500 µs INT-watchdog afliep.
pub static INT_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
pub static IMU_LATE_READS: AtomicU32 = AtomicU32::new(0);
/// Maximale compute-tijd van de IMU-taak (filters + queue/signal, na de read) in µs.
pub static IMU_MAX_COMPUTE_US: AtomicU32 = AtomicU32::new(0);
/// Som van de compute-tijd van de IMU-taak (µs), voor de gemiddelde belasting.
pub static IMU_COMPUTE_SUM_US: AtomicU32 = AtomicU32::new(0);
/// Aantal verwerkte IMU-samples in deze sessie (voor IMU_COMPUTE_SUM_US).
pub static IMU_SAMPLES: AtomicU32 = AtomicU32::new(0);
/// Maximale compute-tijd van de rate-taak (PID/mixer/DShot) in µs, per meetinterval.
pub static RATE_MAX_COMPUTE_US: AtomicU32 = AtomicU32::new(0);
/// Aantal rate-samples met een compute-tijd > 30 µs (preemptie-diagnose).
pub static RATE_SLOW_UPDATES: AtomicU32 = AtomicU32::new(0);
/// Maximale tijd van `dyn_notch.process` in µs, per meetinterval.
pub static MAX_DYN_US: AtomicU32 = AtomicU32::new(0);
/// Onderdelen van `dyn_notch.process` (max in µs per meetinterval).
pub static DYN_MAX_ACCUM_US: AtomicU32 = AtomicU32::new(0);
pub static DYN_MAX_ANALYSIS_US: AtomicU32 = AtomicU32::new(0);
pub static DYN_MAX_POWER_US: AtomicU32 = AtomicU32::new(0);
pub static DYN_MAX_PEAKS_US: AtomicU32 = AtomicU32::new(0);
pub static DYN_MAX_TRACK_US: AtomicU32 = AtomicU32::new(0);
pub static DYN_MAX_APPLY_US: AtomicU32 = AtomicU32::new(0);
/// Hoe vaak de Power- en Peaks-fases draaien.
pub static DYN_POWER_RUNS: AtomicU32 = AtomicU32::new(0);
pub static DYN_PEAKS_RUNS: AtomicU32 = AtomicU32::new(0);
/// Aantal verstuurde notch-requests naar de worker.
pub static DYN_REQUESTS_SENT: AtomicU32 = AtomicU32::new(0);
/// Aantal echte notch-coefficient-updates.
pub static DYN_COEFF_UPDATES: AtomicU32 = AtomicU32::new(0);
/// Snelle check of de worker een response klaar heeft (voorkomt channel-lock per sample).
pub static DYN_RESPONSE_READY: AtomicBool = AtomicBool::new(false);
/// VQF update-tijd (max en som in µs) en aantal updates.
pub static VQF_MAX_US: AtomicU32 = AtomicU32::new(0);
pub static VQF_MAX_GYRO_US: AtomicU32 = AtomicU32::new(0);
pub static VQF_MAX_ACCEL_US: AtomicU32 = AtomicU32::new(0);
pub static VQF_SLOW_UPDATES: AtomicU32 = AtomicU32::new(0);
pub static VQF_COMPUTE_SUM_US: AtomicU32 = AtomicU32::new(0);
pub static VQF_UPDATES: AtomicU32 = AtomicU32::new(0);
/// ESC/DShot-telemetrie-diagnostiek.
pub static ESC_RAW_SAMPLES: AtomicU32 = AtomicU32::new(0);
pub static ESC_DECODED: AtomicU32 = AtomicU32::new(0);
/// Nette stop voor `motor-bench` nadat de quiet-dump is geprint.
#[cfg(feature = "motor-bench")]
pub static MOTOR_BENCH_STOP: AtomicBool = AtomicBool::new(false);
/// Aantal RPM-filter coefficient-updates.
pub static RPM_COEFF_UPDATES: AtomicU32 = AtomicU32::new(0);

// --- Latency-diagnose (per arm-sessie) -------------------------------------
/// Aantal rate-loops in deze sessie.
pub static RATE_SAMPLES: AtomicU32 = AtomicU32::new(0);
/// Som van de compute-tijd per rate-loop (µs), voor de CPU-belasting.
pub static RATE_COMPUTE_SUM_US: AtomicU32 = AtomicU32::new(0);
/// Tijdstip (µs) waarop de receiver voor het laatst een RC-frame zag.
pub static INPUT_TS_US: AtomicU32 = AtomicU32::new(0);
/// Tijdstip (µs) waarop de attitude-taak voor het laatst setpoints zette.
pub static SP_TS_US: AtomicU32 = AtomicU32::new(0);
/// Maximale leeftijd van de RC-input op het moment van actuatie.
pub static MAX_INPUT_AGE_US: AtomicU32 = AtomicU32::new(0);
/// Maximale leeftijd van het rate-setpoint op het moment van actuatie.
pub static MAX_SP_AGE_US: AtomicU32 = AtomicU32::new(0);
/// Geldige RC-frames in deze sessie.
pub static RC_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Bytes van de CRSF-UART gelezen in deze sessie.
pub static RC_BYTES: AtomicU32 = AtomicU32::new(0);
/// Framer-resyncs/CRC-fouten/overflows in deze sessie.
pub static RC_BAD: AtomicU32 = AtomicU32::new(0);
/// Grootste gat tussen twee RC-frames (µs).
pub static RC_MAX_GAP_US: AtomicU32 = AtomicU32::new(0);
/// Tijdstip (µs) van het vorige RC-frame.
pub static RC_LAST_US: AtomicU32 = AtomicU32::new(0);
/// Grootste framer-backlog (bytes).
pub static RC_MAX_BACKLOG: AtomicU32 = AtomicU32::new(0);
/// Aantal attitude-ticks in deze sessie.
pub static ATT_TICKS: AtomicU32 = AtomicU32::new(0);
/// Aantal keren dat de attitude-taak een tick had gemist (en oversloeg).
pub static ATT_LATE: AtomicU32 = AtomicU32::new(0);
/// Aantal RX-linkonderbrekingen in deze sessie.
pub static RX_LOSSES: AtomicU32 = AtomicU32::new(0);
/// Langste RX-onderbreking (µs) in deze sessie.
pub static RX_MAX_LOSS_US: AtomicU32 = AtomicU32::new(0);
/// Totale RX-onderbrekingstijd (µs) in deze sessie.
pub static RX_LOSS_TOTAL_US: AtomicU32 = AtomicU32::new(0);
/// Minimale/maximale servo-output (µs) in deze sessie.
pub static SERVO_MIN_US: AtomicU32 = AtomicU32::new(u32::MAX);
pub static SERVO_MAX_US: AtomicU32 = AtomicU32::new(0);
/// Starttijd (µs) van de huidige arm-sessie.
pub static SESSION_START_US: AtomicU32 = AtomicU32::new(0);
// queue for imu data
// ~18 ms buffer at 6803 Hz; attitude (~486 Hz) drains ~14 samples per tick.
pub const IMU_QUEUE_CAPACITY: usize = 128;
pub type ImuQueue = Queue<ImuBurst, IMU_QUEUE_CAPACITY>;
pub type ImuProducer = Producer<'static, ImuBurst>;
pub type ImuConsumer = Consumer<'static, ImuBurst>;

// atomic for tuning heartbeat
pub static LAST_SMP: AtomicU32 = AtomicU32::new(0);

pub struct AtomicF32(AtomicU32);

impl AtomicF32 {
    pub const fn new(val: f32) -> Self {
        Self(AtomicU32::new(val.to_bits()))
    }

    pub fn set(&self, val: f32) {
        self.0.store(val.to_bits(), Ordering::Relaxed);
    }

    pub fn get(&self) -> f32 {
        f32::from_bits(self.0.load(Ordering::Relaxed))
    }
}

// can have updates while reading could use seqlock
pub struct AtomicRates {
    pub roll: AtomicF32,
    pub pitch: AtomicF32,
    pub yaw: AtomicF32,
}

impl AtomicRates {
    pub const fn new() -> Self {
        Self {
            roll: AtomicF32::new(0.0),
            pitch: AtomicF32::new(0.0),
            yaw: AtomicF32::new(0.0),
        }
    }

    pub fn set(&self, axes: Rates) {
        self.roll.set(axes.roll);
        self.pitch.set(axes.pitch);
        self.yaw.set(axes.yaw);
    }

    pub fn get(&self) -> Rates {
        Rates {
            roll: self.roll.get(),
            pitch: self.pitch.get(),
            yaw: self.yaw.get(),
        }
    }
}

pub struct AtomicPid {
    kp: AtomicF32,
    ki: AtomicF32,
    kd: AtomicF32,
}

// double with in config.rs and should be in types
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct PidTune {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
}

impl AtomicPid {
    pub const fn new(v: PidGains) -> Self {
        Self {
            kp: AtomicF32::new(v.kp),
            ki: AtomicF32::new(v.ki),
            kd: AtomicF32::new(v.kd),
        }
    }

    pub fn set(&self, v: PidTune) {
        self.kp.set(v.kp);
        self.ki.set(v.ki);
        self.kd.set(v.kd);
    }

    pub fn get(&self) -> PidTune {
        PidTune {
            kp: self.kp.get(),
            ki: self.ki.get(),
            kd: self.kd.get(),
        }
    }

    pub fn pid_configs(dterm_sample_rate: f32) -> [PidConfig; 3] {
        let gains = [
            PID_VALS[ROLL_AXIS].get(),
            PID_VALS[PITCH_AXIS].get(),
            PID_VALS[YAW_AXIS].get(),
        ];
        gains.map(|g| PidConfig {
            kp: g.kp,
            ki: g.ki,
            kd: g.kd,
            i_limit: I_LIMIT,
            dterm_lpf1_dyn_min_hz: DTERM_LPF1_DYN_MIN_HZ,
            dterm_lpf1_dyn_max_hz: DTERM_LPF1_DYN_MAX_HZ,
            dterm_lpf1_dyn_expo: DTERM_LPF1_DYN_EXPO,
            dterm_cutoff_lpf2_hz: FILTER_CUTOFFS[LPF2_CUTOFF].get(),
            dterm_sample_rate,
        })
    }
}
pub const ROLL_AXIS: usize = 0;
pub const PITCH_AXIS: usize = 1;
pub const YAW_AXIS: usize = 2;

// struct instead of array?
pub static PID_VALS: [AtomicPid; 3] = [
    AtomicPid::new(pid::ROLL),
    AtomicPid::new(pid::PITCH),
    AtomicPid::new(pid::YAW),
];

pub const GYRO_CUTOFF: usize = 0;
pub const LPF1_CUTOFF: usize = 1;
pub const LPF2_CUTOFF: usize = 2;

pub static FILTER_CUTOFFS: [AtomicF32; 3] = [
    AtomicF32::new(80.0),
    AtomicF32::new(150.0),
    AtomicF32::new(250.0),
];

/// Betaflight-achtige dynamische D-term LPF1 (PT1): cutoff stijgt met throttle.
/// Baseline gekozen met tools/dterm_filter_analysis.py: ~2 ms delay bij idle,
/// ~20 dB demping op 500 Hz bij volle throttle; later tunen met echte gyrodata.
pub const DTERM_LPF1_DYN_MIN_HZ: f32 = 100.0;
pub const DTERM_LPF1_DYN_MAX_HZ: f32 = 200.0;
pub const DTERM_LPF1_DYN_EXPO: f32 = 5.0;

pub static STREAM_ATOMICBOOL: AtomicBool = AtomicBool::new(false);
pub static TUNE_DIRTY: AtomicBool = AtomicBool::new(false);

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub enum TunAck {
    Pid {
        axis: u8,
        kp: f32,
        ki: f32,
        kd: f32,
        ok: bool,
    },
    Filter {
        gyro: f32,
        lpf1: f32,
        lpf2: f32,
        ok: bool,
    },
}

pub static TUNING_CHANNEL: Channel<CriticalSectionRawMutex, TunAck, 4> = Channel::new();

use core::future::poll_fn;
use core::task::Poll;
use embassy_sync::waitqueue::AtomicWaker;
// setpoints from sticks

pub struct SignaledQueue<T, const N: usize> {
    queue: Queue<T, N>,
    waker: AtomicWaker,
}

impl<T, const N: usize> SignaledQueue<T, N> {
    pub const fn new() -> Self {
        Self {
            queue: Queue::new(),
            waker: AtomicWaker::new(),
        }
    }

    pub fn split(&mut self) -> (Sender<'_, T>, Receiver<'_, T>) {
        let (producer, consumer) = self.queue.split();
        (
            Sender {
                producer,
                waker: &self.waker,
            },
            Receiver {
                consumer,
                waker: &self.waker,
            },
        )
    }
}
pub struct Sender<'a, T> {
    producer: Producer<'a, T>,
    waker: &'a AtomicWaker,
}

impl<'a, T> Sender<'a, T> {
    pub fn try_send(&mut self, item: T) -> Result<(), T> {
        let res = self.producer.enqueue(item);
        if res.is_ok() {
            self.waker.wake();
        }
        res
    }
}

pub struct Receiver<'a, T> {
    consumer: Consumer<'a, T>,
    waker: &'a AtomicWaker,
}

impl<'a, T> Receiver<'a, T> {
    pub async fn receive(&mut self) -> T {
        poll_fn(|cx| {
            self.waker.register(cx.waker());

            // 2. Probeer te lezen
            if let Some(item) = self.consumer.dequeue() {
                Poll::Ready(item)
            } else {
                Poll::Pending // 3. Ga slapen
            }
        })
        .await
    }
}
