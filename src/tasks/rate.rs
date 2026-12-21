use core::sync::atomic::Ordering;

use crate::sync::{
    CONTROL_SAMPLE_SIGNAL, MISSED_CONTROL_TICKS, RATE_SAMPLES,
};

/// Minimale baseline: wacht op control-samples en meet alleen de handoff.
#[embassy_executor::task]
pub async fn rate_task() {
    let mut last_seq: Option<u32> = None;

    loop {
        let sample = CONTROL_SAMPLE_SIGNAL.wait().await;

        if let Some(last) = last_seq {
            let delta = sample.seq.wrapping_sub(last);
            if delta > 1 {
                MISSED_CONTROL_TICKS.fetch_add(delta - 1, Ordering::Relaxed);
            }
        }
        last_seq = Some(sample.seq);
        RATE_SAMPLES.fetch_add(1, Ordering::Relaxed);

        // Houd de gyro-waarde in leven zonder verder control-werk.
        let _ = sample.gyro;
    }
}
