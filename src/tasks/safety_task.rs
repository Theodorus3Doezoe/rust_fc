use core::sync::atomic::Ordering;
use embassy_time::{Duration, Ticker};

use crate::sync::IMU_ALIVE;
#[embassy_executor::task]
pub async fn safety() {
    let mut ticker = Ticker::every(Duration::from_millis(5));

    loop {
        ticker.next().await;
        if !IMU_ALIVE.swap(false, Ordering::Relaxed) {
            defmt::warn!("No imu int received");
        }
    }
}
