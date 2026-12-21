use core::sync::atomic::Ordering;

use crate::filters::rpm_filter::{
    compute_notch_coeffs, RpmNotchResponse, RPM_NOTCH_REQUESTS, RPM_NOTCH_RESPONSES,
    RPM_RESPONSE_READY,
};

/// Low-priority worker: berekent RPM-notchcoefficients buiten P0.
#[embassy_executor::task]
pub async fn rpm_worker_task() {
    loop {
        let req = RPM_NOTCH_REQUESTS.receive().await;
        let coeffs = compute_notch_coeffs(req.fs, req.f, req.q);
        RPM_NOTCH_RESPONSES
            .send(RpmNotchResponse {
                slot: req.slot,
                f: req.f,
                coeffs,
            })
            .await;
        RPM_RESPONSE_READY.store(true, Ordering::Release);
        embassy_futures::yield_now().await;
    }
}
