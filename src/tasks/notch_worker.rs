use biquad::{Coefficients, ToHertz, Type};
use core::sync::atomic::Ordering;

use crate::filters::dynamic_notch::{
    DYN_NOTCH_REQUESTS, DYN_NOTCH_RESPONSES, NotchResponse,
};
use crate::sync::DYN_RESPONSE_READY;

/// Low-priority worker: computes expensive dynamic-notch coefficients off P0.
#[embassy_executor::task]
pub async fn notch_worker_task() {
    loop {
        let req = DYN_NOTCH_REQUESTS.receive().await;
        let coeffs =
            Coefficients::<f32>::from_params(Type::Notch, req.fs.hz(), req.f.hz(), req.q).ok();
        DYN_NOTCH_RESPONSES
            .send(NotchResponse {
                axis: req.axis,
                slot: req.slot,
                f: req.f,
                coeffs,
            })
            .await;
        DYN_RESPONSE_READY.store(true, Ordering::Release);
        // Laat andere thread-taken (safety/usb/tx) ook aan de beurt komen.
        embassy_futures::yield_now().await;
    }
}
