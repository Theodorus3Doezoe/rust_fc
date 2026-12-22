use core::sync::atomic::Ordering;

use crate::{
    receiver::receiver::Receiver,
    state::{FailsafeAction, SYSTEM, State, SystemErrorFlags},
    sync::{
        AtomicF32, AtomicRates, INPUT_TS_US, RC_FRAMES, RC_LAST_US, RC_MAX_GAP_US, RX_LOSSES,
        RX_LOSS_TOTAL_US, RX_MAX_LOSS_US,
    },
};
use embassy_time::{Duration, Instant, with_timeout};

/// Hoe lang de RX achter elkaar `armed = false` moet sturen voordat we echt
/// disarmen. Eén glitch-frame mag de drone niet uit de lucht halen.
const ARM_DEBOUNCE: Duration = Duration::from_millis(250);

/// Geen enkel geldig frame meer: na deze tijd gaat de FC pas naar Failsafe.
/// Kortere onderbrekingen houden gewoon de laatste input vast.
const RX_FAILSAFE_TIMEOUT: Duration = Duration::from_millis(500);

#[embassy_executor::task]
pub async fn receiver_task(
    mut rx: crate::config::receiver::Concrete,
    throttle_atomic: &'static AtomicF32,
    pilot_input: &'static AtomicRates,
) {
    let timeout_duration = Duration::from_millis(200);

    let mut n: u32 = 0;
    let mut was_armed = SYSTEM.get_state() == State::Armed;

    // Laatste geldige frame en de debounce-status.
    let mut last_valid = Instant::now();
    let mut disarmed_since: Option<Instant> = None;
    let mut link_lost_since: Option<Instant> = None;
    let mut failsafe_triggered = false;

    loop {
        match with_timeout(timeout_duration, rx.receive()).await {
            Ok(Ok(data)) => {
                let now = Instant::now();
                let now_us = now.as_micros() as u32;

                if let Some(lost_at) = link_lost_since.take() {
                    let loss_us = now.duration_since(lost_at).as_micros() as u32;
                    RX_LOSSES.fetch_add(1, Ordering::Relaxed);
                    RX_LOSS_TOTAL_US.fetch_add(loss_us, Ordering::Relaxed);
                    RX_MAX_LOSS_US.fetch_max(loss_us, Ordering::Relaxed);

                    // Alleen echt lange dips loggen. Een marginale link mag
                    // niet nóg meer defmt-stalls veroorzaken (die kunnen de
                    // volgende dip uitlokken). Korte dips staan in [DIAG].
                    if loss_us >= 250_000 {
                        defmt::warn!("RX recovered after {} ms", loss_us / 1000);
                    }
                    failsafe_triggered = false;
                }
                SYSTEM.clear_system_error(SystemErrorFlags::RX_LOST);

                last_valid = now;
                RC_FRAMES.fetch_add(1, Ordering::Relaxed);
                let prev = RC_LAST_US.swap(now_us, Ordering::Relaxed);
                if prev != 0 {
                    RC_MAX_GAP_US.fetch_max(now_us.wrapping_sub(prev), Ordering::Relaxed);
                }
                INPUT_TS_US.store(now_us, Ordering::Relaxed);

                SYSTEM.set_flight_mode(data.mode);

                n = n.wrapping_add(1);

                if data.armed {
                    // Geldige, gewapende input: waarden overnemen.
                    throttle_atomic.set(data.throttle);
                    pilot_input.set(data.rates);
                    disarmed_since = None;
                    if data.throttle < 0.05 && SYSTEM.can_arm() {
                        SYSTEM.set_state(State::Armed);
                    }
                } else {
                    // HOLD: bij een korte RX-glitch (of één failsafe-frame)
                    // geen nieuwe throttle/setpoints overnemen. De laatste
                    // geldige input blijft staan tot de link terugkomt.
                    let since = *disarmed_since.get_or_insert(now);
                    if now.duration_since(since) >= ARM_DEBOUNCE {
                        SYSTEM.set_state(State::Disarmed);
                        disarmed_since = None;
                    }
                }

                let now_armed = SYSTEM.get_state() == State::Armed;
                if now_armed != was_armed {
                    was_armed = now_armed;
                    if now_armed {
                        crate::diag::reset_session();
                        defmt::info!("System Armed");
                    } else {
                        crate::diag::dump_session();
                        defmt::info!("System Disarmed");
                    }
                } else if !now_armed && n % 100 == 0 {
                    // Alleen loggen als we niet gewapend zijn: `defmt` schrijft
                    // met interrupts uit en hoort niet in de armed-loop.
                    #[cfg(not(feature = "quiet-logs"))]
                    defmt::info!("rc: {}", data);
                }
            }
            Ok(Err(_)) | Err(_) => {
                SYSTEM.add_system_error(SystemErrorFlags::RX_LOST);

                if link_lost_since.is_none() {
                    link_lost_since = Some(Instant::now());
                }

                // Korte onderbreking: laatste throttle/setpoints vasthouden
                // (die atomics worden alleen op een geldig frame bijgewerkt).
                // Pas na een langere stilte naar Failsafe.
                if !failsafe_triggered && last_valid.elapsed() >= RX_FAILSAFE_TIMEOUT {
                    failsafe_triggered = true;
                    if SYSTEM.is_armed() {
                        defmt::warn!(
                            "RX lost for {} ms -> failsafe",
                            last_valid.elapsed().as_millis()
                        );
                        SYSTEM.set_failsafe(FailsafeAction::Land);
                        SYSTEM.set_state(State::Failsafe);
                    }
                }
            }
        }
    }
}
