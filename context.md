# Branch `integration` — context

Korte samenvatting van wat er op deze branch is gedaan, hoe de hardware is
aangesloten en wat de gemeten resultaten zijn.

## Doel

Rust/Embassy flight controller voor een RP2350 (Pico 2) met:

- LSM6DSOX (Adafruit 4438) als gyro/accel via SPI0,
- een **INT-pin gedreven** rate-loop (geen gewone ticker),
- RPM-filter + dynamische notch (SDFT),
- CRSF/ELRS receiver,
- DShot-motoren via de `esc_refactor`-aanpak,
- servo-uitgang voor een tri-/bicopter.

## Samengevoegd

Deze branch is een merge van:

- `origin/stm_imu-driver-rate-interrupt` (LSM6DSOX-driver, rate op de INT-pin,
  IMU-stall watchdog),
- `origin/esc_refactor` (DShot-I/O losgekoppeld van async tasks, deterministische
  rate-loop),
- de dynamic-notch/SDFT-commit (`4159e86`, branch `filter`).

Conflicten in `src/sync.rs` en `src/tasks/rate.rs` zijn opgelost.

## Wat is aangepast

### Rate-loop en prioriteiten

- Rate-executor blijft op **P0**.
- `DMA_IRQ_0`, `IO_IRQ_BANK0`, `TIMER0_IRQ_0` → **P1**.
- `USBCTRL_IRQ`, `UART0_IRQ`, `PIO0_IRQ_0` → **P2**.
- Reden: de P0-executor moet de interrupts die zijn `await`-futures afmaken
  niet kunnen blokkeren.
- `src/boards/rp2350/mod.rs`

### IMU / INT-pin

- `read_burst()` leest gyro + accel in één burst (12 bytes).
- Wacht op de rising edge van INT1 met een **500 µs watchdog**
  (`with_timeout`); bij een timeout wordt `INT_TIMEOUTS` opgehoogd.
- `IMU_TICKS` telt afgeronde bursts (voor de stall-detectie).
- `src/sensors/lsm6dsox.rs`

### Dynamische notch (SDFT)

- Analyses zijn nu een **round-robin state machine**:
  `Idle → Power → Peaks → Track`, één as/slot per `process()`-call.
  Zo wordt de analysetijd deterministisch over de loop verdeeld i.p.v. één
  grote burst (Betaflight-stijl).
- `update_percent` van 1.0 → **5.0**.
- Per as een eigen `avg_valid`; notches blijven per as bijgehouden.
- SDFT-history is een `heapless::Deque<f32, WINDOW>` (geen ring-buffer-index
  meer), zodat het oudste sample correct wordt gebruikt.
- `src/filters/dynamic_notch.rs`, `src/filters/sdft.rs`

### CRSF / ELRS

- Eigen `CrsfFramer` voor de `crsf` 2.0.1-crate. Die crate popt altijd 64 bytes
  per frame, ook bij korte frames, waardoor de stream uit sync raakt.
- De framer zoekt de address-byte, wacht op de volledige lengte, valideert de
  CRC-8/DVB-S2 en geeft **precies één frame** aan de crate-parser.
- Checksum-foutvloed is hiermee weg.
- `src/receiver/crsf.rs`

### Receiver / arming

- `SYSTEM.set_flight_mode(data.mode)` wordt nu toegepast (Angle/Rate werkt).
- Arm/disarm-overgangen worden eenmalig gelogd: `System Armed` /
  `System Disarmed`.
- De herhaalde `Throttle = ...`-warn is verwijderd.
- `src/tasks/rx.rs`

### Idle-throttle

- Bij `throttle <= 0.05` worden **alleen de motoren** op 0 gezet.
- De servo('s) blijven actief, zodat yaw op de grond blijft werken.
- De `stop_all`-guard in de rate-task is verwijderd; de frames regelen het.
- `src/frames/tri_copter.rs`, `src/frames/v_copter.rs`, `src/tasks/rate.rs`

### Diagnostiek

Nieuwe atomics in `src/sync.rs`:

- `IMU_TICKS` — afgeronde IMU-bursts,
- `INT_TIMEOUTS` — gemiste INT-edges / 500 µs-watchdog,
- `MAX_LOOP_US` — maximale totale looptijd,
- `MAX_COMPUTE_US` — maximale compute-tijd na de IMU-read,
- `MAX_DYN_US` — maximale tijd in `dyn_notch.process`.

De safety-task doet nu echte stall-detectie (teller moet oplopen) en logt
**1×/s**:

```text
rate 6700 Hz | int_timeouts 30 | max_loop 780 us | max_compute 180 us | max_dyn 145 us
```

De rate-task logt daarnaast 1×/s throttle/setpoint/PID/servo:

```text
[RATE] thr=0.43 sp=... pid=... servo=1501us
```

- `src/tasks/safety_task.rs`, `src/tasks/rate.rs`

## Gemeten resultaten

- Rate: **~6.5–6.75 kHz** (doel 6.67 kHz).
- `max_loop`: ~730–890 µs (vooral door de 500 µs INT-watchdog).
- `max_compute`: ~150–260 µs.
- `max_dyn`: ~75–155 µs.
- `int_timeouts`: ~20–60 per seconde (±0.5–1% van de samples).
- Servo-output in de logs: **1107–1894 µs**, dus de yaw-PID komt netjes bij de
  servo aan.

## Hardware

### Pico 2 ↔ LSM6DSOX (SPI0)

| Signaal | Pico 2 | IMU |
|---|---|---|
| SCK | GP18 | SCL |
| MOSI | GP19 | SDA |
| MISO | GP16 | SDO |
| CS | GP20 | CS |
| INT1 | GP21 | INT1 |
| Voeding | 3V3 (pin 36) | VIN |
| GND | GND | GND |

### Actuators

- Servo: **GP2**
- Motoren: **GP6 / GP7 / GP8**

### Voeding / ground

- **5V-ster**: één rij als sterpunt. Eén draad van de BEC-5V naar de rij, en
  vanaf de rij drie aparte draden naar **Pico VSYS (pin 39)**, **servo 5V** en
  **ELRS 5V**. Niet als daisy-chain.
- **GND-ster**: één rij als sterpunt met BEC/PDB-GND, servo-GND,
  ESC-signaal-GND en Pico-GND (pin 38). IMU/receiver-GND via de Pico op de
  verticale rails.
- **470 µF** over 5V/GND bij Pico/ELRS tegen servo-dips.
- **Nooit** 5V op 3V3 (pin 36) of op de IMU-`3Vo`.
- De IMU blijft op **3V3 → VIN** (3.3 V logic).
- Servo **niet** uit de Pico-3V3: die kan de stroom niet leveren (oorzaak van
  het "eerst soepel, dan traag, dan niet meer"-gedrag).

## Build

```text
cargo build --release   # OK
```

Alleen bestaande dead-code/`proc-macro-error2`-warnings.

## Latency-onderzoek (dec 2026)

Symptoom: 4–8 s vertraging tussen stick en servo/motoren, variabel, met de
motoren erbij. De servo-uitgang in de logs was wel steeds actueel, dus het
probleem zit vóór de actuatie.

### Verdachte oorzaken

1. **Thread-executor verhongert.** De rate-loop draait op P0 en gebruikt bij
   6.7 kHz bijna de hele CPU (`max_compute` 150–260 µs bij een periode van
   149 µs). `receiver_task` en `attitude_task` draaiden allebei op de
   thread-executor. Als die te weinig CPU krijgt, blijven `THROTTLE` en
   `PILOT_INPUT` seconden lang staan.
2. **`Ticker::every(1ms)` haalt in.** Embassy's `Ticker` zet bij achterstand
   de deadline steeds met één periode vooruit en vuurt dus meteen opnieuw.
   De attitude-task wordt daardoor een CPU-vreter die de receiver nog verder
   uithongert. Dit verklaart het variabele, oplopende gedrag.
3. **CRSF-framer liep vol.** `receive()` las 64 bytes maar consumeerde één
   frame per keer; de 512-byte buffer liep vol en gaf steeds het **oudste**
   frame terug (~0.4 s extra, en veel resyncs).
4. **`defmt` in de armed-loop.** `defmt-rtt` schrijft met interrupts uit
   (critical section) en blokkeert als de RTT-buffer vol is. De 1 Hz-logs,
   `tx alive` en de failsafe-warn (elke 6.7 kHz-tick!) konden de P0-loop
   laten stilstaan.

### Aangepast

- **Receiver op een eigen P1-executor** (`SWI_IRQ_2`) en **attitude op P2**
  (`SWI_IRQ_1`), boven de thread-executor maar onder de rate-loop (P0) en de
  async-drivers (P1/P2). De receiver kan dus niet verhongeren door de
  attitude-taak of de rate-loop.
- **Attitude-scheduler haalt niet meer in**: bij meer dan één periode
  achterstand wordt de tick overgeslagen (`ATT_LATE`).
- **VQF alleen draaien waar nodig**: in Angle-mode of zolang de FC disarmed
  is (tilt-check). In Rate-mode (armed) wordt de VQF overgeslagen; die kost
  anders ~3 ms per update en hield de attitude-taak op ~179 Hz.
- **CRSF-framer leest nu alle frames leeg en geeft het nieuwste RC-frame**
  terug; leesblok 64 → 32 bytes; buffer groeit niet meer vol.
- **Loggen tijdens het armen uit**: `[RATE]`, `rc:`, `rate … Hz` en
  `tx alive` alleen ontspannen. De failsafe-warn is eenmalig i.p.v. elke tick.
- **`defmt-rtt` non-blocking** (`disable-blocking-mode` +
  `drop-on-contention`): als de probe USB wegvalt blokkeert de MCU niet meer
  met interrupts uit; volle RTT-frames worden gedropt i.p.v. de FC te
  bevriezen. Ook blijven interrupts aan tijdens het loggen.
- **`[DIAG]`-dump bij disarm** met de cijfers van de sessie.

### De `[DIAG]`-regel

```text
[DIAG] dur=...ms | rc=...Hz gapMax=...ms bad=... backlogMax=...B |
       rxLoss=... rxMaxLoss=...ms rxLossTot=...ms | att=...Hz late=... |
       rate=...Hz load=...% compAvg=...us |
       inAgeMax=...ms spAgeMax=...ms |
       loopMax=...us compMax=...us dynMax=...us intTo=...
```

- `rc`, `gapMax`: frame-rate en grootste gat van de RX-link.
- `rxLoss`, `rxMaxLoss`, `rxLossTot`: aantal en duur van de
  linkonderbrekingen in de sessie.
- `bad`, `backlogMax`: framer-resyncs en grootste bufferbacklog.
- `att`, `late`: werkelijke attitude-rate en overgeslagen ticks.
- `load`, `compAvg`: CPU-belasting van de rate-loop.
- `inAgeMax`: leeftijd van het RC-frame op het moment van actuatie.
- `spAgeMax`: leeftijd van het rate-setpoint op het moment van actuatie.

Interpretatie:

- `inAgeMax` van seconden → receiver was gestarveerd (nu opgelost).
- `rc` laag of `gapMax` groot → het probleem zit in de ELRS/ground-station
  uplink, niet in de FC.
- `load` ≈ 100 % → rate-loop heeft te weinig headroom; dan filters/notch
  verlichten of de rate verlagen.
- `late` hoog → attitude-task haalt de 1 kHz niet (maar blokkeert de
  receiver niet meer).

## Motorrichting via de FC (dec 2026)

- `Platform::init` roept nu `frame.set_direction(true)` aan: per motor
  **DShot 7** (normaal) of **8** (omgekeerd), daarna **12** (opslaan in de
  ESC-EEPROM).
- `MotorController::normal`: `true` → DShot 7, `false` → DShot 8. De flags
  staan in `src/frames/tri_copter.rs` (`init`):
  links = false, rechts = true, achter = false. Pas ze aan op de fysieke
  opstelling en flash opnieuw.
- De ESCs moeten bij de boot **gevoed** zijn (3S aan vóór/tegelijk met de
  Pico), anders missen ze de commando's. Daarna is de richting persistent.
- AM32 "Reversed" hoeft niet meer handmatig; de FC zet de richting en slaat
  die op. Niet beide door elkaar gebruiken.
- Props eraf tijdens het testen; daarna de passende CW/CCW-prop monteren.

## RX-failsafe / hold (dec 2026)

- **Niet meer disarmen op één frame.** In `src/tasks/rx.rs`:
  - `ARM_DEBOUNCE = 250 ms`: `armed = false` moet 250 ms aanhouden voordat
    de FC echt disarmt. Kortere glitch → de laatste throttle/setpoints
    blijven staan (de atomics worden niet overschreven met failsafe-waarden).
  - `RX_FAILSAFE_TIMEOUT = 500 ms` zonder enig geldig frame → `State::Failsafe`
    + `FailsafeAction::Land` (rate-task stopt de motoren).
  - `RX recovered` wordt alleen nog gelogd bij dips ≥ 250 ms; korte dips
    worden geteld (`RX_LOSSES`, `RX_MAX_LOSS_US`, `RX_LOSS_TOTAL_US`) en
    verschijnen in `[DIAG]`. Zo veroorzaakt de log zelf geen nieuwe dip.
  - `RX_LOST`-system-error wordt bij herstel weer gewist.
- De **receiver draait op de P1-executor** (`SWI_IRQ_2`), zodat de
  attitude-taak (P2) of de rate-loop (P0) hem niet kan uithongeren.
- Een bewuste disarm via de zender duurt nu dus ~250 ms; een korte
  linkdip (<250 ms) houdt de laatste input vast.
- De `[DIAG]`-dump toont nog steeds `gapMax`, `rc` en `bad`, dus een
  RX-drop is achteraf terug te zien.

## Bekend / volgende stappen

- **FIFO + watermark** is nog niet geïmplementeerd (bewust uitgesteld). Dat is
  de enige harde garantie tegen sampleverlies.
- De `int_timeouts` komen van gemiste INT-edges terwijl de rate-task bezig is.
  Opties: korte 2-byte `STATUS_REG`/GDA-check, latched INT (`LIR=1`), of een
  altijd-gewapende ISR/Signal.
- **Rate-loop leest soms te snel**: in disarmed logs 8–12,6 kHz terwijl de
  ODR 6,67 kHz is. `is_low()` op de gepulste INT is een race; `read_burst()`
  leest dan dezelfde sample opnieuw. STATUS_REG/GDA-check of latched INT lost
  dit op. Armed gemiddeld ~6,3 kHz met ~50 `intTo`/s.
- Servo op een **5V BEC** met gemeenschappelijke ground (los van de
  4–8 s: dat is een voeding/servo-probleem, geen firmware-vertraging).
- Rate-setpoint/PID-tuning en verdere vluchtvalidatie.
- Na de test: `[DIAG]`-regel delen; dan weten we of de vertraging in de FC
  (starvation) of in de uplink zat.
