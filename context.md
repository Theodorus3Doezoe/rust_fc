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

## Bekend / volgende stappen

- **FIFO + watermark** is nog niet geïmplementeerd (bewust uitgesteld). Dat is
  de enige harde garantie tegen sampleverlies.
- De `int_timeouts` komen van gemiste INT-edges terwijl de rate-task bezig is.
  Opties: korte 2-byte `STATUS_REG`/GDA-check, latched INT (`LIR=1`), of een
  altijd-gewapende ISR/Signal.
- Servo testen op een **5V BEC** met gemeenschappelijke ground.
- Rate-setpoint/PID-tuning en verdere vluchtvalidatie.
