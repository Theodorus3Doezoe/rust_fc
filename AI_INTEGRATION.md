# AI-integratie — wijzigingen, aanbevelingen en volgende stappen

Datum: 15 december 2026
Branch: `ai_integration` (afgesplitst van `integration` @ `01c72d1`)
Basis: `integration` bevat commit `01c72d1` (vorige AI-sessie: dynamic-notch state
machine, CRSF-framer, prioriteiten, diagnostics) plus de bestaande
projectgeschiedenis/merges van de feature-branches (`elrs-tuning`,
`multi_prio_excecutor`, `stm_imu-driver-rate-interrupt`, `esc_refactor`,
`filter`).

> **Auteurschap:** de wijzigingen in de commit op deze branch zijn in deze sessie
> door de AI gemaakt. De gebruiker heeft tijdens deze sessie alleen getest en
> getuned; er zitten geen handmatige code-wijzigingen van de gebruiker in de
> working tree. Commit `01c72d1` op `integration` was ook een AI-commit (vorige
> sessie). De commits vóór `01c72d1` zijn de bestaande projectgeschiedenis.

## Wat is er in deze commit veranderd

### 1. RX-failsafe/hold (`src/tasks/rx.rs`)
- Niet meer direct disarmen op één frame met `armed = false`.
- `ARM_DEBOUNCE = 250 ms`: `armed = false` moet 250 ms aanhouden voordat de FC
  disarmt. Bij een kortere glitch blijven de laatste throttle/setpoints staan;
  de failsafe-waarden overschrijven de atomics niet.
- `RX_FAILSAFE_TIMEOUT = 500 ms` zonder enig geldig frame → `State::Failsafe`
  + `FailsafeAction::Land` (rate-task stopt de motoren).
- RX-verlies tellers: `RX_LOSSES`, `RX_MAX_LOSS_US`, `RX_LOSS_TOTAL_US`.
- `RX recovered` wordt alleen nog gelogd bij dips ≥ 250 ms (voorkomt
  log-spam/defmt-stalls die zelf een nieuwe dip kunnen veroorzaken).
- `RX_LOST`-system-error wordt bij herstel weer gewist.

### 2. Executors/prioriteiten (`src/boards/mod.rs`,
`src/boards/rp2350/excecutor.rs`, `src/boards/rp2350/mod.rs`,
`src/platform.rs`, `src/main.rs`)
- `RATE_EXECUTOR` op P0 (bestaand).
- `AUX_EXECUTOR` op P2 (`SWI_IRQ_1`) voor de attitude-taak.
- `RX_EXECUTOR` op P1 (`SWI_IRQ_2`) voor de receiver-taak, zodat de receiver
  nooit verhongert door de attitude-taak of de rate-loop.
- `Platform` heeft nu `aux_spawner` en `rx_spawner`; `main` spawnt receiver en
  attitude op de juiste executor.

### 3. Diagnostiek (`src/sync.rs`, nieuw `src/diag.rs`, `src/tasks/rate.rs`,
`src/tasks/attitude.rs`, `src/tasks/rx.rs`, `src/tasks/safety_task.rs`)
- Nieuwe atomics voor: rate-samples/som, input-/setpoint-leeftijd, RX-frames/
  bytes/bad/gap/backlog, RX-losses, attitude-ticks/late, servo min/max,
  sessie-start.
- `diag::reset_session()` bij armen; `diag::dump_session()` bij disarmen print:
  - `[PID] roll=… pitch=… yaw=…` (laatst toegepaste gains);
  - `[DIAG] …` met rc-rate/gap/bad/backlog, rxLoss/rxMaxLoss/rxLossTot,
    servo min/max, att-rate/late, rate/load/compAvg, inAge/spAge,
    loop/compute/dyn-max en intTo.
- `[RATE]`-log (1 Hz) alleen nog **disarmed**; toont disarmed ook de actuele
  gyro (`gyro=…`).
- Rate-loop meet leeftijd van input en setpoint op het moment van actuatie,
  de CPU-belasting en de servo-uitslag (min/max).
- `safety_task`: 1 Hz rate-log alleen ontspannen; IMU-stall-warn max 1×/s.

### 4. Attitude/VQF en rate-schaal (`src/tasks/attitude.rs`)
- `Ticker::every(1 ms)` vervangen door absolute deadline met **skippen** van
  gemiste ticks i.p.v. inhalen (`ATT_LATE`). Voorkomt dat de attitude-taak de
  executor bezet en de receiver uithongert.
- **VQF alleen draaien waar nodig**: in Angle-mode of zolang de FC disarmed is
  (tilt-check). In Rate-mode (armed) wordt de VQF overgeslagen; die kostte
  ~3 ms per update en hield de attitude op ~179 Hz.
- **Rate-mode schaal**: volle stick = `MAX_RATE_RAD_S` = 180°/s (gelijk aan
  Angle) i.p.v. de genormaliseerde stick impliciet als 1 rad/s. (Angle-mode
  gebruikte al 180°/s voor tilt/yaw.)
- `[ATT] roll=… pitch=… yaw=…` 1 Hz zolang disarmed, om te controleren of
  "plat" ≈ 0° is en of de VQF/IMU-oriëntatie klopt.

### 5. CRSF-framer (`src/receiver/crsf.rs`)
- `receive()` verwerkt nu alle complete frames in de buffer en geeft het
  **nieuwste** RC-frame terug (i.p.v. het oudste/één frame per 64-byte read).
- Leesblok 64 → **32 bytes**; framer-buffer loopt niet meer vol.
- Tellers voor gelezen bytes (`RC_BYTES`), resyncs/CRC/overflow (`RC_BAD`) en
  max backlog (`RC_MAX_BACKLOG`).
- CRC-/PacketError-warnings alleen nog disarmed (armed-loop niet vervuilen met
  defmt).

### 6. Logging-robuustheid (`Cargo.toml`, `src/tasks/rate.rs`,
`src/tasks/rx.rs`, `src/tasks/safety_task.rs`, `src/tasks/tx.rs`)
- `defmt-rtt` met **`disable-blocking-mode` + `drop-on-contention`**:
  - geen eeuwige RTT-block meer als de probe/USB-host wegvalt (voorheen kon de
    MCU met interrupts uit bevriezen);
  - interrupts blijven aan tijdens loggen; bij gelijktijdige logs wordt één
    frame gedropt.
- `tx alive`-log verwijderd.
- `[RATE]: Pid vals updated`-log uit de P0-rate-task verwijderd (kon bij live
  tunen de control-loop bevriezen); de TuneAck over CRSF en `[PID]` in de
  disarm-dump zijn de bevestiging.
- Failsafe-warn eenmalig i.p.v. elke rate-tick.

### 7. Motorrichting via de FC (`src/actuators/motor.rs`,
`src/frames/tri_copter.rs`, `src/frames/v_copter.rs`, `src/platform.rs`)
- `MotorController.cw` hernoemd naar `normal` (`true` = DShot 7 normaal,
  `false` = DShot 8 omgekeerd).
- `Platform::init` roept `frame.set_direction(true)` aan: per motor DShot 7/8
  gevolgd door 12 (opslaan in ESC-EEPROM).
- De ESCs moeten bij boot gevoed zijn (3S aan vóór/tegelijk met de Pico);
  daarna is de richting persistent. AM32 "3D mode" moet uit staan.
- Tri-flags: linksvoor=false (GP6), rechtsvoor=true (GP7), achter=false (GP8);
  aan te passen op de fysieke opstelling.

### 8. PID-defaults (`src/config.rs`)
- Roll/pitch/yaw-defaults staan bewust op **0** (bench-safe) zodat de FC niet
  ongevraagd regelt tijdens het testen. Voor vliegen moeten gains via live
  tuning of `config.rs` worden ingesteld. NOOIT met 0-gains vliegen.

### 9. Documentatie (`context.md`, `AI_INTEGRATION.md`)
- `context.md` bijgewerkt met latency/failsafe/motorrichting/defmt-notities.
- Dit bestand met changelijst en aanbevelingen.

### Los, in de ground-station repo (niet in deze commit)
- `frontend/src/xbox.ts`: pitch-teken voor de RC/EdgeTX-klasse omgezet van
  `-ax(1)` naar `ax(1)` (dashboard liet pitch bij stick-vooruit negatief zien).
  Staat nog uncommitted in `/home/svend/projects/ground-station`.

## Gemeten status (laatste logs)

- Rate mode na VQF-skip: `att=913–935 Hz` (was ~179 Hz), `spAgeMax=4–6 ms`.
- RX in de geobserveerde armed-sessies: `rxLoss=0`, `rc=127–129 Hz`,
  `gapMax=26–34 ms`, `bad=0`, `backlogMax=56–57 B`.
- Rate-loop: `load=50%`, `compAvg=79 µs`; `rate≈6283–6314 Hz` in armed-sessies.
- Servo: bewoog in de sessies (bijv. `1365–1611 µs`, `1444–1634 µs`).
- **Open issues uit de logs:**
  - In disarmed logs soms `rate` 8–12,6 kHz (> 6,67 kHz ODR): `is_low()` op de
    gepulste INT is een race; `read_burst()` leest dezelfde sample opnieuw.
  - Armed gemiddeld ~6,3 kHz met ~50 `intTo`/s; niet strak op 6,67 kHz.
  - Angle-mode draait VQF nog op ~179 Hz met `dt = 1 ms` (mismatch).
  - Freeze na live tunen/probe-wegval: waarschijnlijk defmt-blocking; nieuwe
    non-blocking features moeten nog geflasht/getest worden.
  - Oude notitie: IMU-montage/oriëntatie (Euler 149°/36° terwijl board plat) —
    controleer `[ATT]` plat ≈ 0°.

## Aanbevelingen / volgende stappen (prioriteit)

1. **Latched INT (`LIR=1`) + STATUS_REG voor de IMU** (eerstvolgende codeklus)
   - `TAP_CFG` (0x58) bit 0 = LIR; `INT1_CTRL` staat al op gyro-DRDY.
   - Wacht op INT **hoog** (niveau) i.p.v. rising edge.
   - Lees `STATUS_REG` (0x1E) om de latch te clearen. Liefst in één burst van
     0x1E t/m 0x2D (16 databytes + adres = 17 bytes) zodat status + gyro +
     accel in één transactie komen. Eerdere 17-byte-poging werkte niet volgens
     notities: verifiëren; fallback is 2 transacties (eerst STATUS_REG, dan
     0x22..0x2D).
   - Doel: stabiele 6,67 kHz, geen dubbele samples, `intTo` vrijwel 0.
2. **Angle-mode/VQF**
   - VQF draait ~179 Hz met `dt=1 ms`; overweeg attitude-rate ~200–250 Hz met
     bijpassende `dt`, of een lichtere complementary/Mahony-filter.
   - Verifieer `[ATT]` plat ≈ 0°; controleer IMU-montage (X vooruit, Y opzij,
     Z omhoog) en of de oude Euler-afwijking is opgelost. Fix zo nodig
     as-mapping in de driver.
   - Yaw heeft geen heading hold (rate-only); houd daar rekening mee in Angle.
3. **PID-tuning**
   - Rate mode eerst; tekenen controleren: pitch-stick vooruit → `rc.pitch`
     positief, achterste motor harder / voorste twee zachter; gyro-tekens
     gelijk aan setpoint (neus-omlaag → `gyro.pitch` positief, enz.).
   - Start roll/pitch P ≈ 0.08–0.10, yaw P ≈ 0.15–0.25, I=0, D=0.
   - P omhoog tot snelle oscillatie, dan 20–30% terug; D klein (0.001–0.003)
     voor overshoot/bounce; I (0.005–0.02) als laatste voor steady drift;
     yaw-D=0; yaw-I of trim tegen achterste-motor-torque.
   - Eén as per keer, disarm tussen wijzigingen; controleer `[PID]` in de dump.
   - De gimbal is voor tekens/grove respons; definitieve tuning in veilige hover.
4. **RX/UART/EMI en voeding**
   - RX op VSYS/5V-ster (niet VBUS); 470 µF + 100 nF; ferriet; korte/twisted
     draden; antenna weg van ESCs/motordraden.
   - Bij nieuwe UART/RX-dip: kijk naar `[DIAG]` (`rxLoss`, `rxMaxLoss`,
     `gapMax`) en dashboard LQ/RSSI; onderscheid luchtlink vs FC-freeze.
   - Non-blocking defmt-build flashen en live tunen opnieuw testen.
5. **Failsafe-gedrag**
   - Drempels: 250 ms arm-debounce, 500 ms geen-frame → Failsafe. Overweeg na
     een failsafe een bewuste arm-cyclus te eisen i.p.v. automatisch armen bij
     throttle < 0.05 + arm-schakelaar aan.
   - Failsafe-actie is nu `Land` → `stop_all()`; overweeg level/land-stages.
6. **Motorrichting/ESC-config**
   - Houd 3D mode uit; KV 980/1020 (niet 2220); bidirectional DShot aan,
     30 ms KISS-telemetrie uit; props CW/CCW matchen (2 reverse + 1 normaal:
     normaal op een voorste motor).
   - Bij wijzigen van richting: 3S aan vóór/tegelijk met de Pico i.v.m. DShot
     7/8/12 bij boot.
7. **Logging**
   - Disarmed `[RATE] gyro` en `[ATT]`-logs zijn debug; na verificatie kunnen ze
     weg of achter een debug-flag. `[DIAG]`/`[PID]`/servo min/max zijn nuttig om
     te houden.
   - `defmt`-features niet terugdraaien naar blocking.
8. **Ground-station**
   - Commit de pitch-fix (`frontend/src/xbox.ts`); overweeg een instelbare
     invert-optie i.p.v. hardcoded teken.
9. **Build/flash/push**
   - `cargo build --release` is groen; de laatste build (non-blocking defmt,
     `[ATT]`/`[PID]`-logs) moet nog geflasht worden.
   - Branch `ai_integration` is lokaal; nog niet gepusht.
