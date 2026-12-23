# Backlog (later, niet testvlucht-blokkerend)

## Flashen via USB (zonder losse probe)
- RP2350 heeft USB-bootloader: BOOTSEL ingedrukt houden + reset → `RPI-RP2`-drive → `firmware.uf2` erop slepen
- Geen probe nodig voor flashen; wel nog voor defmt-RTT-logs (of later vervangen door USB-CDC-logging)
- Check: `picotool` kan ook reboot-naar-BOOTSEL en UF2 laden vanaf WSL zodra USB ge-attachd is

## Interrupt-executors
- `executor-interrupt`-feature staat al aan in `Cargo.toml`, maar alles draait nu nog op de thread-executor
- Plan: rate-loop (8 kHz) naar interrupt-executor met hoge prioriteit, de rest (rx/usb/telemetry) op thread-mode
- Let op: shared state (`AtomicF32`/`SYSTEM`) blijft werken, maar blokkeer-niks in interrupt-context (geen `await` op langdurige dingen)

## Logger-sinks (ontwerp staat in `temp/todo.md` §E)
- Het centrale `type × level → sink`-ontwerp is verplaatst naar de todo; hier alleen de sinks die later komen:
  - blackbox: RAM/flash-ringbuffer, dumpen na vlucht (binair, zelfde `LogEvent`-payload als USB)
  - CRSF-telemetrie terug over ELRS: alleen `Error`/`Warn`, downlink is enkele frames/sec
- RTT blijft de primaire debug-sink tot USB-CDC werkt

## FFT-notch (Betaflight-stijl dynamic notch)
- Bestaande RPM-notch volgt ESC-toerental; deze analyseert het **gyrosignaal zelf**: `no_std`-FFT (bv `microfft`) op gedecimeerde gyrodata + piekdetectie → notches op de luidste pieken
- Voorwaarde: eerst blackbox (anders niet te valideren), draaien als aparte laag-frequente task naast de 8kHz-loop (te zwaar voor in de loop zelf)
- Daarna pas: statische frame-notch op gemeten resonanties kan eventueel vervallen als de FFT ze meepakt

## Dynamic notch / SDFT / RPM optimalisaties
- **SDFT-werk verder spreiden over ticks**: nu worden de 3 assen over 3 van de 5 gyro-samples verspreid; de 37 bins per as kunnen nog over meerdere ticks verdeeld worden (max 5 ticks per gedecimeerd sample, anders backlog/latency)
- **SDFT-rekenwerk goedkoper**: `DECAY * cos[k]` en `DECAY * sin[k]` vooraf in de tabellen zetten (scheelt 2 vermenigvuldigingen per bin per push)
- **Analyse-rate/window aanpassen**: `TARGET_ANALYSIS_HZ` verlagen of window/bins verkleinen (lagere gemiddelde belasting, maar grovere resolutie/tragere tracking)
- **Analyse/coefficienten uit P0 halen**: SDFT/Peaks/Track of alleen de dure `Coefficients::from_params` naar een lage-prioriteitstaak/worker verplaatsen; P0 alleen `set_coeffs` / biquads toepassen
- **RPM-filter coefficient-updates**: met telemetrie doet `RpmFilter::update()` ook `from_params`; dat is dezelfde dure trig-berekening. Offloaden of goedkoper maken. Zonder telemetrie notches bypassen/identity i.p.v. 18 parked 100 Hz-notches toepassen
- **Notch-handoff**: worker nu uit i.v.m. overhead; onderzoeken of het door FPU-context in thread-mode of door Channel/critical-section/wake kwam. Alternatief: lock-free SPSC ring of per-notch double-buffer/latest-slot zonder await/critical section in P0
- **Timing-diagnostiek**: geen `Instant::now()` per sample in de hot loop; DWT `CYCCNT` gebruiken (lage overhead) of periodiek meten. Meetcode mag de uitkomst niet beïnvloeden
- **Meetvenster**: onder `quiet-logs` tellers pas resetten na de settle-tijd (al gedaan) zodat opstart-maxima niet in de meting blijven hangen

## Web-TUI (postcard over WebSerial)
- Protocol blijft `postcard` (geen JSON): `FromPc`-tuning + `ToPc`-telemetrie, website praat via WebSerial direct met de FC
- JS-codec voor postcard nabouwen (vibe-code), live PID-tuning + VQF/attitude-visualisatie, geen herflash-flow (flashen blijft handmatig via BOOTSEL/UF2)

## ELRS-Lua-menu voor in het veld (geparkeerd)
- Pas relevant als tunen zonder laptop nodig blijkt; USB/web-TUI heeft voorrang (meer werk voor slechtere UI)
- Vereist: CRSF-telemetrie + device-discovery + parameter-lezen/schrijven op de FC, plus Lua-script voor het EdgeTX-menu
- Bestaande ELRS-Lua (link-instellingen) gewoon blijven gebruiken, dat kost niks

## Hoogte-modus: left stick = omhoog/omlaag i.p.v. throttle (later)
- In Acro kan dit niet zinvol: zonder hoogtemeting is "omhoog" gewoon throttle met een ander jasje (handmatig blijven corrigeren)
- Echte altitude-hold vereist een hoogtesensor: barometer (absoluut, buiten goed / binnen rumoerig) of ToF (precies 0–2m, binnen ideaal) — hardware staat nog niet op het board
- Als de sensor er is: cascaded regeling (hoogte → verticale snelheid → throttle) als extra `FlightMode` naast Angle/Rate; stick wordt dan klimsnelheid i.p.v. gasstand

## Per-task deadlines/watchdogs + centrale fout/failsafe-logging (morgen)
- Per taak een heartbeat/deadline bewaken (IMU, rate, attitude, receiver, ESC/workers) en bij overschrijding naar `Failsafe`/disarm; nu wordt IMU-stall alleen gelogd.
- Failsafe moet alle motoren direct stoppen en later weer veilig te herstellen zijn.
- Fouten/failsafe-redenen nu verspreid over `State`, `ArmBlockFlags`, `SystemErrorFlags`, `FailsafeAction` en losse tellers; samenbrengen in één duidelijke fout/failsafe-status met reden/severity.
- Overgangen (arm/disarm/failsafe/calibratie/tilt) één keer gestructureerd loggen i.p.v. verspreide `defmt`-regels; ook zichtbaar in [DIAG]/quiet-overzicht.

## Blackbox / gyro-capture + telemetrie (morgen/daarna)
- Gyro/accel + setpoints/PID-output vastleggen voor filter- en PID-tuning op echte motorruis.
- Eerst eenvoudige capture: ringbuffer in RAM of flash (of USB-stream) met vaste header en sample-rate; daarna dump/analyse.
- Spectrum/FFT-analyse en validatie van RPM-notch, dynamic notch en D-term cutoff.
- Later USB-CDC/WebSerial-telemetrie en dashboard hiervoor hergebruiken.

## Actuatorpool / logische→fysieke mapping (na eerste tests)
- Logische motor/servo-kanalen loskoppelen van pins/PIO-SM's/PWM-slices.
- Runtime mapping: `logical_index`, `pin`, `kind` (DShot/PWM), `reversed`; outputs alleen alloceren wat gebruikt wordt.
- Validatie tegen RP2350-pinmux en resource-limieten (max 4 DShot op PIO0, slice-deling voor servo's).
- Board-oriëntatie/mounting (board alignment quaternion/rotatie) configureerbaar maken i.p.v. alleen impliciete sensorassen.
- Config later in flash (magic/versie/CRC), samen met accel-offset/actuatormap/board-rotatie.

## Web-configurator / motor-test (later, bovenop actuatorpool)
- USB-CDC-task aanzetten (usb_dev bestaat al, maar er draait nog geen taak).
- Protocol (postcard/WebSerial): motor N op X% draaien, alles stoppen, RPM/telemetrie teruglezen.
- Webpagina: stap voor stap output laten draaien (props eraf), fysieke motorpositie kiezen, mapping opslaan.
- Veiligheidsinterlocks: alleen disarmed, throttle-limiet, automatische timeout, stop bij USB/linkverlies, nooit armen tijdens motor-test.
- Configuratie in flash opslaan kan daarna samen met accel-calibratie.
- Zelfde configurator voor frame/template kiezen, custom outputmapping en eventueel module-configuratie.

## Vehicle/frame-abstractie: rotary wing, fixed wing, rover (later)
- Frame niet hard aan tri-copter/motor-mixer vastmaken: gezamenlijke control-/mixer-interface met meerdere vehicle-types.
- Rotary wing: bestaande tri/quad etc.; fixed wing: motoren + servo's (aileron/elevator/rudder/throttle); rover: drive/throttle + steering-servo of differentieel.
- Per type aangeven welke capabilities/outputs en sensoren nodig zijn; veilige arming-/failsafe-regels verschillen per type (bijv. rover hoeft niet tilt-check zoals multicopter, maar wel neutrale input/rem).
- Templates per frame (bijv. quad X, tri, fixed-wing, rover) met logische posities en mixer-relaties.

## Module-ondersteuning via capabilities + vast contract/interface
- Modules (bijv. dropper, GPS, sensor, extra actuator) exposen een manifest/capabilities: module-type, protocolversie, benodigde resources, commando's/telemetrie.
- Vast contract/interface per capability (bijv. `Dropper` met `arm/release/status`, `ServoOutput`, `GpsFix`), zodat frame/FC alleen tegen capabilities praat.
- Transportlaag gescheiden van module-contract: **uiteindelijk CAN**, **testen via UART**. Zelfde manifest/commando/telemetrie-payload, andere link-driver (framing/IDs/flow control per transport).
- CAN-driver later board-specifiek invullen (RP2350 heeft geen ingebouwde CAN-controller; externe CAN-controller of board-oplossing kiezen); UART-driver eerst bouwen voor snelle module-tests.
- Startup discovery/probing op de actieve bus (eerst UART, later CAN) en koppeling aan de juiste driver; afwezig/onbekend/fout zichtbaar in centrale module-status.
- Eerste testmodule: dropper met startup-herkenning en veilige interlock (alleen disarmed/arming-schakelaar), eerst over UART getest.

## Frame-/EEPROM-identiteit en outputmapping (later)
- Frame-descriptor met: frame-type/template, oriented logical outputs (bijv. quad: motor 0 links-voor, 1 rechts-voor, 2 links-achter, 3 rechts-achter of custom), fysieke pin/PIO/PWM-mapping, omkering, board-oriëntatie, versie/magic/CRC.
- Bij boot: descriptor lezen en valideren → actuatorpool/frame/mixer configureren; bij ontbreken/corrupt terugvallen op default/template of web-config.
- Overschrijven kan via web-configurator (custom frame/template) en later via flash/EEPROM-write; schrijven alleen disarmed.
- EEPROM nog niet aanwezig: eerst abstractie `FrameConfigSource` (hardcoded/template, USB-CDC-bericht, flash-sector, I2C-EEPROM).
- Emulatie-opties: (1) hardcoded/compile-time template voor parser/actuatorpool-tests; (2) USB-CDC/WebSerial gestuurd frame-descriptor; (3) spare MCU als I2C-slave op bijv. 0x50 die 24Cxx-EEPROM-readgedrag nabootst (adres schrijven + N bytes lezen); (4) UART-module/MCU die descriptor verstuurt. Voor echte 24Cxx-compatibiliteit is I2C-slave-emulatie het meest realistisch; USB is het minste hardwarewerk.

## Safety/arming + VQF-init + accel-cal/flash (geparkeerd, na VQF-piekonderzoek)
- Bij boot standaard `CALIBRATING | ATTITUDE_NOT_READY` in `arm_errors`; receiver blijft `SYSTEM.can_arm()` checken.
- `ATTITUDE_NOT_READY` pas wissen in `attitude_task` na geldige VQF-update + tilt-check.
- Tijdens bestaande startup gyro-calibratie ook accel middelen en daarmee VQF initiële oriëntatie geven (zodat boot schuin direct juiste tilt geeft).
- Accelerometer-trim/level-calibratie (vlak oppervlak, offsets t.o.v. ±1g) achter een feature; ondersteunt waterpas rechtop en ondersteboven.
- Stilstandscheck toegevoegd (Welford variantie/std-dev over 2 s; blijft herhalen tot sensor stil ligt).
- Accel-offset voorlopig hardcoded in `config::ACCEL_OFFSET` uit bootlog; daarna persistente opslag in gereserveerde flash-sector (magic/versie/offsets/CRC), schrijven alleen disarmed.

## Attitude-queue / laatste-waarde optimalisatie (later)
- Nu: attitude-taak draint de SPSC IMU-queue en middelt gyro+accel over ~5 ms (boxcar), daarna VQF.
- Later indien nodig: queue vervangen door lock-free double-buffer/SeqLock met gefilterde gyro + accel, zodat attitude de laatste gefilterde waarde pakt zoals Betaflight (geen per-sample queue-copy in P0).
- Niet de ruwe gyro als "laatste waarde" gebruiken i.v.m. aliasing; uitsluitend de gefilterde gyro.
- Houd rekening met vaste VQF-sampleperiode: een mode-afhankelijke attitude-rate (bijv. 100 Hz rate / ~400–500 Hz angle) vraagt om passende dt/re-init of herbouw van VQF, niet alleen een andere timerperiode.
- Voorbeeld integer-decimatie vanuit 6803 Hz: /16 ≈ 425 Hz, /32 ≈ 213 Hz, /64 ≈ 106 Hz.
- Concrete uitwerking: `imu_task` telt samples en publiceert elke N-de sample (bijv. 14e/16e/68e) als attitude-sample richting de attitude-taak (queue of lock-free snapshot + wake/Signal), zodat attitude-rate exact `imu_rate / N` is en de VQF-`dt` daarop aansluit; verkies dit boven een losse timer om beat/jitter te voorkomen.
