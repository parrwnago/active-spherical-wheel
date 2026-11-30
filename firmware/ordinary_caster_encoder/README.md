# Ordinary caster wheel encoder — Seeed XIAO ESP32-C6

This standalone Arduino sketch measures the ordinary/trailing caster **wheel rotation**, direction, and speed with two DRV5013 magnetic latches. It does not measure caster swivel angle, drive a motor, or change the spherical-caster models elsewhere in this repository.

The intended ring contains **64 alternating magnetic poles = 32 N/S pairs**. Each pair produces one electrical cycle; decoding all four quadrature edges gives **128 counts per mechanical revolution**. One count is 2.8125° or approximately 0.0490874 rad. These values describe the planned ring and must be checked on the assembled hardware.

Firmware **1.1.1 is uploaded on COM3** with a finer low-speed estimate, while retaining the original count-based speed as `rpm_window`. Build, flash hashes, runtime identity, stationary reporting, and manual forward/reverse/stop behavior have been verified. To view telemetry from the repository root in WSL, close any other serial program and run:

```bash
bash firmware/ordinary_caster_encoder/tools/encoder.sh monitor -Port COM3 -Seconds 60
```

## Board and dependencies

- Board: **Seeed Studio XIAO ESP32-C6**, not an ESP32-C3 or ESP32-S3.
- Arduino board package: **esp32 by Espressif Systems, version 3.3.2**.
- Arduino CLI board identifier: **`esp32:esp32:XIAO_ESP32C6`**.
- Sketch: `ordinary_caster_encoder.ino` in this directory.
- Serial: **115200 baud**, nominal **20 ms / 50 Hz** reports.

The selected core's XIAO ESP32-C6 variant maps **D0 to GPIO0** and **D1 to GPIO1**. The sketch uses explicit GPIO numbers and checks the board aliases at compile time. See [Seeed's XIAO ESP32-C6 board documentation](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/).

## Wiring

The purchased sensors are **DRV5013AGQLPGM, TO-92-3 LPG**, with open-drain outputs. Check the physical orientation against **Figure 4-2, page 3, and Table 4-1** of the [TI DRV5013 datasheet](https://www.ti.com/lit/ds/symlink/drv5013.pdf) before connecting the leads. Do not infer left/right lead order from an arbitrary viewing direction or from the SOT-23 package.

| Sensor connection | Channel A | Channel B |
| --- | --- | --- |
| Pin 1, VCC | XIAO 3V3 | XIAO 3V3 |
| Pin 2, GND | XIAO GND | XIAO GND |
| Pin 3, OUT | XIAO D0 / GPIO0 | XIAO D1 / GPIO1 |
| External output pull-up | 4.7 kΩ from OUT to 3V3 | 4.7 kΩ from OUT to 3V3 |
| Local bypass capacitor | 0.1 µF from VCC to GND | 0.1 µF from VCC to GND |

Use a shared ground and place each bypass capacitor close to its sensor. Pull outputs up to **3.3 V**. GPIO0/GPIO1 are not ESP32-C6 boot-strapping pins. The board, sensor orientation, and physical connections still need to match this table even if USB communication works.

The ideal sensor offset is 90 electrical degrees: **2.8125 mechanical degrees**, or an equivalent odd multiple modulo the magnetic cycle. The sensing-face orientation, actual pole alternation, gap, and offset determine whether a usable quadrature signal exists.

## Configuration and telemetry

The sketch exposes `HALL_A_GPIO = 0`, `HALL_B_GPIO = 1`, `COUNTS_PER_REV = 128`, `DIRECTION_SIGN`, the report interval, and speed stop settings near its start. Current firmware **1.1.1** retains **`DIRECTION_SIGN = -1`**, selected and motion-tested in 1.0.1 from the owner's forward/reverse tests. Clockwise is not assumed to be positive. The earlier full-turn captures below used firmware 1.0.0 with sign +1.

The serial telemetry field order is:

```text
ENC,t_us,count,angle_rad,rpm,A,B,invalid_transitions,revolutions,direction,dropped_reports,rpm_window,edge_period_us,edge_age_us,speed_valid
```

| Field | Meaning |
| --- | --- |
| `t_us` | Monotonic microseconds since boot |
| `count` | Signed cumulative count relative to the latest zero |
| `angle_rad` | Unwrapped relative angle: `count * 2*pi / 128` |
| `rpm` | Signed speed estimated from the latest valid edge period and its age; zero when unavailable or timed out |
| `A`, `B` | Raw input levels, each 0 or 1 |
| `invalid_transitions` | Cumulative sampled two-bit AB jumps; see diagnostic limits below |
| `revolutions` | Relative revolutions: `count / 128.0` |
| `direction` | Sign of the refined `rpm`: -1, 0, or +1 |
| `dropped_reports` | Reports omitted because USB serial output was unavailable or could not accept the line |
| `rpm_window` | Original signed count-change/elapsed-time speed estimate |
| `edge_period_us` | Latest acquired interval between valid adjacent edges in the same direction; zero while acquiring/reset |
| `edge_age_us` | Microseconds since the latest valid adjacent edge; zero before any such edge |
| `speed_valid` | 1 when the edge-period estimate is available and within its stop timeout; otherwise 0 |

Non-telemetry startup, identity, help, and command-response lines do not start with `ENC,`; a logger should parse only `ENC,` lines. Firmware **1.1.x uses schema 2**, announced in `# ID` with `speed_estimator=edge_period_age` and stop settings. The original eleven field positions are preserved and four fields are appended, but the original `rpm` field deliberately changes meaning: it is now the refined estimate, and `direction` follows that estimate. Consumers needing the old count/time speed should read `rpm_window`. Historical 1.0.x logs have eleven fields and their `rpm` remains the raw window estimate. The analyzer supports both formats.

Send these single-character commands from a serial terminal:

- `z`: zero relative position and restart the raw window-speed baseline; preserve physical edge-speed history.
- `i`: print firmware identity and configuration.
- `h`: print command help.

Only one program should open the serial port at a time. Close Serial Monitor before uploading or running a host logger. A `z` command establishes a relative origin, not an absolute wheel orientation.

### Low-speed estimate

At 128 CPR and a 20 ms report interval, one count produces a **23.4375 RPM** step in `rpm_window`. The new `rpm` instead measures time between adjacent quadrature edges. Two consecutive valid edges in the same direction are needed to acquire a period. A two-bit invalid transition or reversal clears the period and starts acquisition again. No debounce interval discards magnetic edges, and PCNT position counting remains unchanged at **128 CPR / 2.8125° per count**.

For an acquired period, the estimate is:

```text
rpm = signed_direction * 60,000,000 / (128 * max(edge_period_us, edge_age_us))
stop_age_us = min(3,000,000, max(200,000, 3 * edge_period_us))
```

While the latest edge is younger than its period, RPM holds the period estimate. When an expected next edge has not arrived, using edge age makes the estimate decay; this is a heuristic for slowing/stopping motion, not a new independent speed measurement. At the stop age, `speed_valid` becomes zero and RPM/direction become zero. Initial acquisition, reversal, invalid transitions, and expiry use the full maximum timeout to bound acquisition of a new same-direction interval. `z` changes the position origin and raw window baseline without erasing physical edge-speed history.

The defaults are `SPEED_STOP_TIMEOUT_US = 3000000`, `SPEED_STOP_MIN_US = 200000`, and `SPEED_STOP_PERIODS = 3`. Continuous ideal edge spacing must correspond to **strictly more than 0.15625 RPM** for acquisition with the 3 s maximum; approximately 0.2 RPM is within that range. Increase the maximum for slower motion, accepting a longer possible stop-detection delay. At 1 RPM, edges are **468,750 µs** apart and the adaptive stop age is **1.40625 s**. At faster speeds it can reach the 200 ms minimum.

Reports remain 50 Hz, while independent period information arrives only on a new edge; between edges the value holds or follows the age heuristic. A 1 µs timer step at 1 RPM corresponds ideally to about 0.00000213 RPM, but this is timer quantization, **not demonstrated speed accuracy or usable resolution**. ISR timing, magnet spacing, wheel-speed ripple, and the assembled waveform can dominate the result. Compare against an external reference to measure actual accuracy.

## Build and upload

In Arduino IDE, install the Espressif **esp32 3.3.2** board package using the [official package index](https://espressif.github.io/arduino-esp32/package_esp32_index.json). Open this directory's `.ino` file, select **XIAO_ESP32C6** under the ESP32 boards, enable **USB CDC On Boot**, select the board's current port, and upload. Then open Serial Monitor at 115200 baud. The helpers explicitly enable native USB CDC with the board option `CDCOnBoot=cdc`.

Equivalent Windows PowerShell commands with Arduino CLI installed and on `PATH` are:

```powershell
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.2 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc .\firmware\ordinary_caster_encoder
arduino-cli board list
arduino-cli upload --fqbn esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc --port COM3 .\firmware\ordinary_caster_encoder
arduino-cli monitor --port COM3 --config baudrate=115200
```

Run these from the repository root. `COM3` is the port detected during the earlier connection check; use the current port from `board list` if it changes. An upload resets the board and replaces its application firmware.

### WSL and Windows helper scripts

The repository's helper stages the sketch and build into Windows `%LOCALAPPDATA%\Temp\hamr-ordinary-caster-encoder` so Arduino does not compile from a WSL UNC path. Windows Arduino CLI must already be installed. From the repository root in WSL:

```bash
bash firmware/ordinary_caster_encoder/tools/encoder.sh build
bash firmware/ordinary_caster_encoder/tools/encoder.sh upload -Port COM3
bash firmware/ordinary_caster_encoder/tools/encoder.sh capture -Port COM3 -Seconds 10
bash firmware/ordinary_caster_encoder/tools/encoder.sh capture -Port COM3 -Seconds 10 -ZeroAfterSeconds 3
bash firmware/ordinary_caster_encoder/tools/encoder.sh monitor -Port COM3 -Seconds 60
```

`upload` builds before flashing. `capture` writes a timestamped log under `firmware/ordinary_caster_encoder/captures/` by default; override it with `-Output` and a Windows path or UNC path. Captures are ignored by Git. The helper drains queued serial data for one second before starting the recorded window, avoiding old USB backlog in the measurements. `-ZeroAfterSeconds 3` sends `z` three seconds into the capture so its response can be checked. The bounded monitor prints received lines to the terminal.

Optional `-StopFile <Windows-or-UNC-path>` lets a capture stop cleanly when that file is created. The path must not exist when capture starts; the helper rejects an existing stop file.

The underlying helper also runs from Windows PowerShell:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\firmware\ordinary_caster_encoder\tools\encoder.ps1 -Action build
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\firmware\ordinary_caster_encoder\tools\encoder.ps1 -Action upload -Port COM3
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\firmware\ordinary_caster_encoder\tools\encoder.ps1 -Action capture -Port COM3 -Seconds 10
```

Analyze a capture in WSL with:

```bash
python3 firmware/ordinary_caster_encoder/tools/analyze_capture.py firmware/ordinary_caster_encoder/captures/<capture-name>.log
python3 firmware/ordinary_caster_encoder/tools/analyze_capture.py firmware/ordinary_caster_encoder/captures/<capture-name>.log --require-static
```

The analyzer reports JSON containing parse checks, timing, count and channel ranges, and diagnostics. Fifteen-field schema-2 logs also report raw-window speed, distinct nonzero refined speeds, and valid period/age ranges; count/time consistency is checked against `rpm_window`. Eleven-field historical logs retain their original interpretation and summary shape. Use `--require-static` only after any speed-estimator stop timeout has elapsed and the wheel is intentionally stationary; it requires unchanged count, zero RPM, and no additional invalid observations. It cannot turn a stationary capture into evidence that the wheel produces 128 counts/revolution.

Optional plotting uses Matplotlib, available in the project's existing virtual environment. The logger and analyzer do not require it:

```bash
.venv/bin/python firmware/ordinary_caster_encoder/tools/plot_speed.py <schema2-log> --output <plot.png>
```

## Decoder and concurrency

The sketch uses the ESP32-C6 hardware PCNT unit with the modern `driver/pulse_cnt.h` API. Two edge/level channels count both edges of A and B; the opposite channel's level selects the direction. With `DIRECTION_SIGN = +1`, `00 -> 01 -> 11 -> 10 -> 00` is the positive Gray-state sequence. See [Espressif's PCNT quadrature documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/pcnt.html).

High/low limit watchpoints at ±30,000 update an application-owned unsigned 32-bit modular base. The driver's signed 32-bit accumulator is disabled. The main loop extends coherent base-plus-counter snapshots into a signed 64-bit cumulative count. This avoids depending on signed overflow in the driver and preserves count across reports. `z` changes a software origin and restarts the raw RPM baseline; it does not stop or clear the hardware counter or edge-speed history, so zeroing does not create a gap in edge counting or an artificial speed impulse.

The hardware counter resets before its watchpoint interrupt can update the base. A base-before/counter/base-after read detects a concurrent callback; a jump of at least 15,000 counts defers the snapshot until the pending callback has run. No individual input edge is filtered. Fewer than 15,000 actual counts must occur between accepted snapshots, which normally happen about every millisecond. Identity output includes `snapshot_deferrals` for this diagnostic. The GPIO handler uses the IDF interrupt service directly; the installed PCNT driver is not configured for interrupt operation while flash cache is disabled. Do not add flash writes during capture without revisiting that constraint.

Separate GPIO `CHANGE` interrupts sample both inputs together from one GPIO register read, record observed transitions that change both bits, and timestamp valid adjacent edges for the speed estimator. Diagnostic state is initialized from the real inputs at boot and shared snapshots use a critical section. The interrupt handler performs no serial output, heap allocation, delays, or floating-point work; the main loop computes and formats telemetry with a 64-bit monotonic microsecond timestamp. Espressif documents [`esp_timer_get_time()` for microsecond timing in tasks and ISRs](https://docs.espressif.com/projects/esp-idf/en/v5.5.1/esp32c6/api-reference/system/esp_timer.html#obtaining-current-time). Report time and edge-speed diagnostics come from a coherent snapshot so an edge cannot appear to occur after the report timestamp. A separate report deadline maintains the 20 ms cadence independently of the snapshot timestamp.

**The invalid-transition field is a diagnostic, not an error-correcting decoder.** GPIO interrupts can merge or miss observations, and PCNT processes physical edges independently. A reported two-bit jump does not insert two inferred software counts, but it also cannot undo ambiguous edges already seen by PCNT. Zero invalid observations therefore does not prove perfect quadrature, and an invalid observation does not directly identify the number of lost or extra counts. Check the actual waveform and full-turn repeatability when this diagnostic rises. No arbitrary software debounce or glitch filter is enabled.

## Breadboard and disappearing-USB troubleshooting

During setup, the owner reported that USB remained connected with the board removed from the wired breadboard, but disappeared when the board was inserted. The owner subsequently confirmed stable USB with **the XIAO alone in the empty breadboard**, then with **only 3V3 and GND connected to separate otherwise empty power rails**. Host rechecks found **COM3 present** after both stages. The owner then reconnected all wiring and reported apparent USB stability, without performing the proposed individual sensor-A power test. These wiring/stability reports are user-reported. The original wired-assembly USB fault's cause has not been established.

The first attempt to capture the reconnected assembly encountered a transient COM3 access-denied error; a retry opened the port but received no encoder telemetry. An esptool no-reset probe found the chip in its ROM bootloader. A hard reset after `read-mac` restored the existing application **without reflashing**. The subsequent wired-idle capture below confirmed telemetry and zero handling. A COM port being present alone does not prove the application is running; bootloader recovery does not establish the cause of the earlier disappearing-USB report.

Unplug USB before changing breadboard connections. Start with the XIAO alone on an otherwise empty breadboard and confirm that USB and identity telemetry remain available. Mount the two header rows across the center trench and check which five-hole strips are connected; different XIAO pins must not share a connected strip accidentally. Check the board's actual 3V3/GND labels against rail wiring, and account for breaks in power rails.

If the wiring fault recurs, isolate **sensor A power only**: unplug USB, connect sensor A **pin 1 VCC to 3V3**, **pin 2 (the center lead) GND to GND**, and **0.1 µF across pins 1 and 2**. Leave pin 3 OUT, D0, and D1 disconnected, then reconnect USB and check stability. Verify the TO-92 LPG orientation against **TI Rev. N Figure 4-2** rather than guessing left/right from a viewing angle. After stable sensor power is established, add its output circuit and test before adding the second sensor. Each completed output needs its own **4.7 kΩ pull-up to 3V3**, and each sensor needs its local **0.1 µF VCC-to-GND bypass**. The pull-ups do not connect to 5 V. This staged check narrows down the connection associated with USB loss without assuming whether the fault is a short, a misplaced lead, or something else.

## Physical calibration and acceptance checks

Mark a repeatable reference on the wheel and frame so full and partial revolutions can be aligned. Perform motion checks with the ring and sensors assembled on the **wheel rotation axis**.

1. **Boot and idle:** confirm identity and continuous telemetry after reset, including with a magnet near a sensor. Leave the wheel stationary and verify constant count and zero RPM. Either raw channel level can legitimately be high or low at rest.
2. **Channels and phase:** slowly turn the wheel and verify both A and B change. The sequence should follow adjacent states `00 -> 01 -> 11 -> 10 -> 00`, or its reverse. Check the actual ring has 64 alternating poles.
3. **Forward revolution:** send `z`, align the marks, and rotate exactly one mechanical turn. Expect a magnitude of 128 counts; set `DIRECTION_SIGN` so the chosen forward motion is positive, then rebuild and upload if it changes.
4. **Reverse revolution:** rotate back exactly one turn. Position should return near zero, while moving direction and RPM signs reverse. Repeat several cycles to check repeatability.
5. **Partial turns:** a quarter turn should be approximately 32 counts and a half turn approximately 64. Use the alignment marks to distinguish hand-positioning error from repeatable missed/extra counts.
6. **Zero:** send `z` while stationary and verify the next report is at zero relative count and angle. Turn again to confirm decoding continues normally. Avoid using a moving-wheel zero for mechanical calibration.
7. **Speed and report timing:** for a known motion over a measured time, compare count difference with `rpm_window = delta_count * 60 / (128 * elapsed_seconds)`, and compare refined `rpm` against the known speed after acquisition. Compare telemetry timestamp spacing with 20,000 µs. Use a longer count/time interval for low speeds.
8. **Noise and disconnect clues:** monitor invalid transitions, stable idle counts, and repeated-turn totals. One channel that never changes during a known full turn suggests wiring, pull-up, sensor, magnet, orientation, or gap trouble. A stationary signal alone cannot distinguish a stopped wheel from a disconnected sensor.

If counts are inconsistent, inspect power bypass, shared ground, pull-ups, signal wiring, sensor gap, phase spacing, and magnet polarity before changing CPR or adding filtering. A logic analyzer or oscilloscope helps distinguish electrical noise from an incorrectly assembled ring.

## Limits and verification status

This is an incremental measurement with no index or homing signal. Rebooting or zeroing loses the previous relative origin. It cannot establish an absolute wheel angle, caster swivel angle, or distance without additional information. Wheel radius is only required when converting rotation to travel distance or linear speed.

Current **1.1.1** work on **2026-10-21**:

| Check | Actual result |
| --- | --- |
| Speed-estimator build/upload | Passed for the same XIAO ESP32-C6 target/core; **257,180 bytes flash and 13,516 bytes static RAM**. Uploaded to COM3 with written flash hashes verified. Runtime identity reported 1.1.1, schema 2, sign -1, and `ready=1`. |
| Speed-estimator stationary capture | **251 samples over 5.005 s**, approximately **49.95 Hz**, with 20 ms median spacing and 16.002–25 ms range across the reporting phase/zero boundary. Count and both refined/raw RPM stayed zero, `speed_valid=0`, A/B stayed `00`, invalid observations stayed zero, and dropped reports stayed at 1,075. |
| Physical speed-motion check | Passed observed manual forward/pause/reverse/pause behavior: **4,533 samples over 90.656 s**, including idle, at approximately **49.99 Hz**. Median spacing 20 ms, range 15.002–36 ms. Refined RPM ranged **-4.538984 to +4.974108**, while raw-window RPM still had a 23.4375 maximum magnitude. Both directions and return to stopped reporting were observed. Invalid observations stayed zero and dropped reports stayed at 1,573. Count went **0 → 90 → 4** during approximate hand motion; this was not an exact-return or angle-accuracy test. |
| Physical stop behavior | The +90 count pause held for **14.7 s**, and the +4 count pause for **10.24 s**. Their first zero-speed reports had edge ages **1,080,400 µs** and **978,835 µs**, respectively. The final 100 reports had both RPM fields zero and `speed_valid=0`. |
| Native edge-speed tests | Passed synthetic continuous 1 RPM and 0.2 RPM at 50 Hz reports, adaptive fast/slow stop ages, acquisition/invalid/reversal resets, and preservation of physical speed through relative zeroing. These are software tests, not reference-speed measurements of the wheel. |
| Capture analyzer tests | Nine Python test cases passed, including unchanged complete summaries for seven historical captures, separate refined/window speed checks, adaptive timeout, and zero/drop boundaries. |

The following **historical 1.0.x position/count tests** were also performed on **2026-10-21**. Their eleven-field `rpm` is the old raw window estimate:

| Check | Actual result |
| --- | --- |
| Previous Arduino builds | Both passed with core **3.3.2**, target **`esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc`**. Firmware **1.0.1** used **255,974 bytes flash and 13,492 bytes static RAM**; initial 1.0.0 used 255,976 bytes flash and the same RAM. The initial build's 38 compiler warnings came from bundled IDF HAL flash headers; none came from the sketch. |
| Uploads | Initial **1.0.0** and calibrated **1.0.1** flashed the connected ESP32-C6 on **COM3** using esptool **5.1**; all written flash hashes verified. |
| USB identity and zero | Initial firmware **1.0.0** reported `ready=1` and `snapshot_deferrals=0`; `z` produced a `# ZERO` acknowledgment and zero relative count/angle/RPM. After the wired restart, **1.0.1** identity confirmed `direction_sign=-1`, `ready=1`, and `snapshot_deferrals=0`. |
| Board-only steady capture | **501 telemetry samples over 10.008 firmware seconds**, approximately **49.96 Hz**. Median spacing 20 ms, range 20–26 ms; zeroing restarts the reporting window. Count and RPM remained zero, A/B stayed `00`, and invalid observations stayed zero. The cumulative dropped-report counter was 1,947 at both ends, so no additional report drops occurred in this recorded window. |
| Wired-idle capture | After application reset recovery, **401 telemetry samples over 8.007 firmware seconds**, approximately **49.96 Hz**, with the owner asked to hold the wheel still. Median spacing 20 ms, range 20–26 ms. Count and RPM stayed zero, A/B stayed `10`, invalid observations stayed zero, and dropped reports stayed at 454. Identity reported `ready=1`, `snapshot_deferrals=0`, and `z` was acknowledged. This capture verifies the observed idle window; channel response to motion requires the separate turn test below. |
| Approximate forward turn | The owner reported about one full revolution in the chosen forward direction. Count changed **0 → -128**, exactly matching the magnitude expected from the planned 128 CPR, with `DIRECTION_SIGN=+1`. All four A/B states appeared, invalid observations stayed zero, and dropped reports stayed at 2,290. The 6,364-sample window covered 127.343 s, mostly idle, at approximately 49.97 Hz with 20 ms median spacing and 37 ms maximum spacing. |
| Approximate reverse return | The owner reported about one turn back. With the same firmware/sign and no intervening zero, count changed **-128 → 0**. All four A/B states appeared, invalid observations stayed zero, and dropped reports stayed at 3,170. The 3,691-sample window covered 73.836 s, mostly idle, at approximately 49.98 Hz with 20 ms median spacing and 20.998 ms maximum spacing. |
| Manual quarter/half turns on 1.0.1 | In the chosen forward direction, the quarter-turn pause held **+31 counts for 13.127 s**, then the half-turn pause held **+65 counts for 31.036 s**. These are each one count from the theoretical +32/+64 targets. Forward motion was positive with sign -1; all four A/B states appeared, invalid observations stayed zero, and dropped reports stayed at 375. The 5,375-sample window covered 107.553 s, mostly idle, at approximately 49.97 Hz with 20 ms median spacing and 35 ms maximum spacing. |
| Zero from nonzero position on 1.0.1 | A stationary capture began at **+65 counts** for 101 reports. After `# ZERO,t_us=125252981,count=0`, **all 199 subsequent reports had zero count, angle, and RPM**, with no artificial speed impulse. A/B stayed `11`, invalid observations stayed zero, and dropped reports stayed at 603. The 300-sample window covered 5.987 s at approximately 49.94 Hz with 20–26 ms spacing. |
| Native count/math tests | Passed with UndefinedBehaviorSanitizer, including modular rollover, cumulative counts beyond ±5 billion, snapshot deferral, relative zero, and speed/direction calculations. |
| Capture analyzer | Passed valid-input and timing checks, and rejected synthetic nonfinite values and inconsistent angle/count data. |

The [current speed build/upload record](validation/speed-build-and-upload.json) records firmware 1.1.1's hashes and configuration. Its stationary evidence is [speed-idle-111.log](validation/speed-idle-111.log) and the [idle summary](validation/speed-idle-111.json). The intermediate [1.1.0 idle log](validation/speed-idle-110.log) is retained as provenance; it does not describe the current binary.

The [motion log](validation/speed-motion-111.log), [motion summary](validation/speed-motion-111.json), and [stop holds](validation/speed-stop-holds-111.json) document the owner's confirmed forward/pause/reverse/pause test on 1.1.1. There were **2,030 valid speed samples** with edge periods from **94,238 to 612,044 µs**. One reported sample had refined **+2.055678 RPM while `rpm_window` was zero**. The 412 distinct nonzero RPM outputs include held-period and edge-age decay estimates; they are not 412 independent speed measurements. No external speed reference was used.

![Recorded refined RPM compared with raw count-window RPM during forward, pause, reverse, and pause](validation/speed-comparison-111.png)

The [historical 1.0.1 build/upload record](validation/final-build-and-upload.json) preserves that version's source and binary hashes, calibrated sign, and runtime identity. The [initial 1.0.0 record](validation/build-and-upload.json) preserves the first build's hashes and test history. Neither record describes the current 1.1.1 binary.

Raw evidence is in [board-only-steady.log](validation/board-only-steady.log), with its [analyzer summary](validation/board-only-steady.json). This capture was made **with the Hall sensors disconnected**. Inputs use the external-pull-up hardware design and are therefore floating when the wiring is absent. Its stable readings verify USB reporting and zero handling during that window; they do not validate sensor wiring or stationary encoder behavior.

The earlier [board-only-zero.log](validation/board-only-zero.log) includes USB startup backlog, a 267-report increase in the cumulative dropped counter while USB was unavailable, and floating-input count excursions from 0 to 2. It is retained as diagnostic evidence, not a clean static encoder test. The helper's one-second pre-capture drain was added before the steady capture. Dropped-report counters are cumulative since boot and can increase when the host has closed its serial connection.

The separate [wired-idle-02.log](validation/wired-idle-02.log) and [wired-idle summary](validation/wired-idle-02.json) describe the later capture with all wiring reconnected according to the owner. Its static telemetry is consistent with the requested idle condition, but unchanged A/B levels alone cannot prove that both Hall sensors are functioning.

The [wired-forward-01.log](validation/wired-forward-01.log) and [forward-turn summary](validation/wired-forward-01.json) show motion response from both channels and a count magnitude consistent with the planned 128 CPR for the owner's approximate manual turn. The subsequent [wired-reverse-01.log](validation/wired-reverse-01.log) and [reverse-turn summary](validation/wired-reverse-01.json) returned exactly to the original zero without an intervening zero command. Both were approximate manually aligned turns, not precision angle tests. They do not independently verify 64 physical poles, and 50 Hz raw A/B samples do not resolve every adjacent edge of the quadrature waveform. The chosen forward direction produced negative count under 1.0.0; uploaded version 1.0.1 selects `DIRECTION_SIGN=-1`, and its partial-turn capture confirms positive forward motion.

The [wired-partial-01.log](validation/wired-partial-01.log), [partial-turn summary](validation/wired-partial-01.json), and [stable-count holds](validation/wired-partial-01-holds.json) document the manual quarter/half-turn test on calibrated firmware 1.0.1. The +31/+65 holds are within **one count (2.8125° at 128 CPR)** of the nominal +32/+64 positions. The exact mechanical alignment was not independently measured, so these observations do not establish a precise angular error or its cause. CPR remains 128.

The [wired-zero-final.log](validation/wired-zero-final.log) and [final zero summary](validation/wired-zero-final.json) verify zeroing from the nonzero +65 position while stationary. The relative count and angle reset to zero, and RPM remained zero throughout the command; the software origin did not create a false motion report.

**Not measured in this run:** accuracy against an external constant-speed reference, repeated precisely aligned turns or long-run reliability, independent verification of all 64 magnetic poles, quadrature phase on an oscilloscope/logic analyzer, and explicit boot trials at varied magnetic-pole positions. The completed manual full/partial turns, wired idle, calibrated direction, and nonzero zeroing establish the observed behavior described above; they do not substitute for those precision and reliability measurements.

The count, zero, RPM, edge-speed, and modular rollover helpers can also be checked on Linux without a board:

```bash
g++ -std=c++11 -Wall -Wextra -Werror -fsanitize=undefined \
  -I firmware/ordinary_caster_encoder \
  firmware/ordinary_caster_encoder/tests/test_encoder_math.cpp \
  -o /tmp/hamr-encoder-math-tests
/tmp/hamr-encoder-math-tests
python3 -m unittest discover -s firmware/ordinary_caster_encoder/tests -p 'test_analyze_capture.py' -v
```

The native tests exercise signed and unsigned 32-bit boundaries, cumulative counts beyond ±5 billion, temporary PCNT-limit snapshot rejection, relative zeroing, RPM/direction math, and synthetic edge timing through acquisition, steady low speed, reversal, invalid transitions, and adaptive stop. The Python tests validate capture interpretation and retain historical results. These tests do not establish real quadrature or physical speed accuracy.
