# Codex Handoff: HAMR Ordinary Caster DIY Magnetic Encoder (Seeed XIAO ESP32-C6)

## Assignment

Finish and test the **ESP32 firmware for the home-built incremental encoder on the ordinary/trailing caster wheel** in the HAMR/CHUTNI caster-characterization project. The encoder consists of a custom 3D-printed ring containing alternating magnetic poles and **two DRV5013 Hall-effect latches** arranged as quadrature channels A and B.

**Scope:** measure caster **wheel rotation, direction, and speed**. This is a passive sensing system; it does **not** drive a motor. The ordinary caster **swivel/orientation encoder is a separate sensor/system**. Do not mix this firmware with the separate spherical-caster hemisphere encoders or assume that this magnetic encoder provides absolute angular position.

First inspect whatever ESP32 project/repository files are supplied. **Select the Seeed Studio XIAO ESP32-C6 board target and verify that GPIO0/GPIO1 correspond to D0/D1 in the selected framework.** Integrate into the existing framework and conventions (Arduino, PlatformIO, or ESP-IDF) rather than rewriting unrelated functionality. If no project is available, create a small standalone, documented implementation.

## Confirmed hardware

- **Hall sensors:** 2 x Texas Instruments **DRV5013AGQLPGM**, DigiKey part **296-41078-1-ND**.
- **Package:** TO-92-3, **LPG** through-hole (not the SOT-23 package).
- **Sensor type:** digital **bipolar magnetic latch**, **open-drain output**; suitable for 3.3 V operation.
- **Magnetic ring:** custom ring with **64 alternating north/south magnetic poles** total (**32 N/S pole pairs**), assuming the physical ring was assembled as planned.
- **Controller:** **Seeed Studio XIAO ESP32-C6** (confirmed by hardware owner). This is not an ESP32-C3 or ESP32-S3.
- **Interface:** two digital quadrature channels, no SPI/I2C encoder IC and no level shifter.

### Exact sensor pinout (TI TO-92 LPG/LPE top-view diagram)

| Sensor pin | Function |
|---|---|
| 1 | VCC |
| 2 | GND |
| 3 | OUT (open drain) |

**Important:** the TO-92 order differs from SOT-23. Check physical component orientation against **Figure 4-2, page 3** of TI's datasheet before soldering; do not guess left/right lead order from an arbitrary viewing angle.

### Final planned wiring

| Connection | Hall sensor A | Hall sensor B |
|---|---|---|
| Pin 1 VCC | XIAO **3V3** | XIAO **3V3** |
| Pin 2 GND | XIAO **GND** | XIAO **GND** |
| Pin 3 OUT | XIAO **D0** (Channel A) | XIAO **D1** (Channel B) |
| Output pull-up | **4.7 kOhm** from OUT to 3V3 | **4.7 kOhm** from OUT to 3V3 |
| Local bypass cap | **0.1 uF** from VCC to GND | **0.1 uF** from VCC to GND |

A minimum 0.01 uF bypass is specified by TI; 0.1 uF is our practical choice. The 4.7 kOhm pull-ups must connect each OUT line to **3.3 V, not 5 V**. Both sensor grounds and the ESP32 ground are common. The sensors are independently sensed but share the 3V3/GND rails.

#### Final board-specific GPIO assignment: XIAO ESP32-C6

**Confirmed Seeed XIAO ESP32-C6 header-to-chip mapping** (not applicable to C3/S3):

| Physical XIAO board label | ESP32-C6 chip GPIO | Encoder function |
|---|---|---|
| **D0 / A0** | **GPIO0** | Channel A, Hall sensor A Pin 3 OUT |
| **D1 / A1** | **GPIO1** | Channel B, Hall sensor B Pin 3 OUT |
| **3V3** | 3.3 V rail | Both sensors' Pin 1 VCC and both 4.7 kOhm pull-ups |
| **GND** | GND rail | Both sensors' Pin 2 GND and both local bypass capacitors |

The firmware must target **XIAO ESP32-C6 / ESP32-C6**, rather than a generic S3 or C3 build target. In Arduino-based firmware, explicit chip GPIO numbers may be used:

```cpp
static constexpr int HALL_A_GPIO = 0;  // XIAO ESP32-C6 D0
static constexpr int HALL_B_GPIO = 1;  // XIAO ESP32-C6 D1
static constexpr int COUNTS_PER_REV = 128;
```

For ESP-IDF, use `GPIO_NUM_0` and `GPIO_NUM_1` as appropriate. If using Arduino's `D0`/`D1` symbols instead, verify the installed Seeed/ESP32 board variant provides the intended aliases. Prefer unambiguous GPIO0/GPIO1 constants and document the physical labels.

**Boot clarification:** On the ESP32-C6, GPIO0 and GPIO1 are **not boot-strapping pins**. This is different from the earlier, now-superseded C3-specific warning. The ESP32-C6 strapping pins include GPIO4, GPIO5, GPIO8, GPIO9, and GPIO15; no pin reassignment is required for the planned D0/D1 Hall outputs solely for boot safety.

**PCNT clarification:** The **ESP32-C6 has a hardware PCNT peripheral**, and Espressif documents quadrature decoding using PCNT edge/level action configurations. Codex should prefer hardware PCNT if the project's framework/core and drivers support it cleanly; otherwise use interrupts on both GPIOs. On current ESP-IDF use `driver/pulse_cnt.h`, not the deprecated legacy `driver/pcnt.h` where feasible. Check the actual framework/version before choosing implementation.

## Encoder geometry and expected results

With 64 alternating magnetic poles around one full turn:

- **Pole pitch:** 360 degrees / 64 = **5.625 degrees per pole**.
- **Magnetic electrical cycles:** **32 cycles per full mechanical revolution** (one N/S pair is one cycle).
- **Ideal 90-degree electrical quadrature phase separation:** **2.8125 degrees mechanical** between sensors, or an equivalent odd multiple of this angle modulo the cycle, with correct magnetic sensing orientation.
- **x4 quadrature decoding:** 32 cycles/rev x 4 edges/cycle = **128 counts per revolution (CPR)**.
- **Angle per decoded count:** 360/128 = **2.8125 degrees**, or approximately **0.0490874 rad**.

These are **design expectations**. Verify the actual pole count, magnet alternation, sensor separation, and signal phase on the assembled ring. If there are missing/incorrectly oriented magnets or poor magnetic amplitude, the real count may be inaccurate.

**This is an incremental encoder, not an absolute encoder.** At power-up set the relative count/angle to zero, or allow a software zero command. There is no index/homing signal to recover an absolute wheel phase after reboot.

## Firmware functional requirements

1. Initialize A and B as **digital inputs**. External pull-ups are expected; the internal pull-up can be optional but is not the primary hardware design.
2. Implement **bidirectional x4 quadrature decoding**, responding to **both rising and falling edges of both channels**. Either:
   - use efficient GPIO `CHANGE` interrupts on both inputs with a four-state lookup table (quickest and portable for this low-count encoder), or
   - use the ESP32-C6 **PCNT quadrature** peripheral when supported by the project's core/ESP-IDF version; otherwise use interrupt-based decoding.
3. Use quadrature Gray-state order `00 -> 01 -> 11 -> 10 -> 00` for one count direction and the reverse order for the opposite. The installed forward direction may be the opposite: expose a `DIRECTION_SIGN` (+1/-1) setting and calibrate physically. **Do not assume CW is positive** before the installed orientation is checked.
4. For interrupt implementation, initialize the previous AB state at boot. A valid adjacent-state change increments or decrements by **one**. A transition changing both bits simultaneously (e.g. `00 -> 11`) is invalid: do **not** add two inferred counts. Track an invalid-transition diagnostic. Read both GPIOs together as closely as possible and ensure shared counter access is concurrency-safe.
5. Maintain a **signed cumulative count** so it can go negative under reverse rotation. Count must not reset automatically every reporting interval.
6. Compute at minimum:
   - `count` (signed, cumulative)
   - `angle_rad = count * 2*pi / 128` (unwrapped relative wheel angle)
   - `angle_deg = count * 360 / 128` (optional)
   - `revolutions = count / 128.0`
   - `rpm = (count_now - count_prev) / 128.0 * 60 / elapsed_seconds`
   - `direction = sign of observed motion`, with stationary = 0
   - A/B logic levels and invalid-transition count for debugging.
7. Use a real elapsed timestamp (`micros()` or a suitable monotonic clock). Handle unsigned microsecond timer rollover if relevant. Compute speed with a **configurable report interval**, initially **20 ms (50 Hz)**. At very low speeds, the fixed-window RPM estimate will be quantized; if needed, add a period-between-edges estimate and a stationary timeout or filtered speed, without altering raw counts.
8. Print **no logging, heap allocation, delays, or floating-point calculation inside the ISR**. All formatting and serial output must be in the main loop/task.
9. Avoid arbitrary software debounce times that discard valid magnetic transitions. If noise occurs, first inspect wiring, power bypass, gap, sensor phase, and pull-ups; only then add a justified glitch filter.
10. Support simple USB serial telemetry to a laptop for logging and eventual correlation with **Vicon/video/robot data**. For now, **115200 baud** and **50 Hz** are reasonable defaults, adjustable in constants. Include a monotonic timestamp so host-side synchronization is possible.
11. Provide a command or straightforward mechanism to **zero the relative count** safely, without pretending this establishes absolute mechanical orientation. A `z` command over Serial is sufficient.
12. Keep the code ready for later ROS/CSV logging but **do not** require BLE, Wi-Fi, ROS 2 transport, or motor-control integration for the first finished working version unless the existing repository specifically implements them.

### Suggested telemetry format

Use one stable, parseable serial line per report, e.g.:

```text
ENC,<t_us>,<count>,<angle_rad>,<rpm>,<A>,<B>,<invalid_transitions>
```

Example format only (not measured data):

```text
ENC,1345000,32,1.570796,15.0,1,0,0
```

If a different protocol is already established in the repo, follow it and document the actual field order and units. Include `CPR=128`, firmware version, board type, and GPIO assignments in a startup message or README.

## Required tests / acceptance criteria

1. **Build/flash check:** project compiles for the **Seeed Studio XIAO ESP32-C6** target and starts reliably, including when a magnet is near a sensor during power-up.
2. **Static:** stationary wheel holds constant count and reports approximately zero RPM; no continuous phantom counts.
3. **Channel diagnostics:** slowly move the ring, observe both A and B alternate high/low, and confirm an ordered quadrature sequence rather than only one toggling channel.
4. **One forward revolution:** manually rotate the wheel exactly one full mechanical turn. Target is **+128** counts (or **-128** before direction calibration), assuming verified 64 alternating poles and all transitions observed. Allow only a small tolerance in a hand-aligned test, then investigate systematic mismatches.
5. **One reverse revolution:** rotate back exactly one turn and return near the initial count; direction and RPM signs reverse.
6. **Partial angle:** quarter turn should yield approximately **32 counts**, and half turn approximately **64 counts**.
7. **Zeroing:** zero command sets relative position to zero safely while preserving functional decoding.
8. **Speed consistency:** at a steady known test speed, count/time and RPM are consistent; report rate stays near the configured value; no serial work blocks interrupts.
9. **Noise/phase:** invalid-transition count normally remains near zero. If it rises or counts are non-repeatable, document likely electrical or mechanical causes rather than masking them with a guessed CPR.
10. **Disconnect diagnostics:** identify (at least through documentation and A/B raw telemetry) stuck-high or stuck-low channels; a non-changing signal alone cannot prove whether the wheel is stationary or a sensor has failed.

## Deliverables requested from Codex

- Working firmware in the existing repo/framework, or a self-contained project if no code was provided.
- Clearly labeled ESP32-C6 constants (`HALL_A_GPIO = 0`, `HALL_B_GPIO = 1`, `COUNTS_PER_REV = 128`), direction sign, and report-rate settings.
- README: dependencies, actual board selected, build/upload/Serial Monitor steps, exact pinout, telemetry format, calibration procedure, limitations, and how to run the tests.
- A short explanation of the decoder architecture, interrupt/concurrency safety, zeroing, and limitations.
- State what was **actually compiled/tested** versus what still requires physical hardware validation. Do not claim hardware tests passed unless they were performed.
- Avoid modifications to unrelated spherical caster/hemisphere firmware.

## Facts still requiring confirmation, not assumptions

- Firmware framework, ESP32-C6 Arduino/ESP-IDF core version, and exact selected XIAO ESP32-C6 build target (board itself is confirmed).
- Whether the custom magnet ring was populated with the planned **64 alternating poles** and placed on the **wheel rotation** axis.
- Physical sensor spacing, sensing-face orientation, and working air gap.
- Which mechanical rotation direction should be called positive.
- Whether a particular binary communications protocol is required by the eventual host.
- Wheel effective rolling radius (needed only if we later want linear distance/speed, **not** required for angle and RPM).

## Datasheet / pin-map references

- TI DRV5013 (Rev. N), **page 3, Figure 4-2 and Table 4-1**: https://www.ti.com/lit/ds/symlink/drv5013.pdf
- TI exact purchased package family: https://www.ti.com/product/DRV5013/part-details/DRV5013AGQLPG
- **Seeed XIAO ESP32-C6 official pin map** (D0 = GPIO0; D1 = GPIO1): https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/
- **Espressif ESP32-C6 datasheet** (strapping/GPIO assignments): https://documentation.espressif.com/esp32-c6_datasheet_en.html
- **Espressif ESP32-C6 PCNT quadrature driver**: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/peripherals/pcnt.html
