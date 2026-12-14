# MC4-PlatformIO

Headless Arduino C++ IR-calibration and bench-test firmware for the **MC4.0** controller (ESP32, M5Stack Core2 profile).

> **Note:** `MC4-PlatformIO` is headless serial-monitor firmware for hardware verification, motor/servo bench pulses, and 6-way IR reflectance calibration. It does not render UI on the screen and replaces the default MCLab firmware when uploaded. See [Switching Back to MCLab Screen Firmware](#switching-back-to-mclab-screen-firmware) to restore the default firmware.

## VS Code + PlatformIO Quick Start

1. Open the `MC4-PlatformIO` folder in **VS Code** with the **PlatformIO IDE** extension (`platformio.platformio-ide`).
2. Select environment **`mc4`** (`platformio.ini`):
   - **Platform:** `espressif32@6.12.0`
   - **Board:** `m5stack-core2` (Arduino framework)
   - **Upload speed:** `230400` baud
   - **Monitor speed:** `115200` baud (`LF` line ending, `send_on_enter`)
3. Set your serial port in [platformio.ini](platformio.ini) (`upload_port` and `monitor_port`):
   - **macOS:** `/dev/cu.usbserial-*` (currently `/dev/cu.usbserial-59760007691`)
   - **Windows:** `COMx` (check Device Manager, e.g. `COM3`)
4. In **PlatformIO → Project Tasks → mc4 → General**, run **Build**, **Upload**, and **Monitor**.
   - **Important:** Close **Monitor** before uploading, flashing with `esptool.py`, or opening another program (such as MCLab) on the same serial port.

Configuration and pin/calibration constants live in [include/hardware.h](include/hardware.h); firmware logic lives in [src/main.cpp](src/main.cpp). Outputs start **disarmed** on boot; all motion commands are timed bench pulses for a raised chassis.

## Hardware Wiring

| Subsystem | Port / Bus | Pins | Address / Channel | Notes |
| --- | --- | --- | --- | --- |
| 6-way IR reflectance array (`S1`–`S6`) | **Port A** (Red Grove A, `Wire`) | `SDA GPIO32`, `SCL GPIO33` | I²C `0x6F` | Line/surface reflectance sensor |
| Drive motors & encoders | **Stack** (Internal I²C, `Wire1`) | `SDA GPIO21`, `SCL GPIO22` | I²C `0x24` | `M4` = front-left (`leftMotor = 4`), `M3` = back-right (`rightMotor = 3`) |
| Lower arm servo (`servo 1`) | **Port B** (Grove B) | `GPIO26` | LEDC channel `0` | Bench test limits `1400–1600` µs |
| Upper gripper servo (`servo 2`) | **Port C** (Grove C) | `GPIO14` | LEDC channel `1` | Secondary signal pin `GPIO13` (`portCSecondSignal`) |

> **Port D** (`GPIO35` / `GPIO34`) is input-only on this ESP32 and is not used for servo/output signals.

## Serial Monitor Command Reference

Send commands at `115200` baud (LF). Unrecognized input or `help` prints the command summary and active `hardware.h` config.

### Bus & Telemetry

| Command | Description |
| --- | --- |
| `scan` | Scan I²C buses: `PORT A` (expects `0x6F`) and `STACK` (expects `0x24`). |
| `read` | Print one full snapshot: `ir_gray[S1..S6]`, `gray_mode`, `enc[M1,M2,M3,M4]`, and `drive_vin` (mV). |
| `stream on` / `stream off` | Start or stop 5 Hz full telemetry streaming. |
| `line binary` | Switch IR sensor to binary mode `3` (`0=white`, `1=black`) and print one reading. |

### IR Sensor Direct Control

| Command | Description |
| --- | --- |
| `ir read` | Print a single IR frame (`mode` and `S1`–`S6`). |
| `ir gray` | Switch IR sensor to mode `2` (grayscale `0–255`). |
| `ir binary` | Switch IR sensor to mode `3` (binary `0=white 1=black`). |
| `ir raw` | Switch IR sensor to mode `15` (photosensitive raw). |
| `ir stream on` / `ir stream off` | Start or stop 5 Hz IR-only streaming. |
| `ir learn gray` | Trigger sensor onboard grayscale normalization learning (mode `4`, ~1 s). |
| `ir learn binary` | Trigger sensor onboard binary threshold learning (mode `5`, ~1 s). |
| `ir reset` | Reset the sensor's onboard normalization/calibration (mode `6`, ~1 s). **Avoid running unless re-learning lighting normalization.** |

### Host-Side IR Calibration & Filtering (`cal`)

Calibrations are saved to ESP32 NVS (`mc4_ir`) and override the built-in defaults in `include/hardware.h` until cleared.

| Command | Description |
| --- | --- |
| `cal white` | Step 1: sample modes `2` and `15` (8-sample average) with all 6 sensors over **white**. |
| `cal black` | Step 2: sample modes `2` and `15` over **black**, pick the higher-contrast mode, compute midpoint thresholds, and save to NVS. |
| `cal show` | Display active calibration (`mode`, `white`, `black`, `thresh`, `deb`, `gap`, polarity `B>W`/`B<W`). |
| `cal test` | Print one debounced calibrated reading (`bits` and per-channel `W`/`B` with raw value). |
| `cal stream on` / `cal stream off` | Start or stop 5 Hz calibrated `W`/`B` streaming. |
| `cal ch <1-6> white` | Rock a single channel (`1`–`6`) over white for 2 s (40 samples) to update its white reference and threshold, then save to NVS. |
| `cal thresh <1-6> <0-255>` | Manually set threshold (`0`–`255`) for channel `1`–`6` and save to NVS. |
| `cal debounce <1-6> <1-5>` | Set consecutive-sample debounce count (`1`–`5`) for channel `1`–`6` and save to NVS. |
| `cal clear` | Erase NVS calibration overrides (`mc4_ir`) and restore the built-in defaults from `include/hardware.h`. |

### Bench Motion & Safety (`arm` required)

| Command | Description |
| --- | --- |
| `arm` | Arm outputs for **one** motion command within 10 seconds. |
| `motor <1-4> <-35..35>` | Run a 300 ms PWM pulse on motor `1`–`4` (non-zero duty within `±35`; requires `drive_vin >= 500 mV`). |
| `drive <f\|b> <1..35>` | Pulse both drive motors forward (`f`) or backward (`b`) for 300 ms (requires `leftForward` and `rightForward` set to `1` or `-1` in `include/hardware.h`). |
| `servo <1\|2> <us>` | Pulse servo `1` (lower arm, `GPIO26`) or `2` (upper gripper, `GPIO14`) at `1400–1600` µs for 350 ms. |
| `stop` | Immediately stop any active pulse, turn off streaming, and disarm outputs. |

## Built-In Verified IR Calibration Defaults

[include/hardware.h](include/hardware.h) ships with verified 6-way IR grayscale defaults captured after onboard `ir learn gray` normalization (`B>W` polarity):

- **Mode:** `irCalMode = 2` (grayscale)
- **White reference (`S1`–`S6`):** `irWhiteRef = {2, 0, 0, 1, 0, 2}`
- **Black reference (`S1`–`S6`):** `irBlackRef = {249, 252, 253, 251, 253, 249}`
- **Thresholds (`S1`–`S6`):** `irThreshold = {125, 126, 126, 126, 126, 125}`
- **Debounce (`S1`–`S6`):** `irDebounce = {1, 1, 1, 1, 1, 1}`

On boot, the firmware loads these defaults first and applies any saved NVS overrides from `mc4_ir`.

> **Do not run `ir reset`** unless you intentionally want to wipe and re-learn the sensor's onboard lighting normalization (via `ir learn gray`), as the built-in calibration values above assume that onboard normalization state.

## Switching Back to MCLab Screen Firmware

Uploading `MC4-PlatformIO` replaces the application that boots on the MC4.0 controller with this headless C++ bench firmware. To restore the default **MCLab Screen** firmware:

1. **Close PlatformIO Serial Monitor** (and any other program using the serial port).
2. Flash `vendor-mc4.bin` at address `0x0` using `esptool.py` (replace the port with your macOS `/dev/cu.usbserial-*` or Windows `COMx` port):

```sh
~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/esptool.py \
  --chip esp32 --port /dev/cu.usbserial-59760007691 --baud 230400 \
  write_flash 0x0 vendor-mc4.bin
```

If `esptool.py` is installed globally on your `PATH`, you can run `esptool.py --chip esp32 --port <PORT> --baud 230400 write_flash 0x0 vendor-mc4.bin`.
