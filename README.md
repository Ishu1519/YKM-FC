# YKM-FC v2.0

A monorepo for the ESP32-C3 flight controller, ESP-12 WebSocket-to-ESP-NOW bridge, and phone RC controller. Hardware constraints and packet layout are fixed in [`.github/copilot-instructions.md`](.github/copilot-instructions.md).

> **Hardware status:** The original YKM-FC checkout contained documentation but no flight-controller firmware source. The v2 FC carries forward the control semantics from the supplied 315-line FC sketch, including throttle/arming gates, PID signs and limits, integration gating, QuadX mixing, and radio-loss disarm. The monorepo version has not been hardware-tested in this session. Verify it on a propeller-free bench before any powered motor test or flight; do not treat source constants as evidence of flight readiness.

## Architecture

```text
Phone browser
    │ Wi-Fi AP + WebSocket, ws://192.168.4.1:81/ (16-byte binary frame, 50 Hz)
    ▼
ESP-12 / ESP8266 transmitter bridge
    │ ESP-NOW, channel 1 (14-byte MessageRc, 50 Hz)
    ▼
ESP32-C3 SuperMini flight controller ── I2C ── MPU6050
    │
    └── Four 20 kHz, 8-bit PWM outputs ── motor drivers
```

The bridge hosts AP `YKM-DRONE` (`12345678`) at `192.168.4.1`. It receives eight little-endian `uint16_t` microsecond channels, converts AUX1–AUX4 to signed values, adds the 14-byte protocol checksum, and broadcasts over ESP-NOW. Edit `TARGET_FC_MAC` in the transmitter sketch to use a unicast peer; its default is broadcast.

## Repository layout

| Path | Purpose |
|---|---|
| `shared/protocol.h` | Packed radio packet, XOR checksum, AUX conversion |
| `firmware-fc/firmware-fc.ino` | ESP32-C3 receiver, MPU6050, filters, PID, mixer, motor failsafe |
| `firmware-tx/firmware-tx.ino` | ESP-12 SoftAP, WebSocket server, ESP-NOW transmitter |
| `app/controller_app.html` | Phone browser RC controller |
| `tests/protocol_test.cpp` | Host-side packet and helper checks |
| `tests/app_frame_test.js` | Phone frame emission and bridge contract check |

The phone controller is a lightweight recreation aligned with the source repository's [`web/controller_app.html`](https://github.com/Ishu1519/ESP-FC-ESP-NOW-Web-RC/blob/main/web/controller_app.html) and the required channel protocol.

## Branch preservation

The original checkout is preserved by `legacy-v1` at baseline commit `486a91d1ee9e55214ff40a1ad6167288a0b400cb`. This isolated worktree is on `ishu1519-ykm-fc-v2-rebuild`; the `main` branch is active in a separate checkout and was not modified directly. After reviewing and committing the v2 changes on this branch, fast-forward the main checkout with:

```powershell
# On the v2 worktree, after review:
git add -A
git commit -m "Rebuild YKM-FC monorepo as v2"

# From the main checkout (only succeeds if main can fast-forward):
git merge --ff-only ishu1519-ykm-fc-v2-rebuild
```

`--ff-only` leaves `main` unchanged if it has diverged.

## Fixed radio protocol

`MessageRc` is packed to exactly 14 bytes:

| Bytes | Field | Meaning |
|---:|---|---|
| 0 | `type` | `0x01` (`RC_DATA`) |
| 1–8 | `ch1`–`ch4` | Roll, pitch, throttle, yaw; `uint16_t`, 1000–2000 us |
| 9–12 | `ch5`–`ch8` | AUX1–AUX4; `int8_t`, -100 to +100 |
| 13 | `csum` | XOR of bytes 0–12 |

The phone frame is exactly 16 bytes: eight little-endian `uint16_t` values in roll, pitch, throttle, yaw, AUX1, AUX2, AUX3, AUX4 order. AUX1 greater than zero means armed. The ESP-12 rejects frames with a wrong length or channel outside 1000–2000 us.

## Flight controller pinout

| Function | ESP32-C3 SuperMini pin | Fixed setting |
|---|---:|---|
| Front-left motor (CW) | GPIO4 | LEDC, 20 kHz, 8-bit |
| Front-right motor (CCW) | GPIO5 | LEDC, 20 kHz, 8-bit |
| Back-left motor (CCW) | GPIO6 | LEDC, 20 kHz, 8-bit |
| Back-right motor (CW) | GPIO10 | LEDC, 20 kHz, 8-bit |
| MPU6050 SDA | GPIO8 | I2C, address `0x68` |
| MPU6050 SCL | GPIO9 | I2C, 400 kHz |

The MPU6050 is configured for 42 Hz DLPF (`0x1A = 0x03`), +/-250 deg/s gyro, and +/-2 g accelerometer. Boot calibration averages 400 stationary gyro samples. The requested 250 Hz loop, PT1 filters, complementary filter, PID gains, integral clamp, QuadX mixer, and minimum idle are declared in the FC sketch. A 500 ms loss of valid RC packets disarms and stops the motors. There is no battery ADC implementation.

## QuadX motor rotation map

```text
                         FRONT

             FL: GPIO4             FR: GPIO5
                CW                    CCW
                   \                /
                    \   MPU6050    /
                    /              \
                   /                \
             BL: GPIO6             BR: GPIO10
                CCW                   CW

                          BACK
```

These are the specified physical locations and motor rotations; confirm actual motor wiring and propeller orientation with props removed. Do not infer a safe flight direction from the diagram alone.

## Build and flash

Use the Arduino IDE with the **ESP32 by Espressif** board package and **ESP8266 by ESP8266 Community** package. Select **ESP32C3 Dev Module** for the FC and an ESP-12/ESP-12E board for the bridge. The FC sketch supports Arduino-ESP32 core 2.x and 3.x LEDC APIs. Install Markus Sattler's **WebSockets** library for the ESP8266 sketch. Open each `.ino` from its own directory and select the corresponding board and serial port.

1. Build and upload `firmware-tx/firmware-tx.ino` to the ESP-12. Join `YKM-DRONE` from the phone and verify the bridge's serial output says it is serving `192.168.4.1` and WebSocket port 81.
2. Build and upload `firmware-fc/firmware-fc.ino` to the ESP32-C3. Its serial output prints the station MAC and gyro calibration status.
3. Open `app/controller_app.html` in the phone browser while connected to the bridge AP. The default endpoint is `ws://192.168.4.1:81/`.

In Arduino IDE, choose **Sketch → Export Compiled Binary** for each sketch. For the ESP32-C3 export, merge the bootloader, partition table, and application binary, then flash the merged image:

```powershell
# Install esptool once if needed: python -m pip install esptool
python -m esptool --chip esp32c3 merge-bin --flash-mode dio --flash-size 4MB `
  -o firmware-fc-merged.bin `
  0x0 firmware-fc.ino.bootloader.bin `
  0x8000 firmware-fc.ino.partitions.bin `
  0x10000 firmware-fc.ino.bin
python -m esptool --chip esp32c3 --port COM5 --baud 460800 write-flash 0x0 firmware-fc-merged.bin
```

Some board-package configurations also export `boot_app0.bin`; include it only if the generated upload command lists it, at that command's offset (commonly `0xe000`).

The ESP8266 exported sketch binary can be flashed directly:

```powershell
python -m esptool --chip esp8266 --port COM5 --baud 460800 write-flash --flash-mode dio 0x0 firmware-tx.ino.bin
```

Replace `COM5` with the actual serial port and run these commands from the directory containing the exported files. If filenames or offsets differ for the selected board package, use its generated upload command/offsets. Never flash an application-only ESP32 `.bin` at `0x0`. Arduino IDE's normal **Upload** action is the safest option because it selects the correct image offsets automatically.

## Pre-flight and bench checks

1. Remove all propellers before powering either firmware for initial checks. Confirm the MPU6050 is stationary through boot calibration, the printed FC MAC is recorded if unicast is configured, and the ESP-12 AP is on channel 1.
2. With motors disconnected or propellers removed, connect the phone to `YKM-DRONE`, open the controller, and confirm the WebSocket status changes to connected and channel readouts move as expected.
3. Confirm the transmitter receives valid 16-byte frames and the FC responds only to `RC_DATA` packets with a valid checksum. Verify the bridge restores throttle and AUX1 to 1000 when phone frames stop.
4. Verify the FC's 500 ms radio-loss behavior stops all PWM outputs. Verify disarmed outputs stay zero. Test motor order and direction individually with propellers removed.
5. Before any flight test, inspect the frame, motor drivers, propeller orientation, battery/power wiring, and failsafe behavior. Start with a restrained, low-power test in a clear area; this source has not yet been flight-validated.

## Host-side protocol check

With a C++11 compiler installed, compile and run the portable protocol test from the repository root:

```powershell
g++ -std=c++11 -Wall -Wextra -Werror tests/protocol_test.cpp -o protocol_test.exe
.\protocol_test.exe
```

The phone-to-bridge frame test runs with Node.js:

```powershell
node .\tests\app_frame_test.js
```

## Hardware validation limitation

The Node test validates the app's emitted 16-byte little-endian frame and the bridge frame contract. `tests/protocol_test.cpp` covers protocol layout, AUX conversion, and checksum behavior, but could not be run here because no host C++ compiler is installed. Both firmware sketches were compiled with temporary PlatformIO projects (ESP32 Arduino core 2.0.17 and ESP8266 core 3.1.2), and the merged ESP32-C3 image command was checked. No board hardware is attached, so flashing and flight checks remain unverified.
