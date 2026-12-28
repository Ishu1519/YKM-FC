# YKM-FC

A scratch-built 30 g AUW brushed 1S micro quadcopter flight controller running on an ESP32-C3 SuperMini, controlled over a 50 Hz 14-byte ESP-NOW link bridged from a browser WebSocket UI on an ESP-12 (ESP8266). The repository also holds an experimental BL602 FPU flight-controller port verified on the bench with hardware-in-the-loop timing logs.

<table>
  <tr>
    <td align="center"><img src="docs/images/v2-scale-sg90.jpg" alt="YKM-FC v2 quadcopter next to an SG90 9g micro servo" width="380"><br><sub>v2 airframe next to a Tower Pro SG90 (9 g) servo</sub></td>
    <td align="center"><img src="docs/images/v2-weight-30g.jpg" alt="YKM-FC v2 quadcopter weighing 30g on a digital scale" width="340"><br><sub>30 g AUW including 1S LiPo, motors, and wiring</sub></td>
  </tr>
</table>

## Verification Status

| Component | Status | Details |
|---|---|---|
| `firmware-fc-esp32c3/` | **Flight-verified** | 30 g AUW brushed 1S micro quad, `WHO_AM_I=0x68` MPU-6050 |
| `firmware-tx-esp12/` + `app/` | **Flight-verified** | ESP8266 WebSocket port 81 -> 50 Hz 14-byte ESP-NOW Ch. 1 bridge; web UI from [Ishu1519/ESP-FC-ESP-NOW-Web-RC](https://github.com/Ishu1519/ESP-FC-ESP-NOW-Web-RC) |
| `firmware-fc-bl602/` | **Bench/HIL-verified** | Ai-WB2-M1-I + external 2.4 GHz IPEX PCB antenna, `WHO_AM_I=0x70` MPU-6500, built on [Ishu1519/BL602-Arduino-Core](https://github.com/Ishu1519/BL602-Arduino-Core) |

The previous v1 documentation baseline is archived on branch `legacy-v1` (`486a91d`).

## System Architecture & Protocol

```text
Phone Browser (app/index.html)
  -> SoftAP "YKM-DRONE" (192.168.4.1), WebSocket ws://192.168.4.1:81/ (16 B LE uint16[8])
  -> ESP-12 TX Bridge (firmware-tx-esp12/, native ESP8266WiFi.h + espnow.h + WebSocketsServer.h)
  -> 14 B MessageRc, 802.11b, Channel 1, 50 Hz
  -> Flight Controller (ESP32-C3 or BL602)
```

`shared/protocol.h` defines the packed 14-byte `MessageRc` frame (verified via `static_assert`):

| Bytes | Field | Type | Range / Value |
|---:|---|---|---|
| `0` | `type` | `uint8_t` | `0x01` (`RC_DATA`) |
| `1..8` | `ch1`–`ch4` | `uint16_t` LE | Roll, pitch, throttle, yaw (`1000..2000` us) |
| `9..12` | `ch5`–`ch8` | `int8_t` | AUX1–AUX4 (`-100..+100`; `ch5 > 0` = armed) |
| `13` | `csum` | `uint8_t` | XOR of bytes `0..12` |

### ESP32-C3 SuperMini Pinout & Loop Settings

| Function | GPIO | Setting |
|---|---:|---|
| Motor FL (CW) / FR (CCW) | `4` / `5` | 20 kHz, 8-bit LEDC PWM |
| Motor BL (CCW) / BR (CW) | `6` / `10` | 20 kHz, 8-bit LEDC PWM |
| MPU-6050 SDA / SCL | `8` / `9` | I2C `0x68`, 400 kHz, 42 Hz DLPF (`0x1A=0x03`), +/-250 dps, +/-2 g |
| Control loop / radio failsafe | — | 250 Hz (`4000 us`), PT1 + complementary + float PID, 500 ms disarm timeout, no battery ADC |

## Hardware Iteration (v1 -> v2)

- **Mass cut (40 g -> 30 g):** Dropped redundant solder strip, tightened harness runs, and trimmed structure to reach 30 g AUW with the 1S LiPo strapped in the central ring.
- **Structural stiffness (cantilever -> closed truss):** Unbraced v1 cantilever arms flexed under thrust, feeding low-frequency vibration into the gyro and burning out a coreless motor; v2 ties all four motor pods together with a closed wooden perimeter truss.
- **Power distribution (central strip -> distributed nodes):** Replaced the crowded single perfboard MOSFET strip beside the IMU with four miniature MOSFET driver nodes mounted close to each motor to shorten high-current traces and free interior space.

<p align="center">
  <img src="docs/images/v2-underside-truss.jpg" alt="YKM-FC v2 underside showing closed wooden perimeter truss and distributed MOSFET nodes" width="460">
</p>

See the [Full Build Log & Photo Gallery](docs/build-log.md) for v1/v2 photos, level-jig alignment, macro MOSFET node details, and side-profile charging/switch layout.

## Optional BL602 FPU Port

An experimental port targets the Bouffalo Lab BL602 (Ai-WB2-M1-I, 160 MHz RV32IMAFC with hardware single-precision FPU) using [BL602-Arduino-Core](https://github.com/Ishu1519/BL602-Arduino-Core) and its native BL-NOW 802.11b stack on Channel 1. See the [Full BL602 Benchmark & I2C Hardening Report](docs/bl602-benchmark.md) for the `libhosal.a` FIFO root cause, polling driver fix, and raw log links.

<img src="docs/images/bl602-bench-rig.jpg" alt="BL602 Ai-WB2-M1-I bench rig with MPU-6500 and external 2.4 GHz IPEX PCB antenna" width="640">

| Metric | ESP32-C3 (soft-float) | BL602 (HOSAL, before) | BL602 (polling 8+6, after) |
|---|---|---|---|
| Pure math (p50 / avg) | 108 / 112.47 us | 10 / 14.99 us | 10 / 16.80 us |
| Total loop (avg / max) | 577.16 / 1180 us | 1052.60 / 20248 us | 535.94 / 1188 us |
| I2C errors | 0 / 1000 | 34 / 1000 | 0 / 5000 |
| Ch1 RX invalid frames | 0 (151/151 OTA) | 0 (145/145 OTA) | 0 (140/140 synthetic*) |

*\*Post-fix 5,000-iter 50 Hz preemption soak used a synthetic prio-15 task to avoid touching the restored ESP32-C3 drone; live OTA Ch.1 reception was verified in the initial capture (`0` invalid frames).*

## Quickstart & Flashing

Remove propellers before flashing or bench testing. Both FC sketches ship with `BENCHMARK_MODE` off by default.

```powershell
# 1. ESP32-C3 FC (flight firmware)
arduino-cli compile -u -p COM_FC --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio,FlashFreq=80 firmware-fc-esp32c3

# 2. ESP-12 TX bridge (install Links2004 WebSockets library; no WifiEspNow.h)
arduino-cli compile -u -p COM_TX --fqbn esp8266:esp8266:nodemcuv2 firmware-tx-esp12

# 3. Optional BL602 bench build (PWM_CH0/PWM_CH1 stay unbound on GPIO0/GPIO21)
arduino-cli compile --fqbn BL602:bl602:bl602 --build-property "compiler.cpp.extra_flags=-DBENCHMARK_MODE -I$(Get-Location)/shared" --build-property "compiler.c.extra_flags=-DBENCHMARK_MODE" firmware-fc-bl602
```

Join Wi-Fi AP `YKM-DRONE` (password `12345678`), open `app/index.html` (or `app/controller_app.html`) in a mobile browser, and verify telemetry connects to `ws://192.168.4.1:81/` with throttle at `1000` before arming (`AUX1 > 0`).

To run the host WebSocket/bridge frame contract test:

```powershell
node tests/app_frame_test.js
```

## Known Limitations

- No battery ADC or voltage-sag compensation yet; flight tuning shifts as the 1S LiPo drops under load.
- Angle-mode stabilization only (no acro/rate-mode switch, OSD, or return telemetry).
- The BL602 port is bench/HIL-verified only and has not yet been swapped into the airframe or flight-tested.
