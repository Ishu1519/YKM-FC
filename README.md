# YKM-FC v2.0

Multi-target flight controller monorepo sharing a fixed 14-byte binary RC protocol (`shared/protocol.h`) across:

- **ESP32-C3 SuperMini (`firmware-fc-esp32c3/`)** — **Flight-Verified (30g AUW)**
- **BL602 Ai-WB2-M1-I + external 2.4 GHz IPEX PCB antenna (`firmware-fc-bl602/`)** — **Bench/HIL-Verified**
- **ESP-12 TX Bridge (`firmware-tx-esp12/`)** — Native `ESP8266WiFi.h` + `espnow.h` + `WebSocketsServer.h` (Port 81, AP `YKM-DRONE`, Channel 1, 50 Hz 14-byte TX; no `WifiEspNow.h`)
- **Phone Controller App (`app/`)** — Pulled from `Ishu1519/ESP-FC-ESP-NOW-Web-RC` (`app/index.html`) alongside `app/controller_app.html`

> [!NOTE]
> The previous YKM-FC codebase is archived unchanged on branch `legacy-v1` (commit `486a91d`).

## Validation Status

| Target | Status | Hardware Configuration | Radio Stack |
|---|---|---|---|
| **ESP32-C3 SuperMini** | **Flight-Verified (30g AUW)** | Motors FL=`GPIO4`, FR=`GPIO5`, BL=`GPIO6`, BR=`GPIO10` (20 kHz, 8-bit LEDC); MPU6050 SDA=`GPIO8`, SCL=`GPIO9` (`0x68`, 400 kHz, 42 Hz DLPF, `WHO_AM_I=0x68`); **no battery ADC** | Native `esp_now.h`, Channel 1 (`MAC 1C:DB:D4:35:F0:6C`) |
| **BL602 (Ai-WB2-M1-I)** | **Bench/HIL-Verified** | External 2.4 GHz IPEX PCB antenna attached; MPU-6500 compatible die (`WHO_AM_I=0x70`, vs. `WHO_AM_I=0x68` on ESP32-C3) on SDA=`GPIO21`, SCL=`GPIO0` (`0x68`, 400 kHz, 42 Hz DLPF); `PWM_CH0`/`PWM_CH1` unbound during bench test | Local `BL602-Arduino-Core` + hardened `bl602_blnow` (lock-free double-buffered 14-byte RC mailbox), Channel 1, 802.11b 1 Mbps DSSS (`MAC A8:17:10:D8:CF:3B`) |
| **ESP-12 TX Bridge** | **Source-Scaffolded** | SoftAP `YKM-DRONE` (`12345678`, `192.168.4.1`, Channel 1), WebSocket port `81`, 500 ms phone watchdog | Native `ESP8266WiFi.h` + `espnow.h` + `WebSocketsServer.h` (no `WifiEspNow.h`) |

## Architecture

```text
Phone Browser (app/index.html or app/controller_app.html)
    │ Wi-Fi SoftAP "YKM-DRONE" + WebSocket ws://192.168.4.1:81/ (16-byte LE binary frame)
    ▼
ESP-12 TX Bridge (firmware-tx-esp12/)
    │ Native ESP-NOW, Channel 1, 50 Hz, 14-byte MessageRc (XOR checksum)
    ▼
Flight Controller (Channel 1)
    ├── ESP32-C3 SuperMini (firmware-fc-esp32c3/) — Flight-Verified (30g AUW)
    └── BL602 Ai-WB2-M1-I (firmware-fc-bl602/)    — Bench/HIL-Verified (bl602_blnow)
```

## Repository Layout

| Path | Description |
|---|---|
| `shared/protocol.h` | Packed 14-byte `MessageRc` struct (`type=0x01`, `ch1`–`ch4` `uint16_t` 1000–2000 us, `ch5`–`ch8` `int8_t` -100..+100, XOR `csum`), `calcChecksum()`, `decodeLittleEndianU16()`, `encodeAux()` |
| `firmware-fc-esp32c3/` | ESP32-C3 flight controller firmware + `BENCHMARK_MODE` (forces motor pins `4, 5, 6, 10` `OUTPUT`/`LOW`, PWM=0) |
| `firmware-fc-bl602/` | BL602 bench/HIL firmware using `BL602-Arduino-Core` + hardened `bl602_blnow` (`blnow.c`, `blnow.h`) on Channel 1 (direct register-polling `8+6` byte FIFO-safe I2C on SDA=`GPIO21`, SCL=`GPIO0`, `1800 us` timeout, deglitch=`4`, 9-pulse SCL recovery, `PWM_CH0`/`PWM_CH1` unbound) |
| `firmware-tx-esp12/` | ESP8266 ESP-12 SoftAP + WebSocket (port 81) + native `espnow.h` 50 Hz bridge |
| `app/` | Web RC controller UI (`index.html` from `Ishu1519/ESP-FC-ESP-NOW-Web-RC` and `controller_app.html`) |
| `benchmarks/` | Raw serial benchmark logs (`esp32c3_bench.log`, `bl602_bench_hosal_before.log`, `bl602_bench.log`, `bl602_soak.log`) |
| `tests/` | Host protocol and WebSocket frame contract tests |
| `backups/` | Local-only flash backup directory (**ignored by `.gitignore`**) |

## Live Hardware Benchmark Results (1,000 Iterations, Motors OFF / PWM=0)

Baseline values are from [`benchmarks/esp32c3_bench.log`](benchmarks/esp32c3_bench.log) and [`benchmarks/bl602_bench_hosal_before.log`](benchmarks/bl602_bench_hosal_before.log). Both boards ran 1,000 iterations of the identical **400 kHz IMU 14-byte read + PT1 accel/gyro filter (0.85/0.15, 0.70/0.30) + complementary filter (0.98/0.02) + float PID (`kP=0.40, kI=0.15, kD=0.08, kP_yaw=0.85, kI_yaw=0.10, I_TERM_MAX=15.0f`) + QuadX mixer** loop while receiving live 50 Hz disarmed 14-byte `MessageRc` frames over the air on **Channel 1** from the peer board.

- **IMU die note:** ESP32-C3 carries an `MPU-6050` (`WHO_AM_I=0x68`), while the BL602 bench rig carries an `MPU-6500` compatible die (`WHO_AM_I=0x70`, I2C address `0x68`).
- **Capture timestamp (baseline OTA):** `2026-12-28 05:52:08 +0530` (ESP32-C3, `COM71`) and `2026-12-28 05:52:15 +0530` (BL602, `COM30`)
- **ESP32-C3 safety:** Original 4 MB drone flash backed up to `backups/esp32c3_drone_full_backup.bin` (4,194,304 bytes, SHA-256 `342B060731827D5CF305DA9AB96A8F4455AC814A7213BE1EB2C58EB0133FC7D6`) prior to flashing and restored + hash-verified immediately after capturing `benchmarks/esp32c3_bench.log`.

### Baseline OTA Loop Timing & Compute Comparison (Before BL602 I2C Hardening)

| Metric | ESP32-C3 SuperMini (`COM71`)<br>*RV32IMC @ 160 MHz, soft-float* | BL602 Ai-WB2-M1-I (`COM30`)<br>*RV32IMAFC @ 160 MHz, HW SP FPU (`ilp32f`)* |
|---|---:|---:|
| **Validation Label** | **Flight-Verified (30g AUW)** | **Bench/HIL-Verified** |
| **IMU `WHO_AM_I` (`0x68`)** | `0x68` (`SDA=8, SCL=9`) | `0x70` (`SDA=21, SCL=0`) |
| **Wall Time (1,000 iters)** | `589.782 ms` | `1118.261 ms` |
| **I2C Errors (out of 1,000)** | `0` | `34` |
| **Total Loop `min` / `p50` / `avg` (us)** | `559` / `560` / `577.16` | `403` / `405` / `1052.60` |
| **Total Loop `p95` / `p99` / `max` (us)** | `702` / `896` / `1180` | `508` / `19186` / `20248` |
| **Total Loop `jitter` / `stddev` (us)** | `621` / `65.01` | `19845` / `3417.43` |
| **Total Loop Max Rate (`avg`-based)** | `1732.6 Hz` | `950.0 Hz` |
| **CPU Budget at 250 Hz (`avg / 4000 us`)** | `14.43%` | `26.32%` |
| **I2C 14-Byte Read `min` / `p50` / `avg` (us)** | `452` / `452` / `464.69` | `393` / `395` / `1037.61` |
| **I2C 14-Byte Read `p95` / `p99` / `max` (us)** | `566` / `709` / `1001` | `448` / `19121` / `20172` |
| **Pure Math `min` / `p50` / `avg` (us)** | `107` / `108` / `112.47` | `9` / `10` / `14.99` |
| **Pure Math `p95` / `p99` / `max` (us)** | `139` / `212` / `589` | `60` / `76` / `280` |
| **Pure Math `jitter` / `stddev` (us)** | `482` / `22.37` | `271` / `16.59` |
| **Pure Math Max Rate (`avg`-based)** | `8891.5 Hz` | `66711.1 Hz` |

### Live Over-the-Air Channel 1 Packet Reception (Bidirectional ESP-NOW ↔ BL-NOW)

| Receiver | Peer TX Source | Valid / Raw / Invalid (During 1,000-iter Bench) | Valid / Raw / Invalid (3,000 ms Window) | RX Rate (3s Window) | Last RSSI | Decoded Last Frame (`ch1,ch2,ch3,ch4,ch5`) |
|---|---|---:|---:|---:|---:|---|
| **ESP32-C3 (`esp_now.h`)** | BL602 (`A8:17:10:D8:CF:3B`) | `30 / 30 / 0` | `151 / 151 / 0` | `50.33 Hz` | `-53 dBm` | `1500,1500,1000,1500,-100` |
| **BL602 (`bl602_blnow`)** | ESP32-C3 (`1C:DB:D4:35:F0:6C`) | `46 / 46 / 0` | `145 / 145 / 0` | `48.33 Hz` | `-51 dBm` (bench) / `-50 dBm` (window) | `1500,1500,1000,1500,-100` |

### BL602 I2C Hardening (Before vs. After)

- **Root cause:** Disassembling `libhosal.a` (`i2c_master_receive.constprop.0`) showed `hosal_i2c_mem_read` ignores `I2C_NAK_INT`/`I2C_ARB_INT`/`I2C_FER_INT`/`rx_fifo_overflow` and spins until its full `20 ms` timeout when the BL602's 2-word (`8-byte`) hardware RX FIFO overruns during a preempted 14-byte burst. A/B diagnostics on `COM30` confirmed `0/3,000` errors without active 50 Hz ESP-NOW Action frames, versus `34` errors during `46` live `blnow_rx` packets.
- **Fix (`firmware-fc-bl602/`):**
  - Hardened `blnow.c`: zero logging/heap, fast-reject header checks, and a lock-free double-buffered sequence-guarded 14-byte `MessageRc` mailbox (`blnow_read_latest_rc`).
  - Replaced `hosal_i2c_mem_read` with direct `I2C_BASE` register polling split into FIFO-safe `8 + 6` byte reads (`0x3B..0x42` + `0x43..0x48`, each fitting inside the 8-byte hardware RX FIFO), keeping global interrupts enabled, `deglitch=4`, `1800 us` timeout, and automatic 9-pulse `SCL` (`GPIO0`) bus recovery (which self-healed a transient boot-time stuck `SDA` line once on startup, `recover=1`, then `0` across all 12,000 iterations).
- **Verified logs:** Baseline [`benchmarks/bl602_bench_hosal_before.log`](benchmarks/bl602_bench_hosal_before.log) vs. hardened [`benchmarks/bl602_bench.log`](benchmarks/bl602_bench.log) and [`benchmarks/bl602_soak.log`](benchmarks/bl602_soak.log) (captured at `400 kHz` on `COM30`; `COM71` was left untouched after restore).

| BL602 Run (`COM30`, `400 kHz`, `WHO_AM_I=0x70`) | Iters | I2C Errors | Total `min`/`p50`/`avg`/`p99`/`max` (us) | Total Max Hz (`avg`) | Pure Math `p50`/`avg` (us) | CPU @ 250 Hz | Traffic Context |
|---|---:|---:|---|---:|---|---:|---|
| **Before** (`hosal_i2c_mem_read`) | `1,000` | `34` | `403` / `405` / `1052.60` / `19186` / `20248` | `950.0 Hz` | `10` / `14.99` | `26.32%` | `46/46` live Ch1 OTA `blnow_rx` (`0` invalid) |
| **After** (`LIVE_SNIFFER_1000`) | `1,000` | `0` | `510` / `522` / `531.10` / `773` / `1125` | `1882.9 Hz` | `12` / `17.85` | `13.28%` | `26` ambient Ch1 frames (`0` ESP-NOW TX) |
| **After** (`LIVE_SNIFFER_SOAK_5000`) | `5,000` | `0` | `510` / `520` / `530.08` / `745` / `1047` | `1886.5 Hz` | `10` / `16.40` | `13.25%` | `121` ambient Ch1 frames (`0` ESP-NOW TX) |
| **After** (`SYNTH_PREEMPT_50HZ_1000`) | `1,000` | `0` | `510` / `520` / `536.97` / `892` / `1027` | `1862.3 Hz` | `10` / `17.06` | `13.42%` | `32/32` valid (`0` invalid) via prio-15 task + `250 us` hold |
| **After** (`SYNTH_PREEMPT_50HZ_SOAK_5000`) | `5,000` | `0` | `510` / `520` / `535.94` / `816` / `1188` | `1865.9 Hz` | `10` / `16.80` | `13.40%` | `140/140` valid (`0` invalid) via prio-15 task + `250 us` hold |

> [!NOTE]
> Live 50 Hz OTA re-testing from `COM71` was intentionally skipped to avoid touching, opening, or resetting the restored ESP32-C3 flying drone. Instead, `COM30` was tested under both live ambient Channel 1 sniffer reception and a synthetic priority-15 FreeRTOS preemption task invoking `blnow_inject_for_test()` with a `250 us` CPU hold at 50 Hz.

### Key Measured Takeaways

1. **HW FPU Advantage on BL602:** Pure float attitude + PT1 + PID + QuadX mixer compute averaged **`14.99 us`** (`10 us` median) in the baseline run and **`16.40–17.85 us`** (`10–12 us` median) in the hardened runs versus **`112.47 us`** (`108 us` median) on ESP32-C3.
2. **I2C Determinism Fixed:** Replacing blocking `hosal_i2c_mem_read` with FIFO-safe `8 + 6` byte direct register polling cut BL602's `I2C_ERRORS` from **`34/1,000`** (`20,248 us` max, `950.0 Hz`) to **`0/12,000`** (`1,188 us` max worst-case across both 1,000-iter and 5,000-iter runs, `1,862–1,887 Hz`), outperforming ESP32-C3's baseline total loop average (`577.16 us`, `1,732.6 Hz`).
3. **Interoperability Confirmed:** Both directions of unencrypted 14-byte `MessageRc` on Channel 1 achieved **`0` invalid packets** (`151/151` into ESP32-C3 at `50.33 Hz`, `145/145` into BL602 at `48.33 Hz` in baseline OTA; `140/140` through the hardened `blnow.c` fast RC mailbox), with the BL602 using its external 2.4 GHz IPEX PCB antenna.

## Build & Safety Commands

```powershell
# Compile ESP32-C3 benchmark build (preserves HWCDC USB serial on COM71)
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio,FlashFreq=80 `
  --build-property "compiler.cpp.extra_flags=-DBENCHMARK_MODE" `
  firmware-fc-esp32c3

# Compile BL602 benchmark build (local BL602-Arduino-Core + native bl602_blnow)
arduino-cli compile --fqbn BL602:bl602:bl602 `
  --build-property "compiler.cpp.extra_flags=-DBENCHMARK_MODE -IC:/Users/ishan/YKM-FC/shared" `
  --build-property "compiler.c.extra_flags=-DBENCHMARK_MODE" `
  firmware-fc-bl602

# Backup & restore ESP32-C3 drone flash (backups/ is gitignored)
esptool --chip esp32c3 --port COM71 --baud 460800 read-flash 0 ALL backups/esp32c3_drone_full_backup.bin
esptool --chip esp32c3 --port COM71 --baud 460800 write-flash 0x0 backups/esp32c3_drone_full_backup.bin
```

## Note on Bench Mode Implementation

- In `firmware-fc-esp32c3/firmware-fc-esp32c3.ino`, `BENCHMARK_MODE` forces motor pins `{4, 5, 6, 10}` to `OUTPUT`/`LOW` immediately on boot without attaching LEDC PWM.
- In `firmware-fc-bl602/firmware-fc-bl602.ino`, `PWM_CH0`/`PWM_CH1` are never bound because `GPIO0` (SCL) and `GPIO21` (SDA) are assigned to I2C.
- `firmware-fc-bl602/blnow.c` adapts `wifi_mgmr_sniffer_register_phy` to `wifi_mgmr_sniffer_register` + `bl_rx_info_t` for compatibility with the installed `BL602:bl602` `0.1.0-alpha.4` Arduino core headers.
