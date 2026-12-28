# BL602 Port Benchmark & I2C Hardening Report

This report documents the hardware-in-the-loop comparison between the flight-verified ESP32-C3 SuperMini (`COM71`) and the bench/HIL-verified Bouffalo Lab BL602 Ai-WB2-M1-I (`COM30`), plus the root-cause analysis and fix for the `20 ms` HOSAL I2C timeouts observed during live Channel 1 RX.

- **BL602 Arduino core & BL-NOW stack:** [Ishu1519/BL602-Arduino-Core](https://github.com/Ishu1519/BL602-Arduino-Core) (local `BL602:bl602` `0.1.0-alpha.4` package)
- **Raw logs:**
  - [`benchmarks/esp32c3_bench.log`](../benchmarks/esp32c3_bench.log)
  - [`benchmarks/bl602_bench_hosal_before.log`](../benchmarks/bl602_bench_hosal_before.log)
  - [`benchmarks/bl602_bench.log`](../benchmarks/bl602_bench.log)
  - [`benchmarks/bl602_soak.log`](../benchmarks/bl602_soak.log)

<p align="center">
  <img src="images/bl602-bench-rig.jpg" alt="BL602 Ai-WB2-M1-I bench rig with MPU-6500 breakout and external 2.4 GHz IPEX PCB antenna" width="760">
</p>

## Hardware & Test Setup

Both targets ran `BENCHMARK_MODE` (motors forced off, `PWM=0`) with the identical 1,000-iteration loop: **400 kHz IMU 14-byte read (`0x3B..0x48`) + PT1 accel (0.85/0.15) & gyro (0.70/0.30) + complementary filter (0.98/0.02) + float PID (`kP=0.40, kI=0.15, kD=0.08, kP_yaw=0.85, kI_yaw=0.10, I_TERM_MAX=15.0f`) + QuadX mixer**.

| Parameter | ESP32-C3 SuperMini (`COM71`) | BL602 Ai-WB2-M1-I (`COM30`) |
|---|---|---|
| Architecture / Clock | RV32IMC @ 160 MHz (soft-float) | RV32IMAFC @ 160 MHz (HW SP FPU, `ilp32f`) |
| IMU Die / `WHO_AM_I` (`0x68`) | `MPU-6050` (`0x68`) | `MPU-6500` compatible die (`0x70`) |
| I2C Pins / Clock / DLPF | `SDA=GPIO8`, `SCL=GPIO9`, 400 kHz, 42 Hz | `SDA=GPIO21`, `SCL=GPIO0`, 400 kHz, 42 Hz |
| Radio / Antenna | Native `esp_now.h`, Ch. 1, PCB antenna | Native `bl602_blnow`, Ch. 1, external 2.4 GHz IPEX PCB |
| MAC Address | `1C:DB:D4:35:F0:6C` | `A8:17:10:D8:CF:3B` |
| Motor Safety in Bench | Pins `4,5,6,10` forced `OUTPUT`/`LOW` | `PWM_CH0`/`PWM_CH1` unbound (`GPIO0`/`GPIO21` used by I2C) |

> **Drone safety note:** Prior to flashing `BENCHMARK_MODE` to `COM71`, the full 4 MB flash was backed up to `backups/esp32c3_drone_full_backup.bin` (gitignored, 4,194,304 bytes, SHA-256 `342B060731827D5CF305DA9AB96A8F4455AC814A7213BE1EB2C58EB0133FC7D6`) and restored + hash-verified immediately after capturing `esp32c3_bench.log`. During the subsequent BL602 I2C hardening work, `COM71` was never opened, flashed, or reset.

## Baseline OTA Capture (Before BL602 I2C Hardening)

Captured `2026-12-28 05:52:08 +0530` (ESP32-C3) and `2026-12-28 05:52:15 +0530` (BL602) with live bidirectional 50 Hz 14-byte `MessageRc` transmission on Channel 1.

### Loop Timing (1,000 Iterations)

| Metric | ESP32-C3 (`esp32c3_bench.log`) | BL602 HOSAL (`bl602_bench_hosal_before.log`) |
|---|---:|---:|
| Wall time | `589.782 ms` | `1118.261 ms` |
| I2C errors | `0` | `34` |
| Total loop `min` / `p50` / `avg` (us) | `559` / `560` / `577.16` | `403` / `405` / `1052.60` |
| Total loop `p95` / `p99` / `max` (us) | `702` / `896` / `1180` | `508` / `19186` / `20248` |
| Total loop `jitter` / `stddev` (us) | `621` / `65.01` | `19845` / `3417.43` |
| Total loop max Hz (`avg`) | `1732.6 Hz` | `950.0 Hz` |
| CPU budget at 250 Hz (`avg / 4000 us`) | `14.43%` | `26.32%` |
| I2C 14-byte read `min` / `p50` / `avg` (us) | `452` / `452` / `464.69` | `393` / `395` / `1037.61` |
| I2C 14-byte read `p95` / `p99` / `max` (us) | `566` / `709` / `1001` | `448` / `19121` / `20172` |
| Pure math `min` / `p50` / `avg` (us) | `107` / `108` / `112.47` | `9` / `10` / `14.99` |
| Pure math `p95` / `p99` / `max` (us) | `139` / `212` / `589` | `60` / `76` / `280` |
| Pure math `jitter` / `stddev` (us) | `482` / `22.37` | `271` / `16.59` |
| Pure math max Hz (`avg`) | `8891.5 Hz` | `66711.1 Hz` |

### Live Over-the-Air Channel 1 Reception

| Receiver | Peer TX Source | Valid / Raw / Invalid (Bench) | Valid / Raw / Invalid (3 s Window) | 3 s Rate | Last RSSI | Last Frame (`ch1..ch5`) |
|---|---|---:|---:|---:|---:|---|
| ESP32-C3 (`esp_now.h`) | BL602 (`A8:17:10:D8:CF:3B`) | `30 / 30 / 0` | `151 / 151 / 0` | `50.33 Hz` | `-53 dBm` | `1500,1500,1000,1500,-100` |
| BL602 (`bl602_blnow`) | ESP32-C3 (`1C:DB:D4:35:F0:6C`) | `46 / 46 / 0` | `145 / 145 / 0` | `48.33 Hz` | `-51` / `-50 dBm` | `1500,1500,1000,1500,-100` |

## Root Cause of the 34 BL602 `20 ms` HOSAL Timeouts

1. **A/B isolation on `COM30`:** Running 1,000-iteration HOSAL reads with sniffer OFF, `bl602_blnow` sniffer ON with zero Action frames, and raw sniffer ON (5 ambient frames) produced **`0/3,000` errors** (`max = 444 us`, `563 us`, and `493 us` respectively). The 34 errors appeared only when live 50 Hz ESP-NOW Action frames woke the higher-priority Wi-Fi task (`34` errors during `46` live `blnow_rx` packets).
2. **`libhosal.a` RX FIFO overrun bug:** Disassembling `i2c_master_receive.constprop.0` in `libhosal.a` showed two defects:
   - The BL602 I2C hardware RX FIFO is only **2 words (8 bytes)** deep (`rx_fifo_cnt : 2` in `i2c_reg.h`). At 400 kHz, a 14-byte burst fills and overflows the 8-byte FIFO if `arduino_task` (priority 5) is preempted for more than ~180 us by Wi-Fi RX processing.
   - `hosal_i2c_mem_read` does not check `I2C_NAK_INT`, `I2C_ARB_INT`, `I2C_FER_INT`, or `rx_fifo_overflow`. Once the FIFO drops data or misses end-of-transfer, it polls `bl_timer_now_us64()` + `__udivdi3()` until its full `20 ms` timeout expires.

## Implemented Fix (`firmware-fc-bl602/`)

1. **Hardened `blnow.c` sniffer callback:**
   - Verified zero logging and zero heap allocation.
   - Added fast-reject header filtering (`(pkt[0] & 0xFC) != 0xD0`), inline 14-byte `MessageRc` + XOR checksum validation, and a lock-free double-buffered sequence-guarded mailbox (`blnow_read_latest_rc`) so reads never tear or block.
   - Adapted `wifi_mgmr_sniffer_register_phy` (`bl_rx_phy_info_t`) to `wifi_mgmr_sniffer_register` (`bl_rx_info_t`) for the installed `BL602:bl602` `0.1.0-alpha.4` SDK headers.
2. **Direct `I2C_BASE` polling driver (`8 + 6` FIFO-safe split):**
   - Replaced `hosal_i2c_mem_read` with direct register polling split into an **8-byte** read (`0x3B..0x42`) and a **6-byte** read (`0x43..0x48`). Because each transfer fits completely inside the 8-byte RX FIFO, Wi-Fi task preemption cannot overflow the FIFO even without disabling global interrupts.
   - Keeps `I2C_CR_I2C_*_EN = 1` and `I2C_CR_I2C_*_MASK = 1` so status bits latch for polling without firing IRQs, enables the hardware deglitch filter (`deglitch=4`), aborts immediately on `NAK`/`ARB`/`FER`/`OVF`, and enforces a `1800 us` timeout via `micros()`.
   - Adds automatic 9-pulse `SCL` (`GPIO0`) bus recovery + peripheral reset/re-mux (`GPIO_FUN_I2C`, pull-up enabled). On initial boot, this automatically cleared a transient stuck `SDA` line (`recover=1` before probing `WHO_AM_I=0x70`), followed by `0` recoveries across all 12,000 test iterations.
   - Remained at **400 kHz**; no 200 kHz fallback was required.

## Post-Fix Verification & Soak Results (`COM30`, `400 kHz`)

Captured `2026-12-28 06:09:59 +0530` into [`benchmarks/bl602_bench.log`](../benchmarks/bl602_bench.log) and [`benchmarks/bl602_soak.log`](../benchmarks/bl602_soak.log).

| Run Label | Iters | I2C Errors | Wall Time | Total `min`/`p50`/`avg`/`p99`/`max` (us) | Total Max Hz (`avg`) | I2C `p50`/`avg`/`max` (us) | Pure Math `p50`/`avg` (us) | CPU @ 250 Hz | Traffic Context |
|---|---:|---:|---:|---|---:|---|---|---:|---|
| **Before** (`hosal_i2c_mem_read`) | `1,000` | `34` | `1118.261 ms` | `403` / `405` / `1052.60` / `19186` / `20248` | `950.0 Hz` | `395` / `1037.61` / `20172` | `10` / `14.99` | `26.32%` | `46/46` live OTA Ch. 1 `blnow_rx` (`0` invalid) |
| `LIVE_SNIFFER_1000` | `1,000` | `0` | `598.615 ms` | `510` / `522` / `531.10` / `773` / `1125` | `1882.9 Hz` | `510` / `513.25` / `985` | `12` / `17.85` | `13.28%` | `26` ambient Ch. 1 frames (`0` ESP-NOW TX) |
| `LIVE_SNIFFER_SOAK_5000` | `5,000` | `0` | `2730.149 ms` | `510` / `520` / `530.08` / `745` / `1047` | `1886.5 Hz` | `510` / `513.68` / `952` | `10` / `16.40` | `13.25%` | `121` ambient Ch. 1 frames (`0` ESP-NOW TX) |
| `SYNTH_PREEMPT_50HZ_1000` | `1,000` | `0` | `604.980 ms` | `510` / `520` / `536.97` / `892` / `1027` | `1862.3 Hz` | `510` / `519.91` / `957` | `10` / `17.06` | `13.42%` | `32/32` valid (`0` invalid), prio-15 + `250 us` hold |
| `SYNTH_PREEMPT_50HZ_SOAK_5000` | `5,000` | `0` | `2759.744 ms` | `510` / `520` / `535.94` / `816` / `1188` | `1865.9 Hz` | `510` / `519.14` / `1032` | `10` / `16.80` | `13.40%` | `140/140` valid (`0` invalid), prio-15 + `250 us` hold |

### Caveat

Because `COM71` was left untouched after restoring the flying drone's original firmware, the post-fix 50 Hz preemption runs used a synthetic priority-15 FreeRTOS task invoking `blnow_inject_for_test()` with a `250 us` CPU hold (longer than the ~180 us window that overruns an 8-byte FIFO during a single 14-byte burst). Re-running a live two-board OTA soak alongside a dedicated transmitter before airframe flight testing is still recommended.

### Tradeoff

Splitting 14 bytes into two sub-addressed transactions (`8 + 6`) adds ~115 us to median I2C read time (`395 us` -> `510 us`), yet still delivers a faster average total loop (`530–537 us`, `1,862–1,887 Hz`) than the ESP32-C3 (`577.16 us`, `1,732.6 Hz`) while dropping worst-case loop latency from `20,248 us` to `1,188 us` and cutting I2C errors from `34/1,000` to `0/12,000`.
