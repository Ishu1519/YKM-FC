# YKM-FC v2 hardware and protocol constraints

Treat these values as fixed requirements. Do not silently change the wiring, radio channel, frame layout, update rates, safety timeouts, sensor configuration, or control constants.

## Shared radio protocol

- `shared/protocol.h` defines the packed 14-byte `MessageRc`: type `0x01`, four `uint16_t` channels (`ch1` roll, `ch2` pitch, `ch3` throttle, `ch4` yaw; each 1000–2000 us), four `int8_t` AUX channels (`ch5`–`ch8`; -100 to +100), then an XOR checksum over bytes 0–12.
- Keep `calcChecksum()` and `encodeAux()` portable between ESP32-C3 and ESP8266. Do not add padding or change field order or widths.
- AUX1 (`ch5`) above zero means armed.
- The phone-to-transmitter WebSocket payload is exactly eight little-endian `uint16_t` values (16 bytes), in roll, pitch, throttle, yaw, AUX1, AUX2, AUX3, AUX4 order. The transmitter converts each AUX pulse to signed -100..+100.

## ESP32-C3 flight controller

- Board: ESP32-C3 SuperMini. Motor PWM: 20 kHz, 8-bit LEDC; FL GPIO4 CW, FR GPIO5 CCW, BL GPIO6 CCW, BR GPIO10 CW.
- MPU6050: SDA GPIO8, SCL GPIO9, address `0x68`, I2C 400 kHz; DLPF register `0x1A = 0x03` (42 Hz), gyro +/-250 deg/s, accelerometer +/-2 g, and 400 stationary gyro samples at boot.
- Control loop: deterministic 250 Hz (4000 us); accel PT1 coefficients 0.85/0.15; gyro PT1 coefficients 0.70/0.30; complementary filter coefficients 0.98/0.02; PID gains `kP=0.40`, `kI=0.15`, `kD=0.08`, `kP_yaw=0.85`, `kI_yaw=0.10`; integral clamp `I_TERM_MAX=15.0f`; QuadX mixer; `minIdle=25`.
- A 500 ms radio packet timeout must disarm and stop all motors. Use native `<esp_now.h>`, `WIFI_STA`, and Wi-Fi channel 1; print the station MAC at boot.
- Do not add battery ADC code.

## ESP-12 transmitter

- Use native `<ESP8266WiFi.h>`, `<espnow.h>`, and Markus Sattler's `<WebSocketsServer.h>` only for Wi-Fi, ESP-NOW, and WebSockets. Do not use `WifiEspNow.h`.
- SoftAP: SSID `YKM-DRONE`, password `12345678`, IP `192.168.4.1`, channel 1. WebSocket server: port 81.
- Accept only 16-byte binary RC frames with eight little-endian 1000–2000 us channels. If no phone frame arrives for 500 ms, set throttle and AUX1 to 1000.
- Transmit a checksummed 14-byte `MessageRc` at 50 Hz (20 ms) using ESP-NOW on channel 1. `TARGET_FC_MAC` defaults to broadcast `FF:FF:FF:FF:FF:FF`.

## Phone controller

- Connect to `ws://192.168.4.1:81/` and send the specified 16-byte little-endian frame.
- Keep channel order and units identical to the bridge. A disconnect must disarm the UI.

If a requested change appears to conflict with one of these constraints, keep the constraints and call out the conflict instead of changing them implicitly.
