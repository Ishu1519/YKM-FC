#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <math.h>
#include <string.h>

#include "../shared/protocol.h"

#ifdef BENCHMARK_MODE
static constexpr bool kBenchmarkMode = true;
#else
static constexpr bool kBenchmarkMode = false;
#endif

namespace {

constexpr uint8_t MOTOR_FL_PIN = 4;
constexpr uint8_t MOTOR_FR_PIN = 5;
constexpr uint8_t MOTOR_BL_PIN = 6;
constexpr uint8_t MOTOR_BR_PIN = 10;
constexpr uint8_t MOTOR_PINS[] = {
    MOTOR_FL_PIN, MOTOR_FR_PIN, MOTOR_BL_PIN, MOTOR_BR_PIN};
constexpr uint8_t MOTOR_CHANNELS[] = {0, 1, 2, 3};

constexpr uint8_t MPU_SDA_PIN = 8;
constexpr uint8_t MPU_SCL_PIN = 9;
constexpr uint8_t MPU_ADDRESS = 0x68;
constexpr uint8_t WIFI_CHANNEL = 1;
constexpr uint32_t PWM_FREQUENCY = 20000;
constexpr uint8_t PWM_RESOLUTION = 8;
constexpr uint8_t MIN_IDLE = 25;
constexpr uint32_t LOOP_PERIOD_US = 4000;
constexpr uint32_t FAILSAFE_MS = 500;
constexpr float I_TERM_MAX = 15.0f;
constexpr float KP = 0.40f;
constexpr float KI = 0.15f;
constexpr float KD = 0.08f;
constexpr float KP_YAW = 0.85f;
constexpr float KI_YAW = 0.10f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
constexpr float DEGREES_PER_RADIAN = 57.2957795f;
constexpr float FIXED_DT = 0.004f;

uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

portMUX_TYPE rcMux = portMUX_INITIALIZER_UNLOCKED;
MessageRc latestRc = {};
uint32_t latestPacketMs = 0;
bool receivedPacket = false;
volatile uint32_t rxRawCount = 0;
volatile uint32_t rxValidCount = 0;
volatile uint32_t rxInvalidCount = 0;
volatile int8_t rxLastRssi = 0;
uint8_t rxLastSrcMac[6] = {0};

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;
float accelFilteredX = 0.0f;
float accelFilteredY = 0.0f;
float accelFilteredZ = 0.0f;
float gyroFilteredX = 0.0f;
float gyroFilteredY = 0.0f;
float gyroFilteredZ = 0.0f;
float rollEstimate = 0.0f;
float pitchEstimate = 0.0f;
float rollIntegral = 0.0f;
float pitchIntegral = 0.0f;
float yawIntegral = 0.0f;
float rollTrim = 0.0f;
float pitchTrim = 0.0f;
bool filtersInitialized = false;
uint8_t mpuWhoAmI = 0;
bool mpuOk = false;
bool radioOk = false;

uint32_t nextLoopUs = 0;
uint32_t lastDiagMs = 0;

struct MpuSample {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

bool writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readMpuSample(MpuSample &sample) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<uint8_t>(MPU_ADDRESS),
                       static_cast<size_t>(14), true) != 14) {
    return false;
  }

  const int16_t values[7] = {
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read()),
      static_cast<int16_t>((Wire.read() << 8) | Wire.read())};
  sample.ax = values[0];
  sample.ay = values[1];
  sample.az = values[2];
  sample.gx = values[4];
  sample.gy = values[5];
  sample.gz = values[6];
  return true;
}

void forceMotorsOffSafe() {
  for (uint8_t pin : MOTOR_PINS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

void stopMotors() {
  if (kBenchmarkMode) {
    forceMotorsOffSafe();
    return;
  }
  for (uint8_t i = 0; i < 4; ++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(MOTOR_PINS[i], 0);
#else
    ledcWrite(MOTOR_CHANNELS[i], 0);
#endif
  }
}

void setMotorOutputs(float frontLeft, float frontRight, float backLeft,
                     float backRight) {
  if (kBenchmarkMode) {
    forceMotorsOffSafe();
    return;
  }
  const float outputs[4] = {frontLeft, frontRight, backLeft, backRight};
  for (uint8_t i = 0; i < 4; ++i) {
    const float bounded = constrain(outputs[i], 0.0f, 255.0f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(MOTOR_PINS[i], static_cast<uint32_t>(bounded));
#else
    ledcWrite(MOTOR_CHANNELS[i], static_cast<uint32_t>(bounded));
#endif
  }
}

bool channelIsValid(uint16_t channel) {
  return channel >= 1000 && channel <= 2000;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data,
                int length) {
  const int8_t rssi = (info && info->rx_ctrl) ? static_cast<int8_t>(info->rx_ctrl->rssi) : 0;
  const uint8_t *src = info ? info->src_addr : nullptr;
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int length) {
  const int8_t rssi = 0;
  const uint8_t *src = mac;
#endif
  rxRawCount++;
  if (length != static_cast<int>(sizeof(MessageRc))) {
    rxInvalidCount++;
    return;
  }

  MessageRc packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.type != RC_DATA || packet.csum != calcChecksum(packet) ||
      !channelIsValid(packet.ch1) || !channelIsValid(packet.ch2) ||
      !channelIsValid(packet.ch3) || !channelIsValid(packet.ch4) ||
      packet.ch5 < -100 || packet.ch5 > 100 || packet.ch6 < -100 ||
      packet.ch6 > 100 || packet.ch7 < -100 || packet.ch7 > 100 ||
      packet.ch8 < -100 || packet.ch8 > 100) {
    rxInvalidCount++;
    return;
  }

  portENTER_CRITICAL(&rcMux);
  latestRc = packet;
  latestPacketMs = millis();
  receivedPacket = true;
  rxValidCount++;
  rxLastRssi = rssi;
  if (src) memcpy(rxLastSrcMac, src, 6);
  portEXIT_CRITICAL(&rcMux);
}

bool initializeMpu() {
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
  Wire.setClock(400000);
  delay(100);

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(static_cast<uint8_t>(MPU_ADDRESS),
                       static_cast<size_t>(1), true) != 1) {
    return false;
  }
  mpuWhoAmI = Wire.read();
  if (mpuWhoAmI != 0x68 && mpuWhoAmI != 0x70 && mpuWhoAmI != 0x71) {
    return false;
  }

  return writeMpuRegister(0x6B, 0x00) &&  // Wake up
         writeMpuRegister(0x1A, 0x03) &&  // 42 Hz DLPF
         writeMpuRegister(0x1B, 0x00) &&  // +/- 250 deg/s
         writeMpuRegister(0x1C, 0x00);    // +/- 2 g
}

void calibrateGyro() {
  int32_t sumX = 0;
  int32_t sumY = 0;
  int32_t sumZ = 0;
  uint16_t samples = 0;
  uint16_t attempts = 0;
  MpuSample sample;

  Serial.println("Keep the flight controller stationary: calibrating gyro...");
  while (samples < 400 && attempts < 1200) {
    if (readMpuSample(sample)) {
      sumX += sample.gx;
      sumY += sample.gy;
      sumZ += sample.gz;
      ++samples;
    }
    ++attempts;
    delay(3);
  }

  if (samples > 0) {
    gyroBiasX = static_cast<float>(sumX) / static_cast<float>(samples);
    gyroBiasY = static_cast<float>(sumY) / static_cast<float>(samples);
    gyroBiasZ = static_cast<float>(sumZ) / static_cast<float>(samples);
  }
  Serial.printf("Gyro calibration complete (%u samples): bias=(%.2f, %.2f, %.2f)\n",
                static_cast<unsigned>(samples), gyroBiasX, gyroBiasY, gyroBiasZ);
}

bool initializeRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (esp_wifi_set_promiscuous(true) != ESP_OK) return false;
  const esp_err_t channelResult =
      esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  const esp_err_t promiscuousResult = esp_wifi_set_promiscuous(false);
  if (channelResult != ESP_OK || promiscuousResult != ESP_OK) return false;

  Serial.print("ESP32-C3 STA MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.printf("ESP-NOW channel: %u\n", static_cast<unsigned>(WIFI_CHANNEL));

  if (esp_now_init() != ESP_OK) return false;
  if (esp_now_register_recv_cb(onDataRecv) != ESP_OK) return false;

  if (kBenchmarkMode) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = WIFI_CHANNEL;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
  }
  return true;
}

float clampIntegral(float value) {
  if (value < -I_TERM_MAX) return -I_TERM_MAX;
  if (value > I_TERM_MAX) return I_TERM_MAX;
  return value;
}

float clampFloat(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

float calculateAxisPid(float error, float measuredRate, float kp,
                       float integral, bool useDerivative) {
  return kp * error + integral + (useDerivative ? KD * measuredRate : 0.0f);
}

void computeImuAndMixer(const MpuSample &sample, const MessageRc &rc,
                        float dt, float outMotors[4]) {
  const float ax = static_cast<float>(sample.ax);
  const float ay = static_cast<float>(sample.ay);
  const float az = static_cast<float>(sample.az);
  const float gx = (sample.gx - gyroBiasX) / GYRO_LSB_PER_DPS;
  const float gy = (sample.gy - gyroBiasY) / GYRO_LSB_PER_DPS;
  const float gz = (sample.gz - gyroBiasZ) / GYRO_LSB_PER_DPS;

  if (!filtersInitialized) {
    accelFilteredX = ax;
    accelFilteredY = ay;
    accelFilteredZ = az;
    gyroFilteredX = gx;
    gyroFilteredY = gy;
    gyroFilteredZ = gz;
    rollEstimate = atan2f(ay, az) * DEGREES_PER_RADIAN;
    pitchEstimate =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * DEGREES_PER_RADIAN;
    filtersInitialized = true;
  } else {
    accelFilteredX = 0.85f * accelFilteredX + 0.15f * ax;
    accelFilteredY = 0.85f * accelFilteredY + 0.15f * ay;
    accelFilteredZ = 0.85f * accelFilteredZ + 0.15f * az;
    gyroFilteredX = 0.70f * gyroFilteredX + 0.30f * gx;
    gyroFilteredY = 0.70f * gyroFilteredY + 0.30f * gy;
    gyroFilteredZ = 0.70f * gyroFilteredZ + 0.30f * gz;

    const float accelRoll =
        atan2f(accelFilteredY, accelFilteredZ) * DEGREES_PER_RADIAN;
    const float accelPitch =
        atan2f(-accelFilteredX,
               sqrtf(accelFilteredY * accelFilteredY +
                     accelFilteredZ * accelFilteredZ)) *
        DEGREES_PER_RADIAN;
    rollEstimate =
        0.98f * (rollEstimate + gyroFilteredX * dt) + 0.02f * accelRoll;
    pitchEstimate =
        0.98f * (pitchEstimate + gyroFilteredY * dt) + 0.02f * accelPitch;
  }

  const float rollTarget = (static_cast<int32_t>(rc.ch1) - 1500) / 25.0f;
  const float pitchTarget = (static_cast<int32_t>(rc.ch2) - 1500) / 25.0f;
  const float yawRateTarget = (static_cast<int32_t>(rc.ch4) - 1500) / 10.0f;
  const float rollError = rollEstimate + rollTrim - rollTarget;
  const float pitchError = pitchEstimate + pitchTrim - pitchTarget;
  const float yawError = gyroFilteredZ - yawRateTarget;

  if (rc.ch3 > 1150) {
    rollIntegral = clampIntegral(rollIntegral + KI * rollError * dt);
    pitchIntegral = clampIntegral(pitchIntegral + KI * pitchError * dt);
    yawIntegral = clampIntegral(yawIntegral + KI_YAW * yawError * dt);
  } else {
    rollIntegral = 0.0f;
    pitchIntegral = 0.0f;
    yawIntegral = 0.0f;
  }

  const float rollCorrection = calculateAxisPid(
      rollError, gyroFilteredX, KP, rollIntegral, true);
  const float pitchCorrection = calculateAxisPid(
      pitchError, gyroFilteredY, KP, pitchIntegral, true);
  const float yawCorrection = calculateAxisPid(
      yawError, gyroFilteredZ, KP_YAW, yawIntegral, false);
  const float boundedRoll = clampFloat(rollCorrection, -45.0f, 45.0f);
  const float boundedPitch = clampFloat(pitchCorrection, -45.0f, 45.0f);
  const float boundedYaw = clampFloat(yawCorrection, -25.0f, 25.0f);

  const float throttle =
      (static_cast<float>(rc.ch3 - 1000) * 255.0f) / 1000.0f;
  const float fl = throttle + boundedPitch + boundedRoll - boundedYaw;
  const float fr = throttle + boundedPitch - boundedRoll + boundedYaw;
  const float bl = throttle - boundedPitch + boundedRoll + boundedYaw;
  const float br = throttle - boundedPitch - boundedRoll - boundedYaw;

  outMotors[0] = clampFloat(fl > MIN_IDLE ? fl : static_cast<float>(MIN_IDLE), 0.0f, 255.0f);
  outMotors[1] = clampFloat(fr > MIN_IDLE ? fr : static_cast<float>(MIN_IDLE), 0.0f, 255.0f);
  outMotors[2] = clampFloat(bl > MIN_IDLE ? bl : static_cast<float>(MIN_IDLE), 0.0f, 255.0f);
  outMotors[3] = clampFloat(br > MIN_IDLE ? br : static_cast<float>(MIN_IDLE), 0.0f, 255.0f);
}

bool updateImu(float &gyroX, float &gyroY, float &gyroZ, float dt) {
  MpuSample sample;
  if (!readMpuSample(sample)) return false;

  const float ax = static_cast<float>(sample.ax);
  const float ay = static_cast<float>(sample.ay);
  const float az = static_cast<float>(sample.az);
  const float gx = (sample.gx - gyroBiasX) / GYRO_LSB_PER_DPS;
  const float gy = (sample.gy - gyroBiasY) / GYRO_LSB_PER_DPS;
  const float gz = (sample.gz - gyroBiasZ) / GYRO_LSB_PER_DPS;

  if (!filtersInitialized) {
    accelFilteredX = ax;
    accelFilteredY = ay;
    accelFilteredZ = az;
    gyroFilteredX = gx;
    gyroFilteredY = gy;
    gyroFilteredZ = gz;
    rollEstimate = atan2f(ay, az) * DEGREES_PER_RADIAN;
    pitchEstimate =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * DEGREES_PER_RADIAN;
    filtersInitialized = true;
  } else {
    accelFilteredX = 0.85f * accelFilteredX + 0.15f * ax;
    accelFilteredY = 0.85f * accelFilteredY + 0.15f * ay;
    accelFilteredZ = 0.85f * accelFilteredZ + 0.15f * az;
    gyroFilteredX = 0.70f * gyroFilteredX + 0.30f * gx;
    gyroFilteredY = 0.70f * gyroFilteredY + 0.30f * gy;
    gyroFilteredZ = 0.70f * gyroFilteredZ + 0.30f * gz;

    const float accelRoll =
        atan2f(accelFilteredY, accelFilteredZ) * DEGREES_PER_RADIAN;
    const float accelPitch =
        atan2f(-accelFilteredX,
               sqrtf(accelFilteredY * accelFilteredY +
                     accelFilteredZ * accelFilteredZ)) *
        DEGREES_PER_RADIAN;
    rollEstimate =
        0.98f * (rollEstimate + gyroFilteredX * dt) + 0.02f * accelRoll;
    pitchEstimate =
        0.98f * (pitchEstimate + gyroFilteredY * dt) + 0.02f * accelPitch;
  }

  gyroX = gyroFilteredX;
  gyroY = gyroFilteredY;
  gyroZ = gyroFilteredZ;
  return true;
}

void runFlightLoop() {
  MessageRc rc;
  uint32_t packetMs;
  bool havePacket;
  portENTER_CRITICAL(&rcMux);
  rc = latestRc;
  packetMs = latestPacketMs;
  havePacket = receivedPacket;
  portEXIT_CRITICAL(&rcMux);

  bool isArmed = havePacket && rc.ch5 > 0;
  if (!havePacket || millis() - packetMs > FAILSAFE_MS) {
    isArmed = false;
    rc.ch3 = 1000;
  }

  float gyroX, gyroY, gyroZ;
  if (!updateImu(gyroX, gyroY, gyroZ, FIXED_DT)) {
    stopMotors();
    return;
  }

  if (!isArmed || rc.ch3 <= 1050) {
    rollIntegral = 0.0f;
    pitchIntegral = 0.0f;
    yawIntegral = 0.0f;
    stopMotors();
    return;
  }

  const float rollTarget = (static_cast<int32_t>(rc.ch1) - 1500) / 25.0f;
  const float pitchTarget = (static_cast<int32_t>(rc.ch2) - 1500) / 25.0f;
  const float yawRateTarget = (static_cast<int32_t>(rc.ch4) - 1500) / 10.0f;
  const float rollError = rollEstimate + rollTrim - rollTarget;
  const float pitchError = pitchEstimate + pitchTrim - pitchTarget;
  const float yawError = gyroZ - yawRateTarget;

  if (rc.ch3 > 1150) {
    rollIntegral = clampIntegral(rollIntegral + KI * rollError * FIXED_DT);
    pitchIntegral = clampIntegral(pitchIntegral + KI * pitchError * FIXED_DT);
    yawIntegral = clampIntegral(yawIntegral + KI_YAW * yawError * FIXED_DT);
  } else {
    rollIntegral = 0.0f;
    pitchIntegral = 0.0f;
    yawIntegral = 0.0f;
  }

  const float rollCorrection = calculateAxisPid(rollError, gyroX, KP, rollIntegral, true);
  const float pitchCorrection = calculateAxisPid(pitchError, gyroY, KP, pitchIntegral, true);
  const float yawCorrection = calculateAxisPid(yawError, gyroZ, KP_YAW, yawIntegral, false);
  const float boundedRoll = clampFloat(rollCorrection, -45.0f, 45.0f);
  const float boundedPitch = clampFloat(pitchCorrection, -45.0f, 45.0f);
  const float boundedYaw = clampFloat(yawCorrection, -25.0f, 25.0f);

  const float throttle = (static_cast<float>(rc.ch3 - 1000) * 255.0f) / 1000.0f;
  const float fl = throttle + boundedPitch + boundedRoll - boundedYaw;
  const float fr = throttle + boundedPitch - boundedRoll + boundedYaw;
  const float bl = throttle - boundedPitch + boundedRoll + boundedYaw;
  const float br = throttle - boundedPitch - boundedRoll - boundedYaw;

  setMotorOutputs(fl > MIN_IDLE ? fl : static_cast<float>(MIN_IDLE),
                  fr > MIN_IDLE ? fr : static_cast<float>(MIN_IDLE),
                  bl > MIN_IDLE ? bl : static_cast<float>(MIN_IDLE),
                  br > MIN_IDLE ? br : static_cast<float>(MIN_IDLE));
}

#ifdef BENCHMARK_MODE
constexpr uint32_t BENCH_ITERS = 1000;
uint16_t benchTotalUs[BENCH_ITERS];
uint16_t benchMathUs[BENCH_ITERS];
uint16_t benchI2cUs[BENCH_ITERS];
uint16_t sortBuf[BENCH_ITERS];
volatile float benchSink = 0.0f;
bool beaconEnabled = false;
uint32_t lastBeaconMs = 0;
uint32_t beaconTxCount = 0;

void sendDisarmedBeaconPacket() {
  MessageRc pkt = {};
  pkt.type = RC_DATA;
  pkt.ch1 = 1500;
  pkt.ch2 = 1500;
  pkt.ch3 = 1000;  // Zero throttle (safety)
  pkt.ch4 = 1500;
  pkt.ch5 = -100;  // DISARMED (safety)
  pkt.ch6 = -100;
  pkt.ch7 = -100;
  pkt.ch8 = -100;
  pkt.csum = calcChecksum(pkt);
  if (esp_now_send(BROADCAST_MAC, reinterpret_cast<uint8_t *>(&pkt),
                   sizeof(pkt)) == ESP_OK) {
    beaconTxCount++;
  }
}

void sortU16(uint16_t *arr, uint32_t n) {
  for (uint32_t i = 1; i < n; ++i) {
    const uint16_t key = arr[i];
    int32_t j = static_cast<int32_t>(i) - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      --j;
    }
    arr[j + 1] = key;
  }
}

struct Stats {
  uint32_t minV;
  uint32_t maxV;
  double mean;
  double stddev;
  uint32_t p50;
  uint32_t p95;
  uint32_t p99;
};

Stats computeStats(const uint16_t *arr, uint32_t n) {
  Stats s = {};
  s.minV = UINT32_MAX;
  uint64_t sum = 0;
  for (uint32_t i = 0; i < n; ++i) {
    const uint32_t v = arr[i];
    if (v < s.minV) s.minV = v;
    if (v > s.maxV) s.maxV = v;
    sum += v;
    sortBuf[i] = arr[i];
  }
  s.mean = static_cast<double>(sum) / static_cast<double>(n);
  double var = 0.0;
  for (uint32_t i = 0; i < n; ++i) {
    const double d = static_cast<double>(arr[i]) - s.mean;
    var += d * d;
  }
  s.stddev = sqrt(var / static_cast<double>(n));
  sortU16(sortBuf, n);
  s.p50 = sortBuf[n / 2];
  s.p95 = sortBuf[(n * 95) / 100];
  s.p99 = sortBuf[(n * 99) / 100];
  return s;
}

void printBoardInfo() {
  uint32_t raw, valid, invalid;
  int8_t rssi;
  portENTER_CRITICAL(&rcMux);
  raw = rxRawCount;
  valid = rxValidCount;
  invalid = rxInvalidCount;
  rssi = rxLastRssi;
  portEXIT_CRITICAL(&rcMux);

  Serial.println("=== BOARD_INFO ===");
  Serial.println("PLATFORM=ESP32-C3-SuperMini");
  Serial.printf("MODE=BENCHMARK_MODE (MOTORS=FORCED_OFF PWM=0)\n");
  Serial.printf("CPU_MHZ=%u\n", static_cast<unsigned>(getCpuFrequencyMhz()));
  Serial.printf("FPU=NO_HW_FPU_SOFTFLOAT (RV32IMC)\n");
  Serial.printf("MAC=%s\n", WiFi.macAddress().c_str());
  Serial.printf("RADIO=esp_now.h CH=%u OK=%d\n", static_cast<unsigned>(WIFI_CHANNEL), radioOk ? 1 : 0);
  Serial.printf("IMU=MPU6050 SDA=%u SCL=%u I2C_HZ=400000 DLPF=42Hz WHO_AM_I=0x%02X OK=%d\n",
                static_cast<unsigned>(MPU_SDA_PIN), static_cast<unsigned>(MPU_SCL_PIN),
                static_cast<unsigned>(mpuWhoAmI), mpuOk ? 1 : 0);
  Serial.printf("GYRO_BIAS=X:%.2f Y:%.2f Z:%.2f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
  Serial.printf("RX_TOTAL raw=%lu valid=%lu invalid=%lu last_rssi=%ddBm tx_beacon=%lu\n",
                static_cast<unsigned long>(raw), static_cast<unsigned long>(valid),
                static_cast<unsigned long>(invalid), static_cast<int>(rssi),
                static_cast<unsigned long>(beaconTxCount));
  Serial.println("==================");
}

void runBenchmark() {
  forceMotorsOffSafe();
  filtersInitialized = false;
  rollIntegral = 0.0f;
  pitchIntegral = 0.0f;
  yawIntegral = 0.0f;

  // Synthetic active RC setpoint for worst-case PID/integral/mixer execution (never sent to motors)
  MessageRc benchRc = {};
  benchRc.type = RC_DATA;
  benchRc.ch1 = 1540;
  benchRc.ch2 = 1460;
  benchRc.ch3 = 1450;
  benchRc.ch4 = 1525;
  benchRc.ch5 = -100;  // Safely disarmed
  benchRc.csum = calcChecksum(benchRc);

  uint32_t rxRawStart, rxValidStart, rxInvalidStart;
  portENTER_CRITICAL(&rcMux);
  rxRawStart = rxRawCount;
  rxValidStart = rxValidCount;
  rxInvalidStart = rxInvalidCount;
  portEXIT_CRITICAL(&rcMux);

  uint32_t i2cErrors = 0;
  MpuSample sample = {0, 0, 16384, 0, 0, 0};
  float motors[4] = {0, 0, 0, 0};

  // Warmup 10 reads
  for (uint32_t i = 0; i < 10; ++i) {
    if (mpuOk) readMpuSample(sample);
    computeImuAndMixer(sample, benchRc, FIXED_DT, motors);
  }

  Serial.println("=== BENCH_START ===");
  Serial.printf("TARGET=ESP32-C3_SuperMini ITERATIONS=%lu MOTORS=OFF_PWM_0\n",
                static_cast<unsigned long>(BENCH_ITERS));

  const uint32_t wallStartUs = micros();
  for (uint32_t i = 0; i < BENCH_ITERS; ++i) {
    const uint32_t t0 = micros();
    if (!mpuOk || !readMpuSample(sample)) {
      i2cErrors++;
    }
    const uint32_t t1 = micros();
    computeImuAndMixer(sample, benchRc, FIXED_DT, motors);
    const uint32_t t2 = micros();

    benchSink = motors[0] + motors[1] + motors[2] + motors[3];

    const uint32_t total = t2 - t0;
    const uint32_t math = t2 - t1;
    const uint32_t i2c = t1 - t0;
    benchTotalUs[i] = static_cast<uint16_t>(total > 65535 ? 65535 : total);
    benchMathUs[i] = static_cast<uint16_t>(math > 65535 ? 65535 : math);
    benchI2cUs[i] = static_cast<uint16_t>(i2c > 65535 ? 65535 : i2c);

    if ((i % 100) == 0) {
      Serial.printf("SAMPLE i=%lu total_us=%lu i2c_us=%lu math_us=%lu roll=%.2f pitch=%.2f m=%.1f,%.1f,%.1f,%.1f\n",
                    static_cast<unsigned long>(i), static_cast<unsigned long>(total),
                    static_cast<unsigned long>(i2c), static_cast<unsigned long>(math),
                    rollEstimate, pitchEstimate,
                    motors[0], motors[1], motors[2], motors[3]);
    }
  }
  const uint32_t wallEndUs = micros();

  uint32_t rxRawEnd, rxValidEnd, rxInvalidEnd;
  int8_t lastRssi;
  uint8_t srcMac[6];
  portENTER_CRITICAL(&rcMux);
  rxRawEnd = rxRawCount;
  rxValidEnd = rxValidCount;
  rxInvalidEnd = rxInvalidCount;
  lastRssi = rxLastRssi;
  memcpy(srcMac, rxLastSrcMac, 6);
  portEXIT_CRITICAL(&rcMux);

  const Stats stTotal = computeStats(benchTotalUs, BENCH_ITERS);
  const Stats stMath = computeStats(benchMathUs, BENCH_ITERS);
  const Stats stI2c = computeStats(benchI2cUs, BENCH_ITERS);

  const double wallMs = static_cast<double>(wallEndUs - wallStartUs) / 1000.0;
  const double maxHzTotal = stTotal.mean > 0.0 ? 1000000.0 / stTotal.mean : 0.0;
  const double maxHzMath = stMath.mean > 0.0 ? 1000000.0 / stMath.mean : 0.0;
  const double budgetPct250Hz = (stTotal.mean / 4000.0) * 100.0;

  Serial.printf("WALL_MS=%.3f I2C_ERRORS=%lu SINK=%.2f\n",
                wallMs, static_cast<unsigned long>(i2cErrors), benchSink);
  Serial.printf("TOTAL_US min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu max_hz=%.1f\n",
                static_cast<unsigned long>(stTotal.minV), stTotal.mean,
                static_cast<unsigned long>(stTotal.maxV),
                static_cast<unsigned long>(stTotal.maxV - stTotal.minV),
                stTotal.stddev, static_cast<unsigned long>(stTotal.p50),
                static_cast<unsigned long>(stTotal.p95),
                static_cast<unsigned long>(stTotal.p99), maxHzTotal);
  Serial.printf("I2C_US   min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu\n",
                static_cast<unsigned long>(stI2c.minV), stI2c.mean,
                static_cast<unsigned long>(stI2c.maxV),
                static_cast<unsigned long>(stI2c.maxV - stI2c.minV),
                stI2c.stddev, static_cast<unsigned long>(stI2c.p50),
                static_cast<unsigned long>(stI2c.p95),
                static_cast<unsigned long>(stI2c.p99));
  Serial.printf("MATH_US  min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu max_hz=%.1f\n",
                static_cast<unsigned long>(stMath.minV), stMath.mean,
                static_cast<unsigned long>(stMath.maxV),
                static_cast<unsigned long>(stMath.maxV - stMath.minV),
                stMath.stddev, static_cast<unsigned long>(stMath.p50),
                static_cast<unsigned long>(stMath.p95),
                static_cast<unsigned long>(stMath.p99), maxHzMath);
  Serial.printf("CPU_BUDGET_AT_250HZ=%.2f%%\n", budgetPct250Hz);
  Serial.printf("CH1_RX_DURING_BENCH raw=%lu valid=%lu invalid=%lu last_rssi=%ddBm last_src=%02X:%02X:%02X:%02X:%02X:%02X\n",
                static_cast<unsigned long>(rxRawEnd - rxRawStart),
                static_cast<unsigned long>(rxValidEnd - rxValidStart),
                static_cast<unsigned long>(rxInvalidEnd - rxInvalidStart),
                static_cast<int>(lastRssi),
                srcMac[0], srcMac[1], srcMac[2], srcMac[3], srcMac[4], srcMac[5]);
  Serial.println("=== BENCH_END ===");
}

void runListenWindow(uint32_t durationMs) {
  uint32_t raw0, val0, inv0;
  portENTER_CRITICAL(&rcMux);
  raw0 = rxRawCount;
  val0 = rxValidCount;
  inv0 = rxInvalidCount;
  portEXIT_CRITICAL(&rcMux);

  Serial.printf("=== RX_WINDOW_START ms=%lu CH=%u ===\n",
                static_cast<unsigned long>(durationMs), static_cast<unsigned>(WIFI_CHANNEL));
  const uint32_t startMs = millis();
  while (millis() - startMs < durationMs) {
    delay(10);
  }

  uint32_t raw1, val1, inv1;
  int8_t rssi;
  uint8_t srcMac[6];
  MessageRc rc;
  portENTER_CRITICAL(&rcMux);
  raw1 = rxRawCount;
  val1 = rxValidCount;
  inv1 = rxInvalidCount;
  rssi = rxLastRssi;
  memcpy(srcMac, rxLastSrcMac, 6);
  rc = latestRc;
  portEXIT_CRITICAL(&rcMux);

  const uint32_t dVal = val1 - val0;
  const double rateHz = (static_cast<double>(dVal) * 1000.0) / static_cast<double>(durationMs);
  Serial.printf("RX_WINDOW_RESULT raw=%lu valid=%lu invalid=%lu rate_hz=%.2f last_rssi=%ddBm src=%02X:%02X:%02X:%02X:%02X:%02X last_ch=%u,%u,%u,%u,%d\n",
                static_cast<unsigned long>(raw1 - raw0),
                static_cast<unsigned long>(dVal),
                static_cast<unsigned long>(inv1 - inv0),
                rateHz, static_cast<int>(rssi),
                srcMac[0], srcMac[1], srcMac[2], srcMac[3], srcMac[4], srcMac[5],
                static_cast<unsigned>(rc.ch1), static_cast<unsigned>(rc.ch2),
                static_cast<unsigned>(rc.ch3), static_cast<unsigned>(rc.ch4),
                static_cast<int>(rc.ch5));
  Serial.println("=== RX_WINDOW_END ===");
}
#endif

void printDiagnostics() {
  MessageRc rc;
  uint32_t packetMs;
  bool havePacket;
  portENTER_CRITICAL(&rcMux);
  rc = latestRc;
  packetMs = latestPacketMs;
  havePacket = receivedPacket;
  portEXIT_CRITICAL(&rcMux);

  const bool armed = !kBenchmarkMode && havePacket && rc.ch5 > 0 &&
                     millis() - packetMs <= FAILSAFE_MS;
  Serial.printf("[FC] %s | THR:%u R:%u P:%u Y:%u | Angle R:%.1f P:%.1f\n",
                armed ? "ARMED" : "DISARMED",
                static_cast<unsigned int>(rc.ch3),
                static_cast<unsigned int>(rc.ch1),
                static_cast<unsigned int>(rc.ch2),
                static_cast<unsigned int>(rc.ch4),
                rollEstimate, pitchEstimate);
}

void fatalError(const char *message) {
  Serial.println(message);
  stopMotors();
  while (true) delay(1000);
}

}  // namespace

void setup() {
  // HARD SAFETY: Force motor pins LOW immediately before any initialization
  forceMotorsOffSafe();
  Serial.begin(115200);
#ifdef BENCHMARK_MODE
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
#endif
  delay(1500);

#ifdef BENCHMARK_MODE
  Serial.println("\n[BOOT] YKM-FC v2.0 ESP32-C3 BENCHMARK_MODE (MOTORS FORCED OFF, PWM=0)");
  Serial.println("[STAGE] init_mpu");
  Serial.flush();
  Wire.setTimeOut(50);
  mpuOk = initializeMpu();
  Serial.printf("[MPU6050] OK=%d WHO_AM_I=0x%02X\n", mpuOk ? 1 : 0, static_cast<unsigned>(mpuWhoAmI));
  Serial.flush();
  if (mpuOk) {
    Serial.println("[STAGE] calibrate_gyro");
    Serial.flush();
    calibrateGyro();
  }
  Serial.println("[STAGE] init_radio");
  Serial.flush();
  radioOk = initializeRadio();
  Serial.printf("[RADIO] ESP-NOW OK=%d CH=%u\n", radioOk ? 1 : 0, static_cast<unsigned>(WIFI_CHANNEL));
  printBoardInfo();
  Serial.println("Commands: B=1000-iter bench, L=3s CH1 RX window, T=toggle 50Hz disarmed TX, S=stop TX, R=reset RX, I=info");
  Serial.flush();
  lastDiagMs = millis();
#else
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  for (uint8_t pin : MOTOR_PINS) {
    pinMode(pin, OUTPUT);
    if (!ledcAttach(pin, PWM_FREQUENCY, PWM_RESOLUTION)) {
      fatalError("LEDC motor PWM initialization failed.");
    }
  }
#else
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    if (ledcSetup(MOTOR_CHANNELS[i], PWM_FREQUENCY, PWM_RESOLUTION) == 0) {
      fatalError("LEDC motor PWM initialization failed.");
    }
    ledcAttachPin(MOTOR_PINS[i], MOTOR_CHANNELS[i]);
  }
#endif
  stopMotors();

  mpuOk = initializeMpu();
  if (!mpuOk) fatalError("MPU6050 initialization failed.");
  calibrateGyro();
  radioOk = initializeRadio();
  if (!radioOk) fatalError("ESP-NOW initialization failed.");
  nextLoopUs = micros();
  lastDiagMs = millis();
  Serial.println("Flight controller ready; motors remain disarmed until RC AUX1 is high.");
#endif
}

void loop() {
#ifdef BENCHMARK_MODE
  forceMotorsOffSafe();
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'B' || c == 'b') {
      runBenchmark();
    } else if (c == 'L' || c == 'l') {
      runListenWindow(3000);
    } else if (c == 'T' || c == 't') {
      beaconEnabled = !beaconEnabled;
      Serial.printf("[TX_BEACON] enabled=%d (50Hz disarmed 14-byte MessageRc CH1)\n", beaconEnabled ? 1 : 0);
    } else if (c == 'S' || c == 's') {
      beaconEnabled = false;
      Serial.println("[TX_BEACON] stopped");
    } else if (c == 'R' || c == 'r') {
      portENTER_CRITICAL(&rcMux);
      rxRawCount = 0;
      rxValidCount = 0;
      rxInvalidCount = 0;
      portEXIT_CRITICAL(&rcMux);
      beaconTxCount = 0;
      Serial.println("[STATS] reset");
    } else if (c == 'I' || c == 'i') {
      printBoardInfo();
    }
  }
  if (beaconEnabled && radioOk && (millis() - lastBeaconMs >= 20)) {
    lastBeaconMs = millis();
    sendDisarmedBeaconPacket();
  }
  if (millis() - lastDiagMs >= 2000) {
    lastDiagMs = millis();
    Serial.printf("[READY] uptime_ms=%lu rx_valid=%lu beacon=%d\n",
                  static_cast<unsigned long>(lastDiagMs),
                  static_cast<unsigned long>(rxValidCount),
                  beaconEnabled ? 1 : 0);
  }
  delay(1);
#else
  nextLoopUs += LOOP_PERIOD_US;
  runFlightLoop();

  const int32_t remainingUs = static_cast<int32_t>(nextLoopUs - micros());
  if (remainingUs > 0) {
    delayMicroseconds(static_cast<uint32_t>(remainingUs));
  } else {
    nextLoopUs = micros();
  }

  if (millis() - lastDiagMs >= 1000) {
    lastDiagMs = millis();
    printDiagnostics();
  }
#endif
}
