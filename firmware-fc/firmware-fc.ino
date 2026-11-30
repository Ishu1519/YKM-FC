#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <string.h>

#include "../shared/protocol.h"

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

portMUX_TYPE rcMux = portMUX_INITIALIZER_UNLOCKED;
MessageRc latestRc = {};
uint32_t latestPacketMs = 0;
bool receivedPacket = false;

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

void stopMotors() {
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
  (void)info;
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int length) {
  (void)mac;
#endif
  if (length != static_cast<int>(sizeof(MessageRc))) return;

  MessageRc packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.type != RC_DATA || packet.csum != calcChecksum(packet) ||
      !channelIsValid(packet.ch1) || !channelIsValid(packet.ch2) ||
      !channelIsValid(packet.ch3) || !channelIsValid(packet.ch4) ||
      packet.ch5 < -100 || packet.ch5 > 100 || packet.ch6 < -100 ||
      packet.ch6 > 100 || packet.ch7 < -100 || packet.ch7 > 100 ||
      packet.ch8 < -100 || packet.ch8 > 100) {
    return;
  }

  portENTER_CRITICAL(&rcMux);
  latestRc = packet;
  latestPacketMs = millis();
  receivedPacket = true;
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
  if (Wire.read() != MPU_ADDRESS) return false;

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
  MpuSample sample;

  Serial.println("Keep the flight controller stationary: calibrating gyro...");
  while (samples < 400) {
    if (readMpuSample(sample)) {
      sumX += sample.gx;
      sumY += sample.gy;
      sumZ += sample.gz;
      ++samples;
    }
    delay(3);
  }

  gyroBiasX = static_cast<float>(sumX) / 400.0f;
  gyroBiasY = static_cast<float>(sumY) / 400.0f;
  gyroBiasZ = static_cast<float>(sumZ) / 400.0f;
  Serial.println("Gyro calibration complete.");
}

bool initializeRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (esp_wifi_set_promiscuous(true) != ESP_OK) return false;
  const esp_err_t channelResult =
      esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  const esp_err_t promiscuousResult = esp_wifi_set_promiscuous(false);
  if (channelResult != ESP_OK || promiscuousResult != ESP_OK) return false;
  Serial.print("ESP32-C3 STA MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("ESP-NOW channel: 1");

  if (esp_now_init() != ESP_OK) return false;
  return esp_now_register_recv_cb(onDataRecv) == ESP_OK;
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

float clampIntegral(float value) {
  return constrain(value, -I_TERM_MAX, I_TERM_MAX);
}

float calculateAxisPid(float error, float measuredRate, float kp,
                       float integral, bool useDerivative) {
  return kp * error + integral + (useDerivative ? KD * measuredRate : 0.0f);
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

  float gyroX;
  float gyroY;
  float gyroZ;
  if (!updateImu(gyroX, gyroY, gyroZ, 0.004f)) {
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
    rollIntegral = clampIntegral(rollIntegral + KI * rollError * 0.004f);
    pitchIntegral = clampIntegral(pitchIntegral + KI * pitchError * 0.004f);
    yawIntegral = clampIntegral(yawIntegral + KI_YAW * yawError * 0.004f);
  } else {
    rollIntegral = 0.0f;
    pitchIntegral = 0.0f;
    yawIntegral = 0.0f;
  }

  const float rollCorrection = calculateAxisPid(
      rollError, gyroX, KP, rollIntegral, true);
  const float pitchCorrection = calculateAxisPid(
      pitchError, gyroY, KP, pitchIntegral, true);
  const float yawCorrection = calculateAxisPid(
      yawError, gyroZ, KP_YAW, yawIntegral, false);
  const float boundedRoll = constrain(rollCorrection, -45.0f, 45.0f);
  const float boundedPitch = constrain(pitchCorrection, -45.0f, 45.0f);
  const float boundedYaw = constrain(yawCorrection, -25.0f, 25.0f);

  const float throttle = static_cast<float>(map(rc.ch3, 1000, 2000, 0, 255));
  const float fl = throttle + boundedPitch + boundedRoll - boundedYaw;
  const float fr = throttle + boundedPitch - boundedRoll + boundedYaw;
  const float bl = throttle - boundedPitch + boundedRoll + boundedYaw;
  const float br = throttle - boundedPitch - boundedRoll - boundedYaw;

  setMotorOutputs(max(static_cast<float>(MIN_IDLE), fl),
                  max(static_cast<float>(MIN_IDLE), fr),
                  max(static_cast<float>(MIN_IDLE), bl),
                  max(static_cast<float>(MIN_IDLE), br));
}

void printDiagnostics() {
  MessageRc rc;
  uint32_t packetMs;
  bool havePacket;
  portENTER_CRITICAL(&rcMux);
  rc = latestRc;
  packetMs = latestPacketMs;
  havePacket = receivedPacket;
  portEXIT_CRITICAL(&rcMux);

  const bool armed = havePacket && rc.ch5 > 0 &&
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
  Serial.begin(115200);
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

  if (!initializeMpu()) fatalError("MPU6050 initialization failed.");
  calibrateGyro();
  if (!initializeRadio()) fatalError("ESP-NOW initialization failed.");
  nextLoopUs = micros();
  lastDiagMs = millis();
  Serial.println("Flight controller ready; motors remain disarmed until RC AUX1 is high.");
}

void loop() {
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
}
