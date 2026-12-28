#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

extern "C" {
#include <FreeRTOS.h>
#include <task.h>
#include <bl602_i2c.h>
#include <bl602_glb.h>
#include <i2c_reg.h>
#include <bl_timer.h>
#include <wifi_mgmr_ext.h>
#include <hal_wifi.h>
#include <aos/yloop.h>
#include <event_device.h>
#include <lwip/tcpip.h>
#include "blnow.h"
}

#if __has_include("../shared/protocol.h")
#include "../shared/protocol.h"
#else
#include "protocol.h"
#endif

#ifdef BENCHMARK_MODE
static constexpr bool kBenchmarkMode = true;
#else
static constexpr bool kBenchmarkMode = false;
#endif

namespace {

// BL602 (Ai-WB2-M1-I) Bench Rig I2C mapping (DO NOT bind PWM_CH0/PWM_CH1!)
constexpr uint8_t MPU_SDA_PIN = 21;
constexpr uint8_t MPU_SCL_PIN = 0;
constexpr uint8_t MPU_ADDRESS = 0x68;
constexpr uint32_t DEFAULT_I2C_CLOCK_HZ = 400000;
constexpr uint32_t I2C_POLL_TIMEOUT_US = 1800;  // Tight microsecond timeout (never 20 ms!)
constexpr uint8_t WIFI_CHANNEL = 1;

constexpr uint8_t MIN_IDLE = 25;
constexpr uint32_t LOOP_PERIOD_US = 4000;
constexpr float I_TERM_MAX = 15.0f;
constexpr float KP = 0.40f;
constexpr float KI = 0.15f;
constexpr float KD = 0.08f;
constexpr float KP_YAW = 0.85f;
constexpr float KI_YAW = 0.10f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
constexpr float DEGREES_PER_RADIAN = 57.2957795f;
constexpr float FIXED_DT = 0.004f;

// I2C_INT_STS helper masks
constexpr uint32_t I2C_STS_ERR_MASK =
    I2C_NAK_INT_MSK | I2C_ARB_INT_MSK | I2C_FER_INT_MSK;
constexpr uint32_t I2C_STS_CLR_MASK =
    I2C_CR_I2C_END_CLR_MSK | I2C_CR_I2C_NAK_CLR_MSK | I2C_CR_I2C_ARB_CLR_MSK;
constexpr uint32_t I2C_STS_EN_AND_MASK_ALL =
    I2C_CR_I2C_END_EN_MSK | I2C_CR_I2C_TXF_EN_MSK | I2C_CR_I2C_RXF_EN_MSK |
    I2C_CR_I2C_NAK_EN_MSK | I2C_CR_I2C_ARB_EN_MSK | I2C_CR_I2C_FER_EN_MSK |
    I2C_CR_I2C_END_MASK_MSK | I2C_CR_I2C_TXF_MASK_MSK | I2C_CR_I2C_RXF_MASK_MSK |
    I2C_CR_I2C_NAK_MASK_MSK | I2C_CR_I2C_ARB_MASK_MSK | I2C_CR_I2C_FER_MASK_MSK;

uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

wifi_conf_t g_wifi_conf = {
    .country_code = "US",
};

volatile bool g_wifi_mgmr_ready = false;
volatile bool g_blnow_ready = false;
uint32_t g_i2c_clock_hz = DEFAULT_I2C_CLOCK_HZ;

// Diagnostic counters for polling I2C
uint32_t g_i2c_err_nak = 0;
uint32_t g_i2c_err_arb = 0;
uint32_t g_i2c_err_fer = 0;
uint32_t g_i2c_err_ovf = 0;
uint32_t g_i2c_err_timeout = 0;
uint32_t g_i2c_recover_cnt = 0;
uint32_t g_last_err_sts = 0;
uint32_t g_last_err_busy = 0;
uint32_t g_last_err_fc0 = 0;
uint32_t g_last_err_fc1 = 0;
int g_last_err_code = 0;

// Synthetic high-priority preemption stress task (explicitly labeled in logs)
volatile bool g_preempt_enabled = false;
volatile uint32_t g_preempt_freq_hz = 50;
volatile uint32_t g_preempt_hits = 0;
TaskHandle_t g_preempt_task_handle = NULL;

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

struct MpuSample {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

// -------------------- Direct Polling BL602 I2C Driver --------------------

void i2cMuxPins() {
  GLB_GPIO_Cfg_Type cfg;
  cfg.gpioFun = GPIO_FUN_I2C;
  cfg.gpioMode = GPIO_MODE_AF;
  cfg.pullType = GPIO_PULL_UP;
  cfg.drive = 1;
  cfg.smtCtrl = 1;

  cfg.gpioPin = static_cast<GLB_GPIO_Type>(MPU_SCL_PIN);
  GLB_GPIO_Init(&cfg);
  cfg.gpioPin = static_cast<GLB_GPIO_Type>(MPU_SDA_PIN);
  GLB_GPIO_Init(&cfg);
}

void i2cConfigurePeripheral(uint32_t clockHz) {
  g_i2c_clock_hz = clockHz;
  I2C_Disable(I2C0_ID);
  I2C_Reset(I2C0_ID);
  I2C_ClockSet(I2C0_ID, clockHz);
  I2C_SetSclSync(I2C0_ID, 1);
  // Enable status flags for polling while keeping NVIC/PLIC interrupts masked!
  BL_WR_REG(I2C_BASE, I2C_INT_STS, I2C_STS_EN_AND_MASK_ALL | I2C_STS_CLR_MASK);
  // Enable hardware deglitch filter (4 cycles) to reject transient RF coupling spikes
  uint32_t reg = BL_RD_REG(I2C_BASE, I2C_CONFIG);
  reg = BL_SET_REG_BIT(reg, I2C_CR_I2C_DEG_EN);
  reg = BL_SET_REG_BITS_VAL(reg, I2C_CR_I2C_DEG_CNT, 4);
  BL_WR_REG(I2C_BASE, I2C_CONFIG, reg);
  // Clear TX and RX FIFOs
  BL_WR_REG(I2C_BASE, I2C_FIFO_CONFIG_0,
            I2C_TX_FIFO_CLR_MSK | I2C_RX_FIFO_CLR_MSK);
}

void i2cBusRecover() {
  g_i2c_recover_cnt++;
  I2C_Disable(I2C0_ID);

  // Switch GPIO0 (SCL) and GPIO21 (SDA) to SWGPIO to inspect/release stuck SDA
  GLB_GPIO_Cfg_Type sdaIn;
  sdaIn.gpioPin = static_cast<GLB_GPIO_Type>(MPU_SDA_PIN);
  sdaIn.gpioFun = GPIO_FUN_SWGPIO;
  sdaIn.gpioMode = GPIO_MODE_INPUT;
  sdaIn.pullType = GPIO_PULL_UP;
  sdaIn.drive = 1;
  sdaIn.smtCtrl = 1;
  GLB_GPIO_Init(&sdaIn);

  GLB_GPIO_Cfg_Type sclOut;
  sclOut.gpioPin = static_cast<GLB_GPIO_Type>(MPU_SCL_PIN);
  sclOut.gpioFun = GPIO_FUN_SWGPIO;
  sclOut.gpioMode = GPIO_MODE_OUTPUT;
  sclOut.pullType = GPIO_PULL_UP;
  sclOut.drive = 1;
  sclOut.smtCtrl = 1;
  GLB_GPIO_Init(&sclOut);

  // Clock up to 9 SCL pulses while SDA is held low
  for (int p = 0; p < 9; ++p) {
    if (GLB_GPIO_Read(static_cast<GLB_GPIO_Type>(MPU_SDA_PIN)) == 1) {
      break;
    }
    GLB_GPIO_Write(static_cast<GLB_GPIO_Type>(MPU_SCL_PIN), 0);
    bl_timer_delay_us(5);
    GLB_GPIO_Write(static_cast<GLB_GPIO_Type>(MPU_SCL_PIN), 1);
    bl_timer_delay_us(5);
  }

  // Generate STOP condition (SDA low -> SCL high -> SDA high)
  GLB_GPIO_Cfg_Type sdaOut = sclOut;
  sdaOut.gpioPin = static_cast<GLB_GPIO_Type>(MPU_SDA_PIN);
  GLB_GPIO_Init(&sdaOut);
  GLB_GPIO_Write(static_cast<GLB_GPIO_Type>(MPU_SDA_PIN), 0);
  bl_timer_delay_us(5);
  GLB_GPIO_Write(static_cast<GLB_GPIO_Type>(MPU_SCL_PIN), 1);
  bl_timer_delay_us(5);
  GLB_GPIO_Write(static_cast<GLB_GPIO_Type>(MPU_SDA_PIN), 1);
  bl_timer_delay_us(5);

  i2cMuxPins();
  i2cConfigurePeripheral(g_i2c_clock_hz);
}

void i2cRecordError(int code, uint32_t sts, uint32_t busy, uint32_t fc0, uint32_t fc1) {
  g_last_err_code = code;
  g_last_err_sts = sts;
  g_last_err_busy = busy;
  g_last_err_fc0 = fc0;
  g_last_err_fc1 = fc1;
  if (sts & I2C_NAK_INT_MSK) g_i2c_err_nak++;
  if (sts & I2C_ARB_INT_MSK) g_i2c_err_arb++;
  if (sts & I2C_FER_INT_MSK) g_i2c_err_fer++;
  if (fc0 & I2C_RX_FIFO_OVERFLOW_MSK) g_i2c_err_ovf++;
  if (code == -2) g_i2c_err_timeout++;
}

/*
 * Direct polling register write (1 byte) using BL602 I2C_BASE registers.
 * Does NOT disable global interrupts and enforces a tight microsecond timeout.
 */
int i2cPollWriteReg(uint8_t devAddr, uint8_t reg, uint8_t val, uint32_t timeoutUs) {
  const uint32_t startUs = micros();

  // Wait if bus busy from previous transaction
  while (BL_RD_REG(I2C_BASE, I2C_BUS_BUSY) & I2C_STS_I2C_BUS_BUSY_MSK) {
    if (static_cast<uint32_t>(micros() - startUs) > timeoutUs) {
      i2cRecordError(-2, BL_RD_REG(I2C_BASE, I2C_INT_STS),
                     BL_RD_REG(I2C_BASE, I2C_BUS_BUSY),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      i2cBusRecover();
      return -2;
    }
  }

  BL_WR_REG(I2C_BASE, I2C_INT_STS, I2C_STS_EN_AND_MASK_ALL | I2C_STS_CLR_MASK);
  BL_WR_REG(I2C_BASE, I2C_FIFO_CONFIG_0, I2C_TX_FIFO_CLR_MSK | I2C_RX_FIFO_CLR_MSK);

  uint32_t cfg = BL_RD_REG(I2C_BASE, I2C_CONFIG);
  cfg = BL_CLR_REG_BIT(cfg, I2C_CR_I2C_M_EN);
  cfg = BL_CLR_REG_BIT(cfg, I2C_CR_I2C_PKT_DIR);        // WRITE
  cfg = BL_SET_REG_BIT(cfg, I2C_CR_I2C_SUB_ADDR_EN);
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_SUB_ADDR_BC, 0); // 1-byte subaddr
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_SLV_ADDR, devAddr);
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_PKT_LEN, 0);     // 1 byte
  BL_WR_REG(I2C_BASE, I2C_CONFIG, cfg);
  BL_WR_REG(I2C_BASE, I2C_SUB_ADDR, reg);

  // Load 1-byte payload before enabling master
  BL_WR_REG(I2C_BASE, I2C_FIFO_WDATA, val);
  cfg = BL_SET_REG_BIT(cfg, I2C_CR_I2C_M_EN);
  BL_WR_REG(I2C_BASE, I2C_CONFIG, cfg);

  while (true) {
    const uint32_t sts = BL_RD_REG(I2C_BASE, I2C_INT_STS);
    const uint32_t busy = BL_RD_REG(I2C_BASE, I2C_BUS_BUSY);
    if (sts & I2C_STS_ERR_MASK) {
      i2cRecordError(-1, sts, busy, BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -1;
    }
    if ((sts & I2C_END_INT_MSK) && !(busy & I2C_STS_I2C_BUS_BUSY_MSK)) {
      I2C_Disable(I2C0_ID);
      return 0;
    }
    if (static_cast<uint32_t>(micros() - startUs) > timeoutUs) {
      i2cRecordError(-2, sts, busy, BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -2;
    }
  }
}

/*
 * Direct polling register read (1..8 bytes fits inside BL602's 2-word / 8-byte RX FIFO,
 * making RX FIFO overflow physically impossible even under Wi-Fi/FreeRTOS preemption).
 * Global interrupts remain ENABLED so Wi-Fi/BL-NOW MAC stays responsive.
 */
int i2cPollReadChunk(uint8_t devAddr, uint8_t reg, uint8_t *out, uint8_t len, uint32_t timeoutUs) {
  if (!out || len == 0 || len > 8) return -3;
  const uint32_t startUs = micros();

  while (BL_RD_REG(I2C_BASE, I2C_BUS_BUSY) & I2C_STS_I2C_BUS_BUSY_MSK) {
    if (static_cast<uint32_t>(micros() - startUs) > timeoutUs) {
      i2cRecordError(-2, BL_RD_REG(I2C_BASE, I2C_INT_STS),
                     BL_RD_REG(I2C_BASE, I2C_BUS_BUSY),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      i2cBusRecover();
      return -2;
    }
  }

  BL_WR_REG(I2C_BASE, I2C_INT_STS, I2C_STS_EN_AND_MASK_ALL | I2C_STS_CLR_MASK);
  BL_WR_REG(I2C_BASE, I2C_FIFO_CONFIG_0, I2C_TX_FIFO_CLR_MSK | I2C_RX_FIFO_CLR_MSK);

  uint32_t cfg = BL_RD_REG(I2C_BASE, I2C_CONFIG);
  cfg = BL_CLR_REG_BIT(cfg, I2C_CR_I2C_M_EN);
  cfg = BL_SET_REG_BIT(cfg, I2C_CR_I2C_PKT_DIR);        // READ
  cfg = BL_SET_REG_BIT(cfg, I2C_CR_I2C_SUB_ADDR_EN);
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_SUB_ADDR_BC, 0); // 1-byte subaddr
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_SLV_ADDR, devAddr);
  cfg = BL_SET_REG_BITS_VAL(cfg, I2C_CR_I2C_PKT_LEN, static_cast<uint32_t>(len - 1));
  BL_WR_REG(I2C_BASE, I2C_CONFIG, cfg);
  BL_WR_REG(I2C_BASE, I2C_SUB_ADDR, reg);

  cfg = BL_SET_REG_BIT(cfg, I2C_CR_I2C_M_EN);
  BL_WR_REG(I2C_BASE, I2C_CONFIG, cfg);

  uint8_t idx = 0;
  while (idx < len) {
    const uint32_t fc1 = BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1);
    const uint32_t rxCnt = (fc1 & I2C_RX_FIFO_CNT_MSK) >> I2C_RX_FIFO_CNT_POS;
    if (rxCnt > 0) {
      uint32_t word = BL_RD_REG(I2C_BASE, I2C_FIFO_RDATA);
      for (uint8_t b = 0; b < 4 && idx < len; ++b) {
        out[idx++] = static_cast<uint8_t>(word & 0xFF);
        word >>= 8;
      }
      continue;
    }
    const uint32_t sts = BL_RD_REG(I2C_BASE, I2C_INT_STS);
    const uint32_t fc0 = BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0);
    if ((sts & I2C_STS_ERR_MASK) || (fc0 & I2C_RX_FIFO_OVERFLOW_MSK)) {
      i2cRecordError(-1, sts, BL_RD_REG(I2C_BASE, I2C_BUS_BUSY), fc0, fc1);
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -1;
    }
    if (static_cast<uint32_t>(micros() - startUs) > timeoutUs) {
      i2cRecordError(-2, sts, BL_RD_REG(I2C_BASE, I2C_BUS_BUSY), fc0, fc1);
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -2;
    }
  }

  // Wait for transfer end and bus idle
  while (true) {
    const uint32_t sts = BL_RD_REG(I2C_BASE, I2C_INT_STS);
    const uint32_t busy = BL_RD_REG(I2C_BASE, I2C_BUS_BUSY);
    if ((sts & I2C_END_INT_MSK) && !(busy & I2C_STS_I2C_BUS_BUSY_MSK)) {
      I2C_Disable(I2C0_ID);
      return 0;
    }
    if (sts & I2C_STS_ERR_MASK) {
      i2cRecordError(-1, sts, busy, BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -1;
    }
    if (static_cast<uint32_t>(micros() - startUs) > timeoutUs) {
      i2cRecordError(-2, sts, busy, BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_0),
                     BL_RD_REG(I2C_BASE, I2C_FIFO_CONFIG_1));
      I2C_Disable(I2C0_ID);
      i2cBusRecover();
      return -2;
    }
  }
}

bool readMpuSample(MpuSample &sample) {
  // Split 14-byte IMU burst into 8 bytes (0x3B..0x42) + 6 bytes (0x43..0x48)
  // so every transfer fits completely inside the BL602 2-word (8-byte) RX FIFO!
  uint8_t buf[14];
  if (i2cPollReadChunk(MPU_ADDRESS, 0x3B, buf, 8, I2C_POLL_TIMEOUT_US) != 0) {
    return false;
  }
  if (i2cPollReadChunk(MPU_ADDRESS, 0x43, buf + 8, 6, I2C_POLL_TIMEOUT_US) != 0) {
    return false;
  }
  sample.ax = static_cast<int16_t>((buf[0] << 8) | buf[1]);
  sample.ay = static_cast<int16_t>((buf[2] << 8) | buf[3]);
  sample.az = static_cast<int16_t>((buf[4] << 8) | buf[5]);
  // buf[6..7] = temperature (ignored)
  sample.gx = static_cast<int16_t>((buf[8] << 8) | buf[9]);
  sample.gy = static_cast<int16_t>((buf[10] << 8) | buf[11]);
  sample.gz = static_cast<int16_t>((buf[12] << 8) | buf[13]);
  return true;
}

bool initializeMpu(uint32_t clockHz) {
  i2cMuxPins();
  i2cConfigurePeripheral(clockHz);
  delay(20);
  // Pre-emptively release any stuck SDA before probing
  if (GLB_GPIO_Read(static_cast<GLB_GPIO_Type>(MPU_SDA_PIN)) == 0) {
    i2cBusRecover();
  }
  delay(80);

  if (i2cPollReadChunk(MPU_ADDRESS, 0x75, &mpuWhoAmI, 1, I2C_POLL_TIMEOUT_US) != 0) {
    return false;
  }
  if (mpuWhoAmI != 0x68 && mpuWhoAmI != 0x70 && mpuWhoAmI != 0x71) {
    return false;
  }

  return i2cPollWriteReg(MPU_ADDRESS, 0x6B, 0x00, I2C_POLL_TIMEOUT_US) == 0 &&  // Wake up
         i2cPollWriteReg(MPU_ADDRESS, 0x1A, 0x03, I2C_POLL_TIMEOUT_US) == 0 &&  // 42 Hz DLPF
         i2cPollWriteReg(MPU_ADDRESS, 0x1B, 0x00, I2C_POLL_TIMEOUT_US) == 0 &&  // +/- 250 deg/s
         i2cPollWriteReg(MPU_ADDRESS, 0x1C, 0x00, I2C_POLL_TIMEOUT_US) == 0;    // +/- 2 g
}

void resetI2cStats() {
  g_i2c_err_nak = 0;
  g_i2c_err_arb = 0;
  g_i2c_err_fer = 0;
  g_i2c_err_ovf = 0;
  g_i2c_err_timeout = 0;
  g_i2c_recover_cnt = 0;
  g_last_err_sts = 0;
  g_last_err_busy = 0;
  g_last_err_fc0 = 0;
  g_last_err_fc1 = 0;
  g_last_err_code = 0;
}

// -------------------- Wi-Fi / BL-NOW Init & Preemption Stress Task --------------------

extern "C" void bl602WifiEventHandler(input_event_t *event, void *private_data) {
  (void)private_data;
  if (!event) return;
  switch (event->code) {
    case CODE_WIFI_ON_INIT_DONE:
      wifi_mgmr_start_background(&g_wifi_conf);
      break;
    case CODE_WIFI_ON_MGMR_DONE:
      g_wifi_mgmr_ready = true;
      break;
    default:
      break;
  }
}

bool initializeBlNow() {
  tcpip_init(NULL, NULL);
  aos_register_event_filter(EV_WIFI, bl602WifiEventHandler, NULL);
  hal_wifi_start_firmware_task();
  aos_post_event(EV_WIFI, CODE_WIFI_ON_INIT_DONE, 0);

  const uint32_t startMs = millis();
  while (!g_wifi_mgmr_ready && (millis() - startMs < 5000)) {
    delay(20);
  }
  if (!g_wifi_mgmr_ready) {
    return false;
  }

  blnow_register_rc_filter();
  if (blnow_init(WIFI_CHANNEL, NULL) != 0) {
    return false;
  }
  g_blnow_ready = true;
  return true;
}

/*
 * High-priority (prio 15) task that fires a real crafted 53-byte 802.11 ESP-NOW
 * Action frame through blnow_inject_for_test() + ~250 us CPU burst at 50 Hz
 * (or configured rate) to simulate heavy Wi-Fi RX task preemption on arduino_task (prio 5).
 */
void preemptionStressTask(void *arg) {
  (void)arg;
  uint8_t frame[39 + 14];
  memset(frame, 0, sizeof(frame));
  frame[0] = 0xD0;  // Action frame
  memset(frame + 4, 0xFF, 6);
  // Synthetic sender MAC (different from self)
  frame[10] = 0x1C; frame[11] = 0xDB; frame[12] = 0xD4;
  frame[13] = 0x35; frame[14] = 0xF0; frame[15] = 0x6C;
  memset(frame + 16, 0xFF, 6);
  frame[24] = 0x7F; frame[25] = 0x18; frame[26] = 0xFE; frame[27] = 0x34;
  frame[32] = 0xDD; frame[33] = 5 + 14;
  frame[34] = 0x18; frame[35] = 0xFE; frame[36] = 0x34; frame[37] = 0x04; frame[38] = 0x01;

  MessageRc pkt = {};
  pkt.type = RC_DATA;
  pkt.ch1 = 1500;
  pkt.ch2 = 1500;
  pkt.ch3 = 1000;
  pkt.ch4 = 1500;
  pkt.ch5 = -100;
  pkt.ch6 = -100;
  pkt.ch7 = -100;
  pkt.ch8 = -100;
  pkt.csum = calcChecksum(pkt);
  memcpy(frame + 39, &pkt, 14);

  for (;;) {
    if (g_preempt_enabled) {
      blnow_inject_for_test(frame, sizeof(frame), -50);
      // Hold CPU for ~250 us to emulate Wi-Fi RX task frame handling preemption
      bl_timer_delay_us(250);
      g_preempt_hits++;
      const uint32_t periodMs = (g_preempt_freq_hz > 0) ? (1000 / g_preempt_freq_hz) : 20;
      vTaskDelay(pdMS_TO_TICKS(periodMs > 0 ? periodMs : 1));
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
}

// -------------------- Flight Control Math (Identical to ESP32-C3) --------------------

void calibrateGyro() {
  int32_t sumX = 0;
  int32_t sumY = 0;
  int32_t sumZ = 0;
  uint16_t samples = 0;
  uint16_t attempts = 0;
  MpuSample sample;

  Serial.println("Keep the bench rig stationary: calibrating gyro...");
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
  char line[96];
  snprintf(line, sizeof(line),
           "Gyro calibration complete (%u samples): bias=(%.2f, %.2f, %.2f)\n",
           static_cast<unsigned>(samples), gyroBiasX, gyroBiasY, gyroBiasZ);
  Serial.print(line);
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

// -------------------- Benchmark & Soak Harness --------------------

constexpr uint32_t MAX_BENCH_HIST = 1000;
uint16_t benchTotalUs[MAX_BENCH_HIST];
uint16_t benchMathUs[MAX_BENCH_HIST];
uint16_t benchI2cUs[MAX_BENCH_HIST];
uint16_t sortBuf[MAX_BENCH_HIST];
volatile float benchSink = 0.0f;
bool beaconEnabled = false;
uint32_t lastBeaconMs = 0;
uint32_t beaconTxCount = 0;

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
  uint8_t mac[6] = {0};
  uint32_t blTx = 0, blRx = 0;
  uint32_t snfCnt = 0, rawEsp = 0, valRc = 0, invRc = 0;
  if (g_blnow_ready) {
    blnow_get_mac(mac);
    blnow_get_stats(&blTx, &blRx);
    blnow_get_rx_stats(&snfCnt, &rawEsp, &valRc, &invRc);
  }
  char line[220];
  Serial.println("=== BOARD_INFO ===");
  Serial.println("PLATFORM=BL602_Ai-WB2-M1-I");
  snprintf(line, sizeof(line), "MODE=%s (PWM_CH0/PWM_CH1 UNBOUND, MOTORS=OFF_PWM_0)\n",
           kBenchmarkMode ? "BENCHMARK_MODE" : "BENCH_SAFE");
  Serial.print(line);
  Serial.println("CPU_MHZ=160 (RV32IMAFC + HW_SP_FPU ilp32f)");
  Serial.println("ANTENNA=External 2.4 GHz IPEX PCB");
  snprintf(line, sizeof(line), "MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.print(line);
  snprintf(line, sizeof(line), "RADIO=bl602_blnow CH=%u READY=%d PHY=802.11b_1Mbps_DSSS FAST_RC_DBLBUF=1\n",
           static_cast<unsigned>(WIFI_CHANNEL), g_blnow_ready ? 1 : 0);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "IMU=MPU6500_COMPAT(0x68) SDA=%u SCL=%u I2C_HZ=%lu DRIVER=DIRECT_POLLING_8PLUS6 TIMEOUT_US=%lu DEGLITCH=4 DLPF=42Hz WHO_AM_I=0x%02X OK=%d\n",
           static_cast<unsigned>(MPU_SDA_PIN), static_cast<unsigned>(MPU_SCL_PIN),
           static_cast<unsigned long>(g_i2c_clock_hz),
           static_cast<unsigned long>(I2C_POLL_TIMEOUT_US),
           static_cast<unsigned>(mpuWhoAmI), mpuOk ? 1 : 0);
  Serial.print(line);
  snprintf(line, sizeof(line), "GYRO_BIAS=X:%.2f Y:%.2f Z:%.2f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "I2C_STATS nak=%lu arb=%lu fer=%lu ovf=%lu timeout=%lu recover=%lu last_err=%d last_sts=0x%08lX\n",
           (unsigned long)g_i2c_err_nak, (unsigned long)g_i2c_err_arb,
           (unsigned long)g_i2c_err_fer, (unsigned long)g_i2c_err_ovf,
           (unsigned long)g_i2c_err_timeout, (unsigned long)g_i2c_recover_cnt,
           g_last_err_code, (unsigned long)g_last_err_sts);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "RX_TOTAL sniffer_all=%lu raw_espnow=%lu valid_rc=%lu invalid_rc=%lu blnow_tx=%lu beacon_tx=%lu\n",
           (unsigned long)snfCnt, (unsigned long)rawEsp, (unsigned long)valRc,
           (unsigned long)invRc, (unsigned long)blTx, (unsigned long)beaconTxCount);
  Serial.print(line);
  Serial.println("==================");
}

void runBenchmark(uint32_t iterations, const char *label, bool withPreempt) {
  filtersInitialized = false;
  rollIntegral = 0.0f;
  pitchIntegral = 0.0f;
  yawIntegral = 0.0f;
  resetI2cStats();

  MessageRc benchRc = {};
  benchRc.type = RC_DATA;
  benchRc.ch1 = 1540;
  benchRc.ch2 = 1460;
  benchRc.ch3 = 1450;
  benchRc.ch4 = 1525;
  benchRc.ch5 = -100;
  benchRc.csum = calcChecksum(benchRc);

  uint32_t snf0 = 0, raw0 = 0, val0 = 0, inv0 = 0;
  blnow_get_rx_stats(&snf0, &raw0, &val0, &inv0);
  const uint32_t preempt0 = g_preempt_hits;

  if (withPreempt) {
    g_preempt_enabled = true;
    delay(40);
  } else {
    g_preempt_enabled = false;
  }

  uint32_t i2cErrors = 0;
  MpuSample sample = {0, 0, 16384, 0, 0, 0};
  float motors[4] = {0, 0, 0, 0};

  // Warmup
  for (uint32_t i = 0; i < 10; ++i) {
    if (mpuOk) readMpuSample(sample);
    computeImuAndMixer(sample, benchRc, FIXED_DT, motors);
  }

  char line[220];
  snprintf(line, sizeof(line),
           "=== BENCH_START label=%s ITERATIONS=%lu I2C_HZ=%lu PREEMPT_STRESS=%d ===\n",
           label, (unsigned long)iterations, (unsigned long)g_i2c_clock_hz, withPreempt ? 1 : 0);
  Serial.print(line);

  uint32_t totMin = 0xFFFFFFFF, totMax = 0;
  uint32_t i2cMin = 0xFFFFFFFF, i2cMax = 0;
  uint32_t mthMin = 0xFFFFFFFF, mthMax = 0;
  uint64_t totSum = 0, i2cSum = 0, mthSum = 0;
  const uint32_t histN = (iterations <= MAX_BENCH_HIST) ? iterations : MAX_BENCH_HIST;
  const uint32_t stride = (iterations > MAX_BENCH_HIST) ? (iterations / MAX_BENCH_HIST) : 1;
  uint32_t histIdx = 0;
  const uint32_t sampleEvery = (iterations >= 1000) ? (iterations / 10) : 100;

  const uint32_t wallStartUs = micros();
  for (uint32_t i = 0; i < iterations; ++i) {
    const uint32_t t0 = micros();
    if (!mpuOk || !readMpuSample(sample)) {
      i2cErrors++;
    }
    const uint32_t t1 = micros();
    computeImuAndMixer(sample, benchRc, FIXED_DT, motors);
    const uint32_t t2 = micros();

    benchSink = motors[0] + motors[1] + motors[2] + motors[3];

    const uint32_t total = t2 - t0;
    const uint32_t i2c = t1 - t0;
    const uint32_t math = t2 - t1;

    if (total < totMin) totMin = total;
    if (total > totMax) totMax = total;
    if (i2c < i2cMin) i2cMin = i2c;
    if (i2c > i2cMax) i2cMax = i2c;
    if (math < mthMin) mthMin = math;
    if (math > mthMax) mthMax = math;
    totSum += total;
    i2cSum += i2c;
    mthSum += math;

    if ((i % stride) == 0 && histIdx < histN) {
      benchTotalUs[histIdx] = static_cast<uint16_t>(total > 65535 ? 65535 : total);
      benchI2cUs[histIdx] = static_cast<uint16_t>(i2c > 65535 ? 65535 : i2c);
      benchMathUs[histIdx] = static_cast<uint16_t>(math > 65535 ? 65535 : math);
      histIdx++;
    }

    if ((i % sampleEvery) == 0) {
      snprintf(line, sizeof(line),
               "SAMPLE i=%lu total_us=%lu i2c_us=%lu math_us=%lu roll=%.2f pitch=%.2f m=%.1f,%.1f,%.1f,%.1f\n",
               (unsigned long)i, (unsigned long)total, (unsigned long)i2c, (unsigned long)math,
               rollEstimate, pitchEstimate, motors[0], motors[1], motors[2], motors[3]);
      Serial.print(line);
    }
  }
  const uint32_t wallEndUs = micros();
  g_preempt_enabled = false;

  uint32_t snf1 = 0, raw1 = 0, val1 = 0, inv1 = 0;
  blnow_get_rx_stats(&snf1, &raw1, &val1, &inv1);
  const uint32_t preemptDelta = g_preempt_hits - preempt0;

  blnow_rc_snapshot_t snap;
  const bool haveRc = blnow_read_latest_rc(&snap);
  const uint8_t *src = haveRc ? snap.src_mac : BROADCAST_MAC;
  const int8_t rssi = haveRc ? snap.rssi : 0;

  const Stats stTotal = computeStats(benchTotalUs, histIdx);
  const Stats stI2c = computeStats(benchI2cUs, histIdx);
  const Stats stMath = computeStats(benchMathUs, histIdx);

  const double totAvg = (double)totSum / (double)iterations;
  const double i2cAvg = (double)i2cSum / (double)iterations;
  const double mthAvg = (double)mthSum / (double)iterations;
  const double wallMs = (double)(wallEndUs - wallStartUs) / 1000.0;
  const double maxHzTotal = totAvg > 0.0 ? 1000000.0 / totAvg : 0.0;
  const double maxHzMath = mthAvg > 0.0 ? 1000000.0 / mthAvg : 0.0;
  const double budgetPct250Hz = (totAvg / 4000.0) * 100.0;

  snprintf(line, sizeof(line),
           "WALL_MS=%.3f I2C_ERRORS=%lu SINK=%.2f PREEMPT_HITS=%lu\n",
           wallMs, (unsigned long)i2cErrors, benchSink, (unsigned long)preemptDelta);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "I2C_BREAKDOWN nak=%lu arb=%lu fer=%lu ovf=%lu timeout=%lu recover=%lu last_err=%d last_sts=0x%08lX\n",
           (unsigned long)g_i2c_err_nak, (unsigned long)g_i2c_err_arb,
           (unsigned long)g_i2c_err_fer, (unsigned long)g_i2c_err_ovf,
           (unsigned long)g_i2c_err_timeout, (unsigned long)g_i2c_recover_cnt,
           g_last_err_code, (unsigned long)g_last_err_sts);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "TOTAL_US min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu max_hz=%.1f\n",
           (unsigned long)totMin, totAvg, (unsigned long)totMax,
           (unsigned long)(totMax - totMin), stTotal.stddev,
           (unsigned long)stTotal.p50, (unsigned long)stTotal.p95,
           (unsigned long)stTotal.p99, maxHzTotal);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "I2C_US   min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu\n",
           (unsigned long)i2cMin, i2cAvg, (unsigned long)i2cMax,
           (unsigned long)(i2cMax - i2cMin), stI2c.stddev,
           (unsigned long)stI2c.p50, (unsigned long)stI2c.p95,
           (unsigned long)stI2c.p99);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "MATH_US  min=%lu avg=%.2f max=%lu jitter=%lu stddev=%.2f p50=%lu p95=%lu p99=%lu max_hz=%.1f\n",
           (unsigned long)mthMin, mthAvg, (unsigned long)mthMax,
           (unsigned long)(mthMax - mthMin), stMath.stddev,
           (unsigned long)stMath.p50, (unsigned long)stMath.p95,
           (unsigned long)stMath.p99, maxHzMath);
  Serial.print(line);
  snprintf(line, sizeof(line), "CPU_BUDGET_AT_250HZ=%.2f%%\n", budgetPct250Hz);
  Serial.print(line);
  snprintf(line, sizeof(line),
           "CH1_RX_DURING_BENCH sniffer_all=%lu raw=%lu valid=%lu invalid=%lu last_rssi=%ddBm last_src=%02X:%02X:%02X:%02X:%02X:%02X\n",
           (unsigned long)(snf1 - snf0), (unsigned long)(raw1 - raw0),
           (unsigned long)(val1 - val0), (unsigned long)(inv1 - inv0),
           (int)rssi, src[0], src[1], src[2], src[3], src[4], src[5]);
  Serial.print(line);
  Serial.println("=== BENCH_END ===");
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n[BOOT] YKM-FC v2.0 BL602 (Ai-WB2-M1-I) HARDENED POLLING I2C BENCHMARK_MODE");

  mpuOk = initializeMpu(DEFAULT_I2C_CLOCK_HZ);
  char line[128];
  snprintf(line, sizeof(line),
           "[MPU6500/6050] OK=%d WHO_AM_I=0x%02X (SDA=GPIO%u SCL=GPIO%u I2C=%luHz DIRECT_POLLING)\n",
           mpuOk ? 1 : 0, (unsigned)mpuWhoAmI,
           (unsigned)MPU_SDA_PIN, (unsigned)MPU_SCL_PIN,
           (unsigned long)g_i2c_clock_hz);
  Serial.print(line);
  if (mpuOk) calibrateGyro();

  const bool radioOk = initializeBlNow();
  snprintf(line, sizeof(line), "[RADIO] bl602_blnow OK=%d CH=%u FAST_RC_DBLBUF=1\n",
           radioOk ? 1 : 0, (unsigned)WIFI_CHANNEL);
  Serial.print(line);

  xTaskCreate(preemptionStressTask, (char *)"rx_preempt", 512, NULL, 15, &g_preempt_task_handle);
  printBoardInfo();
  Serial.println("Commands: B=1000-iter, K=5000-iter soak, P=1000+5000 with prio-15 50Hz stress, F=toggle 400k/200k, R=reset, I=info");
}

void loop() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'B' || c == 'b') {
      runBenchmark(1000, "LIVE_SNIFFER_1000", false);
    } else if (c == 'K' || c == 'k') {
      runBenchmark(5000, "LIVE_SNIFFER_SOAK_5000", false);
    } else if (c == 'P' || c == 'p') {
      runBenchmark(1000, "SYNTH_PREEMPT_50HZ_1000", true);
      runBenchmark(5000, "SYNTH_PREEMPT_50HZ_SOAK_5000", true);
    } else if (c == 'F' || c == 'f') {
      const uint32_t nextHz = (g_i2c_clock_hz == 400000) ? 200000 : 400000;
      mpuOk = initializeMpu(nextHz);
      char line[96];
      snprintf(line, sizeof(line), "[I2C] switched clock to %lu Hz (OK=%d WHO_AM_I=0x%02X)\n",
               (unsigned long)g_i2c_clock_hz, mpuOk ? 1 : 0, (unsigned)mpuWhoAmI);
      Serial.print(line);
    } else if (c == 'R' || c == 'r') {
      blnow_reset_stats();
      resetI2cStats();
      Serial.println("[STATS] reset");
    } else if (c == 'I' || c == 'i') {
      printBoardInfo();
    }
  }
}
