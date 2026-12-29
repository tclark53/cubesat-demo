// Shared by payload and ground. Radio settings MUST match on both boards.
#pragma once
#include <stdint.h>

// ---------------- LoRa settings ----------------
#define LORA_FREQ_MHZ   915.0f
#define LORA_BW_KHZ     125.0f
#define LORA_SF         9
#define LORA_CR         7        // coding rate 4/7
#define LORA_SYNC_WORD  0x12     // private network
#define LORA_PREAMBLE   8
#define LORA_TCXO_V     1.8f     // Heltec V3: SX1262 TCXO powered from DIO3 at 1.8 V
#ifndef LORA_TX_DBM
#define LORA_TX_DBM     10       // bench default; set in platformio.ini
#endif

// ---------------- Heltec V3 fixed pins ----------------
#define PIN_LORA_NSS    8
#define PIN_LORA_SCK    9
#define PIN_LORA_MOSI   10
#define PIN_LORA_MISO   11
#define PIN_LORA_RST    12
#define PIN_LORA_BUSY   13
#define PIN_LORA_DIO1   14

#define PIN_LED         35       // white LED, active HIGH
#define PIN_VEXT        36       // LOW = Vext rail + OLED on
#define PIN_OLED_SDA    17
#define PIN_OLED_SCL    18
#define PIN_OLED_RST    21

// ---------------- Packet ----------------
#define TELEM_MAGIC     0xC5
#define TELEM_VERSION   1

enum TelemFlags : uint8_t {
  F_INA_OK   = 1 << 0,  // INA226 answered
  F_IMU_OK   = 1 << 1,  // IMU answered
  F_CHARGING = 1 << 2,  // BQ24074 CHG low
  F_PGOOD    = 1 << 3,  // BQ24074 PGOOD low (USB power present)
  F_ALERT    = 1 << 4,  // INA226 ALERT low
};

struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;       // TELEM_MAGIC
  uint8_t  version;     // TELEM_VERSION
  uint16_t seq;         // packet counter
  uint32_t uptime_s;    // payload uptime
  uint16_t vcell_mV;    // battery cell voltage (INA226 bus + shunt)
  int16_t  ibat_dmA;    // battery current in 0.1 mA, + = discharging, - = charging
  uint8_t  flags;       // TelemFlags
  uint8_t  imu_type;    // ImuType, 0 = none
  int16_t  pitch_cdeg;  // tilt, 0.01 deg
  int16_t  roll_cdeg;   // tilt, 0.01 deg
  uint16_t turb_mg;     // turbulence: std dev of |accel| over the window, milli-g
  uint16_t peak_mg;     // max |accel| over the window, milli-g
  uint16_t rot_ddps;    // max rotation rate over the window, 0.1 deg/s
  uint16_t gusts;       // cumulative gust events
};
static_assert(sizeof(TelemetryPacket) == 26, "packet layout changed");

static const char *const IMU_NAMES[] = {
  "none", "MPU-6050", "MPU-6500", "MPU-9250", "ICM-206xx",
  "ICM-20948", "LSM6DS", "LSM9DS1", "BMI160", "BNO055", "BNO085"
};
#define IMU_NAME_COUNT (sizeof(IMU_NAMES) / sizeof(IMU_NAMES[0]))
