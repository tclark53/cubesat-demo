#include "imu.h"

static inline int16_t be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static inline int16_t le16(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }

bool Imu::present(uint8_t addr) {
  w_->beginTransmission(addr);
  return w_->endTransmission() == 0;
}

bool Imu::readReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  return readRegs(addr, reg, &val, 1);
}

bool Imu::readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  w_->beginTransmission(addr);
  w_->write(reg);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = w_->read();
  return true;
}

bool Imu::writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  w_->beginTransmission(addr);
  w_->write(reg);
  w_->write(val);
  return w_->endTransmission() == 0;
}

// ---------------- BNO085 / BNO080 (SH-2 over I2C, 0x4A or 0x4B) ----------------
#define BNO_REPORT_US 20000  // 50 Hz

bool Imu::bnoEnableReports() {
  bool ok = bno_.enableReport(SH2_ACCELEROMETER, BNO_REPORT_US);
  ok &= bno_.enableReport(SH2_GYROSCOPE_CALIBRATED, BNO_REPORT_US);
  ok &= bno_.enableReport(SH2_GAME_ROTATION_VECTOR, BNO_REPORT_US);  // gyro+accel fusion, no magnetometer drift
  return ok;
}

void Imu::bnoClose() {
  if (bnoOpen_) sh2_close();
  bnoOpen_ = false;
}

bool Imu::bnoBegin(uint8_t addr) {
  bnoClose();
  haveAcc_ = haveQuat_ = false;
  bno_.clearOpened();
  bool ok = bno_.begin_I2C(addr, w_);
  bnoOpen_ = bno_.opened();
  if (ok && bnoEnableReports()) return true;
  bnoClose();
  return false;
}

bool Imu::bnoRead(float a[3], float gyr[3]) {
  if (bno_.wasReset()) bnoEnableReports();
  sh2_SensorValue_t &ev = bnoEv_;
  bool fresh = false;
  // Drain everything queued since the last call; keep the newest of each kind.
  for (int i = 0; i < 16 && bno_.getSensorEvent(&ev); i++) {
    switch (ev.sensorId) {
      case SH2_ACCELEROMETER:  // m/s^2
        bnoAcc_[0] = ev.un.accelerometer.x / 9.80665f;
        bnoAcc_[1] = ev.un.accelerometer.y / 9.80665f;
        bnoAcc_[2] = ev.un.accelerometer.z / 9.80665f;
        haveAcc_ = fresh = true;
        break;
      case SH2_GYROSCOPE_CALIBRATED:  // rad/s
        bnoGyr_[0] = ev.un.gyroscope.x * 57.29578f;
        bnoGyr_[1] = ev.un.gyroscope.y * 57.29578f;
        bnoGyr_[2] = ev.un.gyroscope.z * 57.29578f;
        break;
      case SH2_GAME_ROTATION_VECTOR:
        qw_ = ev.un.gameRotationVector.real;
        qx_ = ev.un.gameRotationVector.i;
        qy_ = ev.un.gameRotationVector.j;
        qz_ = ev.un.gameRotationVector.k;
        haveQuat_ = true;
        break;
    }
  }
  if (!fresh) return false;  // never pass off an old reading as live
  for (int i = 0; i < 3; i++) { a[i] = bnoAcc_[i]; gyr[i] = bnoGyr_[i]; }
  return true;
}

bool Imu::orientation(float &pitch, float &roll) const {
  if (type_ != IMU_BNO08X || !haveQuat_) return false;
  float sinp = 2.0f * (qw_ * qy_ - qz_ * qx_);
  sinp = sinp > 1 ? 1 : (sinp < -1 ? -1 : sinp);
  pitch = asinf(sinp) * 57.29578f;
  roll = atan2f(2.0f * (qw_ * qx_ + qy_ * qz_), 1.0f - 2.0f * (qx_ * qx_ + qy_ * qy_)) * 57.29578f;
  return true;
}

bool Imu::begin(TwoWire &w) {
  w_ = &w;
  type_ = IMU_NONE;
  uint8_t v;

  // BNO085 / BNO080 first (Tyler's IMU). Address 0x4A (default) or 0x4B.
  for (uint8_t a : {0x4A, 0x4B}) {
    if (!present(a)) continue;
    if (bnoBegin(a)) {
      type_ = IMU_BNO08X;
      addr_ = a;
      return true;
    }
  }

  // MPU / ICM family and BMI160 at 0x68 / 0x69
  for (uint8_t a : {0x68, 0x69}) {
    if (!present(a)) continue;
    if (readReg(a, 0x75, v)) {
      if (v == 0x68) { type_ = IMU_MPU6050; addr_ = a; break; }
      if (v == 0x70) { type_ = IMU_MPU6500; addr_ = a; break; }
      if (v == 0x71 || v == 0x73) { type_ = IMU_MPU9250; addr_ = a; break; }
      if (v == 0x11 || v == 0x12 || v == 0x98) { type_ = IMU_ICM206XX; addr_ = a; break; }
    }
    if (readReg(a, 0x00, v)) {
      if (v == 0xEA) { type_ = IMU_ICM20948; addr_ = a; break; }
      if (v == 0xD1) { type_ = IMU_BMI160; addr_ = a; break; }
    }
  }

  // ST LSM6DS family and LSM9DS1 (accel/gyro part) at 0x6A / 0x6B
  if (type_ == IMU_NONE) {
    for (uint8_t a : {0x6A, 0x6B}) {
      if (!present(a) || !readReg(a, 0x0F, v)) continue;
      if (v == 0x68) { type_ = IMU_LSM9DS1; addr_ = a; break; }
      if (v == 0x69 || v == 0x6A || v == 0x6B || v == 0x6C) { type_ = IMU_LSM6DS; addr_ = a; break; }
    }
  }

  // Bosch BNO055 at 0x28 / 0x29 (needs up to ~850 ms after power-up)
  if (type_ == IMU_NONE) {
    for (int tries = 0; tries < 10 && type_ == IMU_NONE; tries++) {
      for (uint8_t a : {0x28, 0x29}) {
        if (present(a) && readReg(a, 0x00, v) && v == 0xA0) { type_ = IMU_BNO055; addr_ = a; break; }
      }
      if (type_ == IMU_NONE) delay(100);
    }
  }

  if (type_ == IMU_NONE) return false;
  if (!setup()) { type_ = IMU_NONE; return false; }
  return true;
}

bool Imu::setup() {
  const uint8_t a = addr_;
  switch (type_) {
    case IMU_MPU6050: case IMU_MPU6500: case IMU_MPU9250: case IMU_ICM206XX:
      writeReg(a, 0x6B, 0x80); delay(100);   // reset
      writeReg(a, 0x6B, 0x01); delay(10);    // wake, PLL clock
      writeReg(a, 0x1A, 0x03);               // DLPF ~44 Hz
      writeReg(a, 0x1B, 0x08);               // gyro +-500 dps
      return writeReg(a, 0x1C, 0x10);        // accel +-8 g

    case IMU_ICM20948:
      writeReg(a, 0x7F, 0x00);               // bank 0
      writeReg(a, 0x06, 0x80); delay(100);   // reset
      writeReg(a, 0x06, 0x01); delay(10);    // wake, auto clock
      writeReg(a, 0x07, 0x00);               // accel + gyro on
      writeReg(a, 0x7F, 0x20);               // bank 2
      writeReg(a, 0x01, 0x1B);               // gyro +-500 dps, DLPF on
      writeReg(a, 0x14, 0x1D);               // accel +-8 g, DLPF on
      return writeReg(a, 0x7F, 0x00);        // back to bank 0

    case IMU_LSM6DS:
      writeReg(a, 0x12, 0x01); delay(50);    // software reset
      writeReg(a, 0x12, 0x44);               // BDU + auto-increment
      writeReg(a, 0x10, 0x4C);               // accel 104 Hz, +-8 g
      return writeReg(a, 0x11, 0x44);        // gyro 104 Hz, 500 dps

    case IMU_LSM9DS1:
      writeReg(a, 0x22, 0x05); delay(50);    // software reset + auto-increment
      writeReg(a, 0x22, 0x44);               // BDU + auto-increment
      writeReg(a, 0x10, 0x68);               // gyro 119 Hz, 500 dps
      return writeReg(a, 0x20, 0x78);        // accel 119 Hz, +-8 g

    case IMU_BMI160:
      writeReg(a, 0x7E, 0xB6); delay(100);   // soft reset
      writeReg(a, 0x7E, 0x11); delay(10);    // accel normal mode
      writeReg(a, 0x7E, 0x15); delay(100);   // gyro normal mode
      writeReg(a, 0x40, 0x28);               // accel 100 Hz
      writeReg(a, 0x41, 0x08);               // accel +-8 g
      writeReg(a, 0x42, 0x28);               // gyro 100 Hz
      return writeReg(a, 0x43, 0x02);        // gyro +-500 dps

    case IMU_BNO055:
      writeReg(a, 0x3D, 0x00); delay(25);    // CONFIG mode
      writeReg(a, 0x3E, 0x00);               // normal power
      writeReg(a, 0x07, 0x00);               // page 0
      writeReg(a, 0x3B, 0x00);               // units: m/s^2, deg/s
      writeReg(a, 0x3D, 0x07); delay(25);    // AMG mode (raw accel/mag/gyro)
      return true;

    default:
      return false;
  }
}

bool Imu::read(float acc[3], float gyr[3]) {
  uint8_t b[14];
  const uint8_t a = addr_;
  switch (type_) {
    case IMU_BNO08X:
      return bnoRead(acc, gyr);

    case IMU_MPU6050: case IMU_MPU6500: case IMU_MPU9250: case IMU_ICM206XX:
      if (!readRegs(a, 0x3B, b, 14)) return false;  // accel, temp, gyro (big-endian)
      for (int i = 0; i < 3; i++) {
        acc[i] = be16(b + 2 * i) / 4096.0f;
        gyr[i] = be16(b + 8 + 2 * i) / 65.5f;
      }
      return true;

    case IMU_ICM20948:
      if (!readRegs(a, 0x2D, b, 12)) return false;  // accel, gyro (big-endian)
      for (int i = 0; i < 3; i++) {
        acc[i] = be16(b + 2 * i) / 4096.0f;
        gyr[i] = be16(b + 6 + 2 * i) / 65.5f;
      }
      return true;

    case IMU_LSM6DS:
      if (!readRegs(a, 0x22, b, 12)) return false;  // gyro, accel (little-endian)
      for (int i = 0; i < 3; i++) {
        gyr[i] = le16(b + 2 * i) * 0.0175f;
        acc[i] = le16(b + 6 + 2 * i) * 0.000244f;
      }
      return true;

    case IMU_LSM9DS1:
      if (!readRegs(a, 0x18, b, 6)) return false;   // gyro (little-endian)
      if (!readRegs(a, 0x28, b + 6, 6)) return false;  // accel
      for (int i = 0; i < 3; i++) {
        gyr[i] = le16(b + 2 * i) * 0.0175f;
        acc[i] = le16(b + 6 + 2 * i) * 0.000244f;
      }
      return true;

    case IMU_BMI160:
      if (!readRegs(a, 0x0C, b, 12)) return false;  // gyro, accel (little-endian)
      for (int i = 0; i < 3; i++) {
        gyr[i] = le16(b + 2 * i) / 65.6f;
        acc[i] = le16(b + 6 + 2 * i) / 4096.0f;
      }
      return true;

    case IMU_BNO055:
      if (!readRegs(a, 0x08, b, 6)) return false;   // accel, 100 LSB per m/s^2
      if (!readRegs(a, 0x14, b + 6, 6)) return false;  // gyro, 16 LSB per deg/s
      for (int i = 0; i < 3; i++) {
        acc[i] = le16(b + 2 * i) / 100.0f / 9.80665f;
        gyr[i] = le16(b + 6 + 2 * i) / 16.0f;
      }
      return true;

    default:
      return false;
  }
}
