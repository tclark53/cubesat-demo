// IMU auto-detect over I2C.
// BNO085/BNO080 (Tyler's part) goes through Adafruit's BNO08x library (SH-2 protocol, onboard fusion).
// Other common accel+gyro parts use tiny register drivers as a fallback.
// Output: acceleration in g, rotation rate in deg/s.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

enum ImuType : uint8_t {
  IMU_NONE = 0, IMU_MPU6050, IMU_MPU6500, IMU_MPU9250, IMU_ICM206XX,
  IMU_ICM20948, IMU_LSM6DS, IMU_LSM9DS1, IMU_BMI160, IMU_BNO055, IMU_BNO08X
};

// Lets us tell whether a failed begin_I2C() got as far as opening the SH-2 library, which has
// only one instance and must be closed before it can be opened again.
class Bno08x : public Adafruit_BNO08x {
 public:
  void clearOpened() { _HAL.open = nullptr; }
  bool opened() const { return _HAL.open != nullptr; }
};

class Imu {
 public:
  // Probes the known addresses; returns true if an IMU was found and set up.
  bool begin(TwoWire &w);
  // a[3] in g, g[3] in deg/s. Returns false if there is no new data.
  bool read(float a[3], float gyr[3]);
  // Fused orientation (BNO085 only): pitch/roll in degrees. False if not available.
  bool orientation(float &pitch, float &roll) const;
  ImuType type() const { return type_; }
  uint8_t address() const { return addr_; }

 private:
  TwoWire *w_ = nullptr;
  ImuType type_ = IMU_NONE;
  uint8_t addr_ = 0;

  // BNO08x state
  Bno08x bno_;
  bool bnoOpen_ = false;
  sh2_SensorValue_t bnoEv_ = {};  // member, because the library keeps a pointer to it
  float bnoAcc_[3] = {0, 0, 1}, bnoGyr_[3] = {0, 0, 0};
  float qw_ = 1, qx_ = 0, qy_ = 0, qz_ = 0;
  bool haveAcc_ = false, haveQuat_ = false;
  bool bnoBegin(uint8_t addr);
  void bnoClose();
  bool bnoEnableReports();
  bool bnoRead(float a[3], float gyr[3]);

  bool present(uint8_t addr);
  bool readReg(uint8_t addr, uint8_t reg, uint8_t &val);
  bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);
  bool writeReg(uint8_t addr, uint8_t reg, uint8_t val);
  bool setup();
};
