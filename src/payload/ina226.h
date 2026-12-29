// Minimal INA226 driver for Board 1: 100 mOhm shunt, Current_LSB 25 uA, CAL 2048.
// VIN+ = VBAT_CELL, VIN- = VBAT, VBUS = VBAT  ->  + current = discharging.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class INA226 {
 public:
  bool begin(TwoWire &w, uint8_t addr = 0x40) {
    wire_ = &w;
    addr_ = addr;
    uint16_t mfg = 0;
    if (!read16(0xFE, mfg) || mfg != 0x5449) return false;  // "TI"
    write16(0x00, 0x8000);  // reset
    delay(2);
    write16(0x00, 0x4527);  // avg 16, VBUS 1.1 ms, VSHUNT 1.1 ms, continuous
    write16(0x05, 2048);    // CAL = 0.00512 / (25e-6 A * 0.1 ohm)
    delay(50);              // let the first averaged conversion finish
    ok_ = true;
    return true;
  }

  bool ok() const { return ok_; }

  // bus_mV = VBAT (charger side), shunt_uV, current_mA (+ = discharging)
  bool read(float &bus_mV, float &shunt_uV, float &current_mA) {
    uint16_t rb, rs, rc;
    if (!read16(0x02, rb) || !read16(0x01, rs) || !read16(0x04, rc)) {
      ok_ = false;
      return false;
    }
    ok_ = true;
    bus_mV = rb * 1.25f;
    shunt_uV = (int16_t)rs * 2.5f;
    current_mA = (int16_t)rc * 0.025f;
    return true;
  }

 private:
  TwoWire *wire_ = nullptr;
  uint8_t addr_ = 0x40;
  bool ok_ = false;

  bool read16(uint8_t reg, uint16_t &val) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return false;
    if (wire_->requestFrom((int)addr_, 2) != 2) return false;
    val = ((uint16_t)wire_->read() << 8) | wire_->read();
    return true;
  }
  bool write16(uint8_t reg, uint16_t val) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    wire_->write(val >> 8);
    wire_->write(val & 0xFF);
    return wire_->endTransmission() == 0;
  }
};
