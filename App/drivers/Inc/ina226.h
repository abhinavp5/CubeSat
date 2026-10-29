#ifndef INA226_H
#define INA226_H

#include <cstdint>

struct Ina226Sample {
  float shunt_v;   // volts across the shunt (signed)
  float bus_v;     // volts at VBUS
  float current_a; // amps through the shunt (signed)
  float power_w;   // watts delivered to the load
};

// Datasheet Eq. 1-2. current_lsb matches the CAL value actually written, so
// truncation of CAL does not leave a gain error. Shunt drop at max_current_a
// must be within ±81.92 mV; a smaller drop clamps CAL at 65535 (coarser LSB).
inline bool ina226_calibrate(float shunt_ohms, float max_current_a,
                             uint16_t &cal, float &current_lsb) {
  if (!(shunt_ohms > 0.f) || !(max_current_a > 0.f)) {
    return false;
  }
  const double v_fs = double(max_current_a) * double(shunt_ohms);
  // One shunt LSB (2.5 µV) of slack so a full-scale 81.92 mV still passes.
  if (v_fs > 0.08192 + 2.5e-6) {
    return false;
  }
  double cal_f = 0.00512 * 32768.0 / v_fs; // Eq. 2, then Eq. 1
  if (cal_f > 65535.0) {
    cal_f = 65535.0; // ponytail: coarser than 1 count at Imax; raise R or lower Imax for full resolution
  }
  cal = static_cast<uint16_t>(cal_f + 0.5);
  if (cal == 0) {
    return false;
  }
  current_lsb =
      static_cast<float>(0.00512 / (double(cal) * double(shunt_ohms)));
  return true;
}

// Raw registers are big-endian counts. power LSB is 25 * current_lsb.
inline Ina226Sample ina226_convert(int16_t shunt_raw, uint16_t bus_raw,
                                   int16_t current_raw, uint16_t power_raw,
                                   float current_lsb) {
  Ina226Sample s;
  s.shunt_v = shunt_raw * 2.5e-6f;
  s.bus_v = bus_raw * 1.25e-3f;
  s.current_a = current_raw * current_lsb;
  s.power_w = power_raw * (25.f * current_lsb);
  return s;
}

#ifndef INA226_HOST_TEST
#include "I2cDriver.h"

// Owns the I2C peripheral, same as Encoder.
class Ina226 {
public:
  // addr is the 7-bit target. A1 and A0 both tied to GND → 0x40 (Table 6-2).
  Ina226(Pin sda, Pin scl, uint8_t addr = 0x40);

  // Programs continuous shunt+bus conversion (config 0x4127) and the
  // calibration register. The first conversion after this takes ~2.2 ms.
  bool init(float shunt_ohms, float max_current_a);
  bool read(Ina226Sample &sample);

private:
  I2C bus_;
  uint8_t addr_;
  float current_lsb_ = 0.f;
  bool ready_ = false;

  bool write_reg(uint8_t reg, uint16_t value);
  bool read_reg(uint8_t reg, uint16_t &value);
};
#endif

#endif /* INA226_H */
