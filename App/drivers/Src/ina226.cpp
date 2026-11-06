#include "ina226.h"

#include <cstdio>

namespace {
constexpr uint8_t kConfig = 0x00;
constexpr uint8_t kShunt = 0x01;
constexpr uint8_t kBus = 0x02;
constexpr uint8_t kPower = 0x03;
constexpr uint8_t kCurrent = 0x04;
constexpr uint8_t kCal = 0x05;
constexpr uint8_t kMfg = 0xFE;
constexpr uint8_t kDie = 0xFF;
constexpr uint16_t kConfigRun =
    0x4127; // 1 average, 1.1 ms, shunt and bus continuous
constexpr uint16_t kMfgTi = 0x5449;
constexpr uint32_t kI2cBaud = 100000;
} // namespace

Ina226::Ina226(Pin sda, Pin scl, uint8_t addr) : bus_{sda, scl}, addr_{addr} {}

bool Ina226::write_reg(uint8_t reg, uint16_t value) {
  uint8_t buf[3] = {reg, static_cast<uint8_t>(value >> 8),
                    static_cast<uint8_t>(value)};
  return bus_.write(addr_, buf, 3);
}

bool Ina226::read_reg(uint8_t reg, uint16_t &value) {
  uint8_t buf[2];
  // Pointer sticks across a STOP, so a separate write then read is a valid
  // read.
  if (!bus_.write(addr_, &reg, 1) || !bus_.read(addr_, buf, 2)) {
    return false;
  }
  value = static_cast<uint16_t>((buf[0] << 8) | buf[1]);
  return true;
}

bool Ina226::init(float shunt_ohms, float max_current_a) {
  if (!bus_.get_initialized()) {
    printf("INA226: I2C pins invalid or already taken\n");
    return false;
  }
  if (addr_ < 0x40 || addr_ > 0x4F) {
    printf("INA226: address must be 0x40-0x4F\n");
    return false;
  }
  uint16_t cal = 0;
  float lsb = 0.f;
  if (!ina226_calibrate(shunt_ohms, max_current_a, cal, lsb)) {
    printf("INA226: bad shunt or max current (drop at Imax must be within "
           "81.92 mV)\n");
    return false;
  }
  if (!bus_.init(kI2cBaud)) {
    printf("INA226: I2C init failed\n");
    return false;
  }

  uint16_t mfg = 0;
  uint16_t die = 0;
  if (!read_reg(kMfg, mfg) || !read_reg(kDie, die)) {
    printf("INA226: no response (check wiring and address)\n");
    return false;
  }
  if (mfg != kMfgTi || (die != 0x2260 && die != 0x2261)) {
    printf("INA226: unexpected id mfg=0x%04x die=0x%04x\n",
           static_cast<unsigned>(mfg), static_cast<unsigned>(die));
    return false;
  }
  if (!write_reg(kConfig, kConfigRun) || !write_reg(kCal, cal)) {
    printf("INA226: config write failed\n");
    return false;
  }
  current_lsb_ = lsb;
  ready_ = true;
  return true;
}

bool Ina226::read(Ina226Sample &sample) {
  if (!ready_) {
    return false;
  }
  // Pointer does not auto-increment.
  const uint8_t regs[4] = {kShunt, kBus, kPower, kCurrent};
  uint16_t raw[4];
  for (int i = 0; i < 4; ++i) {
    if (!read_reg(regs[i], raw[i])) {
      return false;
    }
  }
  sample = ina226_convert(static_cast<int16_t>(raw[0]), raw[1],
                          static_cast<int16_t>(raw[3]), raw[2], current_lsb_);
  return true;
}
