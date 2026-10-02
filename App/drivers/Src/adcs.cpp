#include "adcs.h"
#include "SpiDriver.h"

// TODO: check sum validatoin

Adcs::Adcs(Pin MISO, Pin MOSI, Pin SCLK)
    : spi_({MISO, MOSI, SCLK}), intialized_(false) {
  latestSample_ = xQueueCreate(1, sizeof(ADCSsample));
}

bool Adcs::init() {
  intialized_ = latestSample_ != nullptr && spi_.init();
  return intialized_;
}
uint16_t Adcs::calculate_crc16_ccitt(const uint8_t *data, size_t length) const {
  uint16_t calculated_crc = 0xFFFF;
  const uint16_t polynomial = 0x1021;
  for (int i = 0; i < length; ++i) {
    //  XOR the next dadat byte into upper 8 bits of the CRC
    calculated_crc ^= (static_cast<uint16_t>(data[i]) << 8);
    // Process each bit of the current byte
    for (int j = 0; j < 8; ++j) {
      if (calculated_crc & 0x8000) {

        calculated_crc = (calculated_crc << 1) ^ polynomial;
      } else {
        calculated_crc <<= 1;
      }
    }
  }
  return calculated_crc;
}

bool Adcs::_validate_adcs_frame(const ADCSsample &sample) {
  uint16_t calculated_crc = calculate_crc16_ccitt(
      reinterpret_cast<const uint8_t *>(&sample), sizeof(sample));
  return calculated_crc == sample.crc;
}

bool Adcs::poll() {
  if (!intialized_) {
    return false;
  }
  ADCSsample s{};
  uint8_t tx[sizeof(ADCSsample)]{};
  if (!spi_.read(tx, reinterpret_cast<uint8_t *>(&s), sizeof(s))) {
    return false;
  }
  if (!_validate_adcs_frame(s)) {
    return false; // TODO: add some more detailed error handling
  }
  xQueueOverwrite(latestSample_, &s);
  return true;
}
