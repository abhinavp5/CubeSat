#include "SpiDriver.h"
#include "peripheral_map.h"
#include "pindef.h"

SPI::SPI(Pin MISO, Pin MOSI, Pin SCLK) : miso{MISO}, mosi{MOSI}, sclk{SCLK} {
  if (_validate_spi_pin()) {
    intialized = true;
  }
}

bool SPI::_validate_spi_pin() {
  // All three pins must be distinct and free
  if (miso.id == mosi.id || miso.id == sclk.id || mosi.id == sclk.id ||
      !pin_is_available(miso) || !pin_is_available(mosi) ||
      !pin_is_available(sclk)) {
    return false;
  }
  uint8_t idx = 0;
  for (const auto &p : spi_peripheral_list) {
    if (find_af(p.MISO, miso) >= 0 && find_af(p.MOSI, mosi) >= 0 &&
        find_af(p.SCK, sclk) >= 0 && !occupied_map[idx]) {
      occupied_map[idx] = true;
      claim_pin(miso);
      claim_pin(mosi);
      claim_pin(sclk);
      return true;
    }
    ++idx;
  }
  return false; // Invalid Pins were selecteds
}

void SPI::write(uint8_t *tx_buffer) {

  // TODO:
}
void SPI::transfer_start(uint8_t *tx_buffer) {
  // TODO:
}

void SPI::transfer_end() {
  // TODO:
}

void SPI::read(uint8_t *tx_buffer, uint8_t *buffer, uint8_t num_bytes) {
  // TODO:
}
