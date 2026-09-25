#include "SpiDriver.h"
#include "peripheral_map.h"
#include "pindef.h"

SPI::SPI(Pin MISO, Pin MOSI, Pin SCLK) : miso{MISO}, mosi{MOSI}, sclk{SCLK} {
  if (_validate_spi_pin()) {
    intialized = true;
  }
}

bool SPI::_validate_spi_pin() {
  uint8_t idx = 0;
  for (const auto &p : spi_peripheral_list) {
    if (miso.global_mask & p.MISO && mosi.global_mask & p.MOSI &&
        sclk.global_mask & p.SCLK) {
      if (!occupied_map[idx]) {
        occupied_map[idx] = true;
        return true;
      } else {
        return false;
      }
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
