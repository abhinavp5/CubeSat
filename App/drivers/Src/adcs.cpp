#include "adcs.h"
#include "SpiDriver.h"

Adcs::Adcs(Pin MISO, Pin MOSI, Pin SCLK, Pin CS)
    : spi_(MISO, MOSI, SCLK, CS), intialized_(false) {}

bool Adcs::init(QueueHandle_t &adcs_write_queue) {
  sample_queue_ = adcs_write_queue;
  intialized_ = spi_.init();
  return intialized_;
}

uint16_t Adcs::calculate_crc16_ccitt(const uint8_t *data, size_t length) const {
  uint16_t calculated_crc = 0xFFFF;
  const uint16_t polynomial = 0x1021;
  for (size_t i = 0; i < length; ++i) {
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

bool Adcs::_validate_adcs_frame(const rx_adcs_packet &packet) {
  if (packet.sync != 0xA5 || (packet.status & 0x01u) != 0) {
    return false;
  }
  uint16_t calculated_crc =
      calculate_crc16_ccitt(reinterpret_cast<const uint8_t *>(&packet),
                            sizeof(packet) - sizeof(packet.crc));
  return calculated_crc == packet.crc;
}

bool Adcs::poll() {
  if (!intialized_) {
    return false;
  }
  rx_adcs_packet pkt{};
  uint8_t tx[sizeof(rx_adcs_packet)];
  for (uint8_t &byte : tx) {
    byte = 0xFF;
  }
  if (!spi_.read(tx, reinterpret_cast<uint8_t *>(&pkt),
                 sizeof(rx_adcs_packet))) {
    ++bad;
    ++spi_fail;
    xQueueReset(sample_queue_);
    return false;
  }
  last_raw = pkt;
  if (!_validate_adcs_frame(pkt)) {
    ++bad;
    if (pkt.sync == 0xA5 && (pkt.status & 0x01u) != 0) {
      ++stale;
    }
    xQueueReset(sample_queue_);
    return false; // TODO: add some more detailed error handling
  }
  // Formating the new sample -- Only things that matter
  latest_sample_.timestamp = pkt.timestamp;
  latest_sample_.quaternion[0] = pkt.quaternion[0];
  latest_sample_.quaternion[1] = pkt.quaternion[1];
  latest_sample_.quaternion[2] = pkt.quaternion[2];
  latest_sample_.quaternion[3] = pkt.quaternion[3];
  latest_sample_.gyro[0] = pkt.gyro[0];
  latest_sample_.gyro[1] = pkt.gyro[1];
  latest_sample_.gyro[2] = pkt.gyro[2];

  xQueueOverwrite(sample_queue_, &latest_sample_);
  ++ok;
  return true;
}
