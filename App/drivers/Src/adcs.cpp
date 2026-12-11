#include "adcs.h"

Adcs::Adcs(Pin MISO, Pin MOSI, Pin SCLK, Pin CS)
    : spi_(MISO, MOSI, SCLK, CS), intialized_(false) {}

bool Adcs::init(QueueHandle_t &adcs_write_queue) {
  sample_queue_ = adcs_write_queue;
  if (!spi_.listen(rx_, held_, sizeof(rx_adcs_packet))) {
    return false;
  }
  intialized_ = true;
  return true;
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

// CRC only: status is checked by poll() so it can count INVALID frames.
bool Adcs::_validate_adcs_frame(const rx_adcs_packet &packet) {
  return calculate_crc16_ccitt(reinterpret_cast<const uint8_t *>(&packet),
                               offsetof(rx_adcs_packet, crc)) == packet.crc;
}

bool Adcs::poll() {
  if (!intialized_) {
    return false;
  }
  spi_.recover();
  const uint16_t bus_err = spi_.take_errors();
  if (bus_err != 0) {
    bad += bus_err;
    spi_fail += bus_err;
  }
  rx_adcs_packet pkt{};
  if (!spi_.take(reinterpret_cast<uint8_t *>(&pkt))) {
    return false;
  }
  last_raw = pkt;
  const bool crc_ok = _validate_adcs_frame(pkt);
  if (!crc_ok || (pkt.status & 0x01u) == 0) {
    ++bad;
    if (crc_ok) {
      ++stale;
    } else {
      spi_.resync(); // may be shifted by stray bytes: start clean
    }
    xQueueReset(sample_queue_);
    return false; // TODO: add some more detailed error handling
  }
  // Formating the new sample -- Only things that matter
  latest_sample_.timestamp = pkt.time_ms;
  latest_sample_.quaternion[0] = pkt.q[0];
  latest_sample_.quaternion[1] = pkt.q[1];
  latest_sample_.quaternion[2] = pkt.q[2];
  latest_sample_.quaternion[3] = pkt.q[3];
  latest_sample_.gyro[0] = pkt.gyro[0];
  latest_sample_.gyro[1] = pkt.gyro[1];
  latest_sample_.gyro[2] = pkt.gyro[2];

  xQueueOverwrite(sample_queue_, &latest_sample_);
  ++ok;
  return true;
}
