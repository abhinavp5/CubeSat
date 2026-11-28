#ifndef ADCS_H
#define ADCS_H

#include "FreeRTOS.h"
#include "SpiDriver.h"
#include "queue.h"
#include <cstddef>
#include <cstdint>

// 40-byte little-endian wire frame; natural alignment supplies bytes 2-3 and 37.
struct rx_adcs_packet {
  uint8_t sync;
  uint8_t sequence_number;
  uint32_t timestamp;
  float quaternion[4];
  float gyro[3];
  uint8_t status;
  uint16_t crc;
};
static_assert(sizeof(rx_adcs_packet) == 40, "ADCS frame must be 40 bytes");
static_assert(offsetof(rx_adcs_packet, timestamp) == 4, "ADCS timestamp offset");
static_assert(offsetof(rx_adcs_packet, crc) == 38, "ADCS CRC offset");

struct ADCSsample {
  uint32_t timestamp;
  float quaternion[4];
  float gyro[3];
};

class Adcs {
private:
  SPI spi_;
  bool intialized_;
  uint8_t rx_[sizeof(rx_adcs_packet)]{};
  uint8_t held_[sizeof(rx_adcs_packet)]{};

  // Length-1 mailbox: producer overwrites, consumers peek. Keeps the latest
  // attitude instead of a backlog of stale ones.
  QueueHandle_t sample_queue_ = nullptr;
  ADCSsample latest_sample_;
  bool _validate_adcs_frame(const rx_adcs_packet &packet);

public:
  // This board is the SPI slave. The ADCS master clocks one 40-byte frame
  Adcs(Pin MISO, Pin MOSI, Pin SCLK, Pin CS);
  uint16_t calculate_crc16_ccitt(const uint8_t *data, size_t length) const;
  bool init(QueueHandle_t &adcs_write_queue);

  bool poll();
  uint32_t ok = 0;  // frames that passed sync, stale and CRC checks
  uint32_t bad = 0;   // SPI failures and rejected frames
  uint32_t stale = 0; // of bad: well-formed but the bridge flagged it stale
  uint32_t spi_fail = 0;      // of bad: SPI::read returned false
  rx_adcs_packet last_raw{};  // last bytes clocked in, valid or not

  bool latest(ADCSsample &out, TickType_t wait = 0) const {
    return xQueuePeek(sample_queue_, &out, wait) == pdTRUE;
  }
};

#endif /* ADCS_H */
