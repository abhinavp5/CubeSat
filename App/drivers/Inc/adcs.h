#ifndef ADCS_H
#define ADCS_H

#include "FreeRTOS.h"
#include "SpiDriver.h"
#include "queue.h"
#include <cstddef>
#include <cstdint>

// ADCSAttitudeMsg_t from the ADCS team's sci_comm.h, which is not packed:
// 38 bytes of data plus 2 bytes of trailing padding (38-39), so the ADCS
// clocks sizeof = 40 bytes. The padding is ignored.
struct rx_adcs_packet {
  uint16_t seq;   // monotonically increasing, wraps
  uint8_t status; // bit 0: 1 = VALID
  uint8_t reserved;
  uint32_t time_ms;
  float q[4];    // [w, x, y, z]
  float gyro[3]; // [x, y, z]
  uint16_t crc;  // CRC-16/CCITT-FALSE of bytes 0-35
};

static_assert(sizeof(rx_adcs_packet) == 40, "ADCS frame must be 40 bytes");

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
  uint32_t ok = 0;           // frames that passed the CRC and status checks
  uint32_t bad = 0;          // SPI failures and rejected frames
  uint32_t stale = 0;        // of bad: CRC ok but the ADCS flagged it INVALID
  uint32_t spi_fail = 0;     // of bad: SPI::read returned false
  rx_adcs_packet last_raw{}; // last bytes clocked in, valid or not

  bool latest(ADCSsample &out, TickType_t wait = 0) const {
    // null until init() has run in the ADCS task; peeking null would assert
    return sample_queue_ != nullptr &&
           xQueuePeek(sample_queue_, &out, wait) == pdTRUE;
  }
};

#endif /* ADCS_H */
