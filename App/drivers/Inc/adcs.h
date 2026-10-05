#ifndef ADCS_H
#define ADCS_H

#include "FreeRTOS.h"
#include "queue.h"
#include <SpiDriver.h>
#include <cstdint>

// 37 Bytes
struct rx_adcs_packet {
  uint8_t sync;
  uint8_t sequence_number;
  uint32_t timestamp;
  float quaternion[4];
  float gyro[3];
  uint8_t status;
  uint16_t crc;
};

struct ADCSsample {
  uint32_t timestamp;
  float quaternion[4];
  float gyro[3];
};

class Adcs {
private:
  SPI spi_;
  bool intialized_;

  // Length-1 mailbox: producer overwrites, consumers peek. Keeps the latest
  // attitude instead of a backlog of stale ones.
  QueueHandle_t sample_queue_ = nullptr;
  ADCSsample latest_sample_;
  bool _validate_adcs_frame(const rx_adcs_packet &packet);

public:
  Adcs(Pin MISO, Pin MOSI, Pin SCLK);
  uint16_t calculate_crc16_ccitt(const uint8_t *data, size_t length) const;
  bool init(QueueHandle_t &adcs_write_queue);

  bool poll();

  bool latest(ADCSsample &out, TickType_t wait = 0) const {
    return xQueuePeek(sample_queue_, &out, wait) == pdTRUE;
  }
};

#endif /* ADCS_H */
