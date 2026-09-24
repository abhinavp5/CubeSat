#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g474xx.h"
#include <bitset>

class SPI {
private:
  bool intialized = false;
  spi_peripheral *peripheral;
  inline static std::bitset<SPI_INSTANCE_LEN> occupied_map;
  Pin miso;
  Pin mosi;
  Pin sclk;
  // TODO: some sort of queue data structure message buffer

  bool _validate_spi_pin();

public:
  SPI(Pin MISO, Pin MOSI, Pin SCLK);
  void write(uint8_t *tx_buffer);
  void transfer_start(uint8_t *tx_buffer);
  void transfer_end();
  void read(uint8_t *tx_buffer, uint8_t *buffer, uint8_t num_bytes);
};

#endif /*SPI_DRIVER_H*/
