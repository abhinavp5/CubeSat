#ifndef SPI_H
#define SPI_H

#include "pindef.h"
#include "stm32g474xx.h"
#include <bitset>

class SPI
{
private:
    bool initalized = false;
    SPI_Handle_typedef *spi;
    static std::bitset<spi_instance_len>;
    // TODO: some sort of queue data structure message buffer

    bool _validate_i2c_pin();

public:
    SPI() { Pin * miso,
            Pin * mosi,
            PIN * sclk };
    void write(uint8_t *tx_buffer);
    void transfer_start(uint8_t *tx_buffer);
    void transfer_end() {};
    void read(uint8_t *tx_buffer, uint8_t *buffer, uint8_t num_bytes);
}

#endif /*SPI_H*/
