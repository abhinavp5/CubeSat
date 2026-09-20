#ifndef SPI_H
#define SPI_H

#include "stm32f4xx_hal.h"
#include "spi.h"

enum class DMA_MODE
{
    NONE,
    DMA_MODE_NORMAL,
    DMA_MODE_CIRCULAR,
};

class Spi
{
public:
    SPI(SPI_HandleTypeDef *spi_handle);

    void transfer();
    /*Master writes direclty to slave junk recieved*/
    void write();
    /*Master tells slave to sned something slave sends info*/
    void read();

    static SPI fromHandle(SPI_HandleTypeDef &spi_handle);

    void handleISRTransfer();
private:
    static SPI *instances[3];
    static constexpr BUFFER_LEN = 16;
    bool initalized;
    volatile bool transfer_finished;
    volatile bool transfer_started;
    SPI_HandleTypeDef *hspi; // Spi instance
    DMA_MODE dma_mode;
    uint8_t[BUFFER_LEN] txBuffer;
    uint8_t[BUFFER_LEN] rxBuffer;

    // GPIO pins for assigning pindefs
    GPIO_Typedef *GPIOx;
    uint16_t GPIO_Pin;
}

#endif /* SPI_H */