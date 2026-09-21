#ifndef SPI_H
#define SPI_H

#include "stm32f4xx_hal.h"
#include "spi.h"
#include <utility>
#include "FreeRTOS.h"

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

    static void processPacket();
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
    uint8_t txBuffer[BUFFER_LEN];

    // Ping Pong Buffers
    uint8_t rxBuffer1[BUFFER_LEN];
    uint8_t rxBuffer2[BUFFER_LEN];

    // pointers to buffers for easy swapping
    uint8_t *dmaBuffer = rxBuffer1;
    uint8_t *processBuffer = rxBuffer2;

    // GPIO pins for assigning pindefs
    GPIO_Typedef *GPIOx;
    uint16_t GPIO_Pin;

    TaskHandle_t spiTaskHandle = nullptr;
}

#endif /* SPI_H */