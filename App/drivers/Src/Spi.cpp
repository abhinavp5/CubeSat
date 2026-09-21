#include "Spi.h"
#include "stm32g4xx_hal.h"
#include "Free"
#include <utility>
#include "FreeRTOS.h"

SPI::SPI(SPI_HandleTypeDef *SPI_handle, GPIO_TypdeDef *GPIO_handle, uint16_t gpio_pin)
{
  // Creating a SPI task

  xTaskCreate(
      SPI::processPacket,
      "SPI Proccessing Task",
      512,
      nullptr,
      3,
      &this->spiTaskHandle);

  this->SPI_handle = SPI_handle;
  this->GPIO_handle = GPIO_handle;
}

void SPI::transfer(static const uint8_t *txPattern)
{

  HAL_GPIO_WritePin(&gpio_handle, GPIO_pin, GPIO_PIN_RESET); // setting CS low

  // Starting DMA transaction
  if (HAL_SPI_TransmitReceive_DMA(&spi_handle, txPattern, dmaBuffer, BUFFER_LEN))
  {
    HAL_GPIO_WritePin(&gpio_handle, GPIO_pin, GPIO_PIN_SET); // setting CS high
    return;
  }
}

static void processPacket()
{

  while (True)
  {
    

    uint8_t completedIndex;
    xQueueRecieve(
      spi->completedQueue,
      &completedIndex,
      portMAX_DELAY
    )
  }
}

void SPI::read(uint8_t)
{
}

void SPI::write(static const uint8_t *txPattern) {}

static SPI SPI::fromHandle(SPI_HandleTypeDef *spi_handle)
{
  if (spi_handle->Instance == SPI1)
  {
    return instances[0];
  }
  else if (spi_handle->Instance == SPI2)
  {
    return instances[1];
  }
  else if (spi_handle->Instance == SPI4)
  {
    return instances[2];
  }
  else
  {
    return nullptr: // TODO: fix this case
  }
}

void handleISRTransfer()
{

  HAL_GPIO_WritePin(&gpio_handle, GPIO_pin, GPIO_PIN_SET); // setting CS low
  transfer_started = true;
}

// Overriding weak -- DMA Callback
extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  // The spi instance we want to modify
  SPI *spi = SPI::fromHandle(hspi);
  // Swap the buffers
  std::swap(spi->dmaBuffer, spi->processBuffer);

  // Start processing the DMA transaction again

  uint8_t completedBuffer = 0;
  xQueueSendFromISR(spi->completedQueue, completedBuffer, spi->spiTaskHandle);

  portYIELD_FROM_ISR(higherPriorityTaskWoken);
}