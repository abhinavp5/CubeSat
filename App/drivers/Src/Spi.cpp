#include "Spi.h"
#include "stm32g4xx_hal.h"

SPI::SPI(SPI_HandleTypeDef *SPI_handle, GPIO_TypdeDef *GPIO_handle, uint16_t gpio_pin)
{
  this->SPI_handle = SPI_handle;
  this->GPIO_handle = GPIO_handle;
}

void SPI::transfer(static const uint8_t *txPattern)
{
  HAL_GPIO_WritePin(&gpio_handle, GPIO_pin, GPIO_PIN_RESET); // setting CS low

  // Starting DMA transaction
  if (HAL_SPI_TransmitReceive_DMA(&spi_handle, txPattern, rxBuf, BUFFER_LEN))
  {
    HAL_GPIO_WritePin(&gpio_handle, GPIO_pin, GPIO_PIN_SET); // setting CS low
    return;
  }
}

void SPI::read()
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
// Overriding weak
extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  SPI *spi = SPI::fromHandle(hspi);

  if (spi == nullptr)
  {
    return;
  }

  spi->handleTransferCompleteFromIsr();
}