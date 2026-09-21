#include "SpiDriver.h"

template <typename T>
SPI_Driver<T>::SPI_Driver(
    SPI_HandleTypeDef *SPI_handle,
    GPIO_TypeDef *GPIO_handle,
    uint16_t gpio_pin)
    : hspi(SPI_handle),
      hGPIO(GPIO_handle),
      GPIO_Pin(gpio_pin)
{
  completedQueue = xQueueCreate(1, sizeof(T));

  registerInstance(hspi);

  xTaskCreate(
      vRecieverTask,
      "SPI Receiver Task",
      512,
      this,
      3,
      &spiTaskHandle);
}

template <typename T>
void SPI_Driver<T>::transfer(const uint8_t *txPattern)
{
  std::memcpy(txBuffer, txPattern, BUFFER_LEN);

  HAL_GPIO_WritePin(
      hGPIO,
      GPIO_Pin,
      GPIO_PIN_RESET);

  HAL_StatusTypeDef status =
      HAL_SPI_TransmitReceive_DMA(
          hspi,
          txBuffer,
          dmaBuffer,
          BUFFER_LEN);

  if (status != HAL_OK)
  {
    HAL_GPIO_WritePin(
        hGPIO,
        GPIO_Pin,
        GPIO_PIN_SET);
  }
}

template <typename T>
void SPI_Driver<T>::vRecieverTask(void *pvParameters)
{
  SPI_Driver<T> *spi =
      static_cast<SPI_Driver<T> *>(pvParameters);

  T rxData{};

  while (true)
  {

    if (xQueueReceive(
            spi->completedQueue,
            &rxData,
            portMAX_DELAY) == pdTRUE)
    {

      spi->live_sample = rxData;
    }
  }
}

template <typename T>
T SPI_Driver<T>::getLiveSample()
{
  return live_sample;
}

template <typename T>
void SPI_Driver<T>::handleDmaCompleteFromISR()
{
  std::swap(dmaBuffer, processBuffer);

  // Start DMA transaction
  HAL_SPI_TransmitReceive_DMA(
      hspi,
      txBuffer,
      dmaBuffer,
      BUFFER_LEN);

  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  // Write to one element queues
  xQueueOverwriteFromISR(
      completedQueue,
      processBuffer,
      &xHigherPriorityTaskWoken);

  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  SPI_Driver_Base *spi = SPI_Driver_Base::fromHandle(hspi);

  if (spi != nullptr)
  {
    spi->handleDmaCompleteFromISR();
  }
}