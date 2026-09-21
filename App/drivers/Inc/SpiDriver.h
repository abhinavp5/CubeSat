#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include "FreeRTOS.h"
#include "queue.h"
#include "spi.h"
#include "stm32g4xx_hal.h"
#include "task.h"

#include <cstring>
#include <utility>

class SPI_Driver_Base
{
public:
  virtual void handleDmaCompleteFromISR() = 0;

  static SPI_Driver_Base *fromHandle(SPI_HandleTypeDef *hspi)
  {
    if (hspi->Instance == SPI1)
    {
      return instances[0];
    }

    if (hspi->Instance == SPI2)
    {
      return instances[1];
    }

    if (hspi->Instance == SPI4)
    {
      return instances[2];
    }

    return nullptr;
  }

protected:
  void registerInstance(SPI_HandleTypeDef *hspi)
  {
    if (hspi->Instance == SPI1)
    {
      instances[0] = this;
    }
    else if (hspi->Instance == SPI2)
    {
      instances[1] = this;
    }
    else if (hspi->Instance == SPI4)
    {
      instances[2] = this;
    }
  }

private:
  inline static SPI_Driver_Base *instances[3] = {
      nullptr,
      nullptr,
      nullptr};
};

template <typename T>
class SPI_Driver : public SPI_Driver_Base
{
public:
  SPI_Driver(
      SPI_HandleTypeDef *SPI_handle,
      GPIO_TypeDef *GPIO_handle,
      uint16_t gpio_pin);

  void transfer(const uint8_t *txPattern);

  T getLiveSample();

  void handleDmaCompleteFromISR() override;

private:
  static constexpr uint16_t BUFFER_LEN = sizeof(T);

  static void vRecieverTask(void *pvParameters);

  SPI_HandleTypeDef *hspi;
  GPIO_TypeDef *hGPIO;
  uint16_t GPIO_Pin;

  uint8_t txBuffer[BUFFER_LEN]{};

  uint8_t rxBuffer1[BUFFER_LEN]{};
  uint8_t rxBuffer2[BUFFER_LEN]{};

  uint8_t *dmaBuffer = rxBuffer1;
  uint8_t *processBuffer = rxBuffer2;

  QueueHandle_t completedQueue = nullptr;
  TaskHandle_t spiTaskHandle = nullptr;

  T live_sample{};
};

#endif