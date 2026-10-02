#include "AdcsSpiTask.h"
#include "FreeRTOS.h"
#include "TaskCommon.h"
#include "adcs.h"

namespace {
void adcsSpiTask(void *argument) {
  auto &adcs = *static_cast<Adcs *>(argument);
  adcs.init();

  while (1) {
    adcs.poll(); // publishes into the mailbox; bad frames are dropped
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
} // namespace

TaskHandle_t createAdcsSpiTask(Adcs *adcs) {
  TaskHandle_t handle = nullptr;
  // Bigger than tasks::STACK_SIZE: holds an SPI object and calls printf.
  xTaskCreate(adcsSpiTask, "Adcs Spi Task", 512, adcs,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
