#include "MotorControllerTask.h"
#include "GPIODriver.h"
#include "I2cDriver.h"
#include "PWMOut.h"
#include "TaskCommon.h"
#include "adcs.h"
#include "configs.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "queue.h"
#include "stm32g474xx.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace {
void motorControllerTask(void *argument) {
  config::adcs adcs_config = *static_cast<config::adcs *>(argument);
  QueueHandle_t adcs_queue = *adcs_config.queue;
  while (1) {
    ADCSsample adcs_sample;
    if ((xQueueReceive(adcs_queue, &adcs_sample, portMAX_DELAY))) {
      // The data has succesfully arrived this task blcok indefefinetly
    }
  }
}

} // namespace

TaskHandle_t createMotorControllerTask(Adcs *adcs, QueueHandle_t *queue) {
  TaskHandle_t handle = nullptr;
  config::adcs adcs_config{adcs, queue};

  // Bigger than tasks::STACK_SIZE: holds an I2C object and calls printf.
  // One above default so it runs as soon as a DMA frame arrives instead of
  // waiting its turn behind tasks that spin.
  xTaskCreate(motorControllerTask, "Motor Controller Task", 512, &adcs_config,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
