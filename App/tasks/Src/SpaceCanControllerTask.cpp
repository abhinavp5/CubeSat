#include "SpaceCanControllerTask.h"
#include "SpaceCan.h"
#include "SpaceCanConfig.h"
#include "TaskCommon.h"
#include "pindef.h"

namespace {
void spaceCanControllerTask(void *) {
  SpaceCan space_can = SpaceCan(PD0, PD1, PB12, PB13);
  space_can.init(1000000);
  space_can.start();

  while (1) {
    // Switch from Nominal --> Redundant Bus if a heartbeat is not detected
    if (space_can.get_missed_heartbeat() >= SpaceCan::MAX_MISSED_HEARTBEATS) {
      space_can.switchBus();
    }
    vTaskDelay(100); // delay for 100ms
  }
  vTaskDelete(NULL);
}
} // namespace

TaskHandle_t createSpaceCanControllerTask() {
  TaskHandle_t handle = nullptr;
  xTaskCreate(spaceCanControllerTask, "Space CAN Controller Task", 512, nullptr,
              tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}
