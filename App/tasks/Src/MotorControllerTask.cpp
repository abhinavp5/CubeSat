#include "MotorControllerTask.h"
#include "Encoder.h"
#include "GPIODriver.h"
#include "GimbalAxis.h"
#include "I2cDriver.h"
#include "PWMOut.h"
#include "ServoMotor.h"
#include "TaskCommon.h"
#include "adcs.h"
#include "configs.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "queue.h"
#include "stm32g474xx.h"
#include <Eigen/Geometry>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace {
void motorControllerTask(void *argument) {
  Encoder encoderX{PB7, PA11}; // finish  encoder pins
  Encoder encoderY{PA8, PC4};
  ServoMotor motorX{PC3, PC0, PC1, PC2}; // TODO: verify enable pin on PCB
  ServoMotor motorY{PF2, PA0, PA1, PA2}; // TODO: verify enable pin on PCB
  GimbalAxis axisX{motorX, encoderX};
  GimbalAxis axisY{motorY, encoderY};

  axisX.init(); // TODO: might not need these
  axisY.init();
  axisX.start();
  axisY.start();

  config::adcs adcs_config = *static_cast<config::adcs *>(argument);
  QueueHandle_t adcs_queue = *adcs_config.queue;

  while (1) {
    ADCSsample adcs_sample;
    if ((xQueueReceive(adcs_queue, &adcs_sample, portMAX_DELAY))) {
      // Convert quaternions to euler angels
      Eigen::Quaterniond cur_attitude{
          adcs_sample.quaternion[0], adcs_sample.quaternion[1],
          adcs_sample.quaternion[2], adcs_sample.quaternion[3]};

      // TODO: check if this is nessecary might not even be nessecary as adcs
      // group alreayd normalizes
      cur_attitude.normalize();

      // Rotation Matrix
      Eigen::Matrix3f rot_matrix = cur_attitude.toRotationMatrix();
      Eigen::Vector3f angles = rot_matrix.canonicalEulerAngles(2, 1, 0);

      float targetRoll = angles[1];
      float targetPitch = angles[2];
      axisX.setTarget(-targetRoll);
      axisX.setTarget(-targetPitch); //does this have to be axisY?

      // TODO: might need to add the gyro values to thes estimates using the
      // timestamp aswell
      //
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
