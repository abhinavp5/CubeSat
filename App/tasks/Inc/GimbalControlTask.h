#ifndef GIMBAL_CONTROL_TASK_H
#define GIMBAL_CONTROL_TASK_H

// Control loop for the 1-axis gimbal (flight and tests 4 and 7). Motors X and Y turn the SAME
// shaft, so they are never driven separately: one controller computes one
// torque and sends it to both motors. Nothing calibrates at boot; each
// motor's home angle and drive offset are constants you fill in at the top of
// GimbalControlTask.cpp (setup mode measures them for you, once).
//
// A move is an offset from home, the same for both motors:
//   target_X = home_X + sign_X * offset      target_Y = home_Y + sign_Y * offset

#include "Encoder.h"
#include "FreeRTOS.h"
#include "ServoMotor.h"
#include "adcs.h"
#include "task.h"

struct GimbalControlConfig {
  ServoMotor *motor_x;
  Encoder *encoder_x;
  ServoMotor *motor_y;
  Encoder *encoder_y;
  Adcs *adcs; // attitude source for readInput(); nullptr = manual (`t <deg>`)
};

// Starts the control task, one reader task per encoder, and the serial
// console. Call init() on both motors and both encoders first (app_main does).
// The config must stay alive forever (make it static).
void createGimbalControlTasks(GimbalControlConfig *config);

// Latest state, for housekeeping. Safe to call from any task.
struct GimbalStatus {
  uint8_t state;      // 0 off, 1 running, 2 paused, 3 fault
  float angle_deg;    // offset from home, encoder X
  float angle_y_deg;  // offset from home, encoder Y
  const char *reason; // why it isn't running, "" while it is
};
GimbalStatus gimbal_status();

#endif /* GIMBAL_CONTROL_TASK_H */
