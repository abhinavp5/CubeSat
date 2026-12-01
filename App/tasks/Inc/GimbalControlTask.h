#ifndef GIMBAL_CONTROL_TASK_H
#define GIMBAL_CONTROL_TASK_H

// Test 11: control loop for the 1-axis gimbal. Motors X and Y turn the SAME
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
  Adcs *adcs; // attitude source for readInput(); nullptr = manual only
};

// Starts the control task, one reader task per encoder, and the serial
// console. Call init() on both motors and both encoders first (app_main does).
// The config must stay alive forever (make it static).
void createGimbalControlTasks(GimbalControlConfig *config);

#endif /* GIMBAL_CONTROL_TASK_H */
