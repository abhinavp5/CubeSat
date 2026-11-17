#include "gimbal_hw.h"

#include "GimbalAxisTask.h"
#include "GimbalShared.h"
#include "board_pins.h"
#include <stdio.h>

ServoMotor &motorX() {
  static ServoMotor m{MOTOR_X_EN, MOTOR_X_U, MOTOR_X_V, MOTOR_X_W};
  return m;
}

ServoMotor &motorY() {
  static ServoMotor m{MOTOR_Y_EN, MOTOR_Y_U, MOTOR_Y_V, MOTOR_Y_W};
  return m;
}

Encoder &encoderX() {
  static Encoder e{ENCODER_X_SDA, ENCODER_X_SCL};
  return e;
}

Encoder &encoderY() {
  static Encoder e{ENCODER_Y_SDA, ENCODER_Y_SCL};
  return e;
}

void report(const char *what, bool ok) {
  printf("%s %s\n", what, ok ? "ok" : "FAILED (pins taken or invalid?)");
}

void startGimbalAxes(GimbalAxis::Mode mode) {
  static GimbalAxis axis_x{motorX(), encoderX()};
  static GimbalAxis axis_y{motorY(), encoderY()};
  // Hardware init here, before the tasks run, so two tasks never claim pins
  // or touch clock registers at the same time.
  report("Gimbal X init", axis_x.init());
  report("Gimbal Y init", axis_y.init());

  static GimbalAxisTaskConfig cfg_x{"Gimbal X", gimbal::kAxisX, &axis_x,
                                    &encoderX(), mode};
  static GimbalAxisTaskConfig cfg_y{"Gimbal Y", gimbal::kAxisY, &axis_y,
                                    &encoderY(), mode};
  createGimbalAxisTask(&cfg_x);
  createGimbalAxisTask(&cfg_y);
}
