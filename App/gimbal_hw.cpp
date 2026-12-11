#include "gimbal_hw.h"

#include "GimbalControlTask.h"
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
  printf("%s %s\n", what, ok ? "ok" : "FAILED");
}

void startGimbal(Adcs *adcs) {
  // Hardware init here, before the tasks run, so two tasks never claim pins
  // or touch clock registers at the same time.
  report("Motor X init", motorX().init());
  report("Encoder X init", encoderX().init());
  report("Motor Y init", motorY().init());
  report("Encoder Y init", encoderY().init());
  static GimbalControlConfig config{&motorX(), &encoderX(), &motorY(),
                                    &encoderY(), adcs};
  createGimbalControlTasks(&config);
}
