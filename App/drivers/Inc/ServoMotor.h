#ifndef SERVO_MOTOR_H
#define SERVO_MOTOR_H

#include "GPIODriver.h"
#include "PWMOut.h"
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>

class ServoMotor {
private:
  GPIO enable_;
  PWMOut U_, V_, W_;
  bool initalized_ = false;

public:
  ServoMotor(Pin En, Pin U, Pin V, Pin W);
  bool init();
  void enable();
  void disable();
  void setPhaseVoltage();
};

#endif /*SERVO_MOTOR_H*/
