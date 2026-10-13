#ifndef SERVO_MOTOR_H
#define SERVO_MOTOR_H

#include "GPIODriver.h"
#include "PWMOut.h"
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>
#include <cstdint>

class ServoMotor {
private:
  static constexpr uint32_t PWM_FREQ_HZ = 25000; 
  static constexpr float SUPPLY_V = 12.0f; //12V
  static constexpr float VOLTAGE_LIMIT = 3.0f; //3V - change if needed and verify w real motors (resistance bw 2 phase wires/current drawn <= max current)

  GPIO enable_; //hardware 
  PWMOut U_, V_, W_;
  bool initialized_ = false;
  bool enabled_ = false; //software flag used in enable() and disable()

  void setPWMOut(float a, float b, float c) ;

public:
  ServoMotor(Pin En, Pin U, Pin V, Pin W);
  bool init();
  void enable();
  void disable();
  void setPhaseVoltage(float U_q, float U_d, float angle_el);
};

#endif /*SERVO_MOTOR_H*/
