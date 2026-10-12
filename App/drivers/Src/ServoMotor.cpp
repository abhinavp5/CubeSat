#include "ServoMotor.h"
#include "GPIODriver.h"
#include "PWMOut.h"
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>
#include <cmath>

ServoMotor::ServoMotor(Pin En, Pin U, Pin V, Pin W)
    : enable_{En, GPIO::Mode::Output}, U_{U}, V_{V}, W_{W}, initalized_{true} {}

/*
  sets up the PWM timers and pins 
*/
bool ServoMotor::init() {
  //makes EN low
  enable_ = false; 

  //50% duty cycle on all 3 phases for no current flow
  //duty of 0.5 means pin is high half the time; if all 3 phases r 0.5, then no voltage difference bw coils --> no current
  setPWMOut(0.5, 0.5, 0.5);
}
void ServoMotor::enable() {
  //set 0 voltage PWM

  //raise EN
}
void ServoMotor::disable() {
  // lowers EN
}
void ServoMotor::setPhaseVoltage() {
  // actual FOC output 
}
/*
  helper function to write each of the PWM outputs at once 
*/
void ServoMotor::setPWMOut(float a, float b, float c) {
  U_.write(a);
  V_.write(b); 
  W_.write(c); 
}
