#include "ServoMotor.h"
#include "GPIODriver.h"
#include "PWMOut.h"
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>
#include <cmath>

/*
  - constructor
  - All 3 PWM channels get the same frequency (PWM_FREQ_HZ)
  - The first PWMOut to init a timer sets that timer's frequency for every channel that shares it
*/
ServoMotor::ServoMotor(Pin En, Pin U, Pin V, Pin W)
    : enable_{En, GPIO::Mode::Output}, U_{U, PWM_FREQ_HZ}, V_{V, PWM_FREQ_HZ}, W_{W, PWM_FREQ_HZ} {}

/*
  sets up the PWM timers and pins 
*/
bool ServoMotor::init() {
  if (initalized_) {
    return true;
  }

  //check for failure: either EN pin couldn't be claimed (not connected) or timer or timer channel failed
  if (!enable_.init() || !U_.init() || !V_.init() || !W_.init()) {
    return false; 
  }

  enable_.write(false); //driver stays off until enable() is called (just in case)
  setPWMOut(0.5f, 0.5f, 0.5f); //50% duty cycle = no voltage diff bw coils = no current
  initialized_ = true; 
  return true; 
}
void ServoMotor::enable() {
  if (!initialized_) {
    return;
  }
  //set 0 voltage PWM, then release the driver 
  setPWMOut(0.5f, 0.5f, 0.5f);
  enable_.write(true); //gpio
  enabled_ = true; //software flag
}
void ServoMotor::disable() {
  enabled_ = false; //clear flag first
  enable_.write(false); //then stop hardware 
  setPWMOut(0.5f, 0.5f, 0.5f);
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
