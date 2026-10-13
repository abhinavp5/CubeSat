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
  if (initialized_) {
    return true;
  }

  //check for failure: either EN pin couldn't be claimed (not connected) or timer or timer channel failed
  if (!U_.init() || !V_.init() || !W_.init()) {
    return false; 
  }
  enable.init(); 
  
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

/*
  - U_q and U_d represent the voltage components in the d-q frame (standard coordinate system that rotates with the rotor)
  - goal: produce a magnetic field pointing 90 degrees ahead of the rotor. since coils r fixed in space and rotor turns 
          the vector has to be continuously re-aimed
  - just used standard formulas found online (when 3 coils sit 120 degrees apart)
  */
void ServoMotor::setPhaseVoltage(float U_q, float U_d, float angle_el) {
  if (!enabled_) {
    return; 
  }
  const float Sqrt3Over2 = 0.86602540378f; //for quick use later

  const float sine_angle = sinf(angle_el);
  const float cos_angle = cosf(angle_el);

  //limits the length of the voltage vector (U_q, U_d) to ensure that the length is <= 3V
  const float magnitude = sqrtf(U_q * U_q + U_d * U_d); //vector length w pythagorean theorem 
  if (magnitude > VOLTAGE_LIMIT) {
    const float scale = VOLTAGE_LIMIT / magnitude; 
    U_q *= scale;
    U_d *= scale;
  }

  //inverse park transform: rotor frame (d, q) --> stationary frame (alpha, beta)
  //this basically converts vectors from being interms of the rotor to being in terms of the stator
  const float U_alpha = cos_angle * U_d - sine_angle * U_q; 
  const float U_beta = sine_angle * U_d + cos_angle * U_q; 

  //inverse clark transform: (alpha, beta) --> 3 phase voltages centered on half the supply voltage
  //3 phase voltages, each 120 degrees apart; they need to sum to zero
  const float half_supply = SUPPLY_V * 0.5f; 
  const float U_a = U_alpha + half_supply; 
  const float U_b = (-0.5f * U_alpha) + (Sqrt3Over2 * U_beta) + half_supply; 
  const float U_c = (-0.5f * U_alpha) - (Sqrt3Over2 * U_beta) + half_supply; 

  //phase voltages become the PWM duty cycles 
  setPWMOut(U_a / SUPPLY_V, U_b / SUPPLY_V, U_c / SUPPLY_V);
}
/*
  helper function to write each of the PWM outputs at once 
*/
void ServoMotor::setPWMOut(float a, float b, float c) {
  U_.write(a);
  V_.write(b); 
  W_.write(c); 
}
