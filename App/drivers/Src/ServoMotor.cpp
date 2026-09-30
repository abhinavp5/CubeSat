
#include "ServoMotor.h"
#include "GPIODriver.h"
#include "PWMOut.h"
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>

ServoMotor::ServoMotor(Pin En, Pin U, Pin V, Pin W)
    : enable_{En, GPIO::Mode::Output}, U_{U}, V_{V}, W_{W}, initalized_{true} {}

bool ServoMotor::init() {
  // TODO:
}
void ServoMotor::enable() {
  // TODO:
}
void ServoMotor::disable() {
  // TODO:
}
void setPhaseVoltage() {
  // TODO:
}
