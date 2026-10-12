#include "Encoder.h"
#include "I2cDriver.h"

Encoder::Encoder(Pin SDA, Pin SCL) // TODO:check for copy assignent operator
  : bus_{SDA, SCL}, initalized_{bus_.get_initalized()} {}

bool Encoder::init() {
  // TODO:
  return true;
}
bool Encoder::start() {
  // TODO:
  return true;
}
/* notification is the xTaskNotifyWait 3rd argument*/
bool Encoder::parse(uint32_t notification, EncoderSample &sample) {
  // TODO:
  return true;
}
