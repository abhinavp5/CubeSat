#ifndef ENCODER_H
#define ENCODER_H
#include "I2cDriver.h"
#include <cstdint>

struct EncoderSample {
  uint16_t angle;  // 0..4095 = 0..360 degrees
  TickType_t tick; // when it was read
};

class Encoder {
private:
  I2C bus_;
  bool initialized_ = false;
  static constexpr uint8_t frame_size = 5; // status, raw angle H, raw angle L, angle H, angle L
  uint8_t frames_[2 * frame_size] {}; //2 frames


public:
  Encoder(Pin SDA, Pin SCL);
  bool init();
  bool start();
  /* notification is the xTaskNotifyWait 3rd argument*/
  bool parse(uint32_t notification, EncoderSample &sample);
};

#endif /*ENCODER_H*/
