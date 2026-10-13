#ifndef ENCODER_H
#define ENCODER_H
#include "I2cDriver.h"
#include <cstdint>

struct EncoderSample {
  uint16_t angle;  // 0..4095 = 0..360 degrees
  TickType_t tick; // when it was read
  uint8_t status; //encoder status byte (magnet bits) 
  bool magnet_detected; //status telling us that the magnet has been detected 
  float radians() const { return angle * (6.28318531f / 4096.0f); } //converts angle to radians since GimbalAxis needs radians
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
  bool parse(uint32_t notification, EncoderSample &sample);
  bool read(EncoderSample &sample, TickType_t timeout); //wait till timeout for next frame, then parse
  bool restart(); //stop + start the stream, used after an i2c error 
  uint16_t errors() const { return bus_.get_errors(); } //i2c error count
};

#endif /*ENCODER_H*/
