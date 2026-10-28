// #include "Encoder.h"
// #include "I2cDriver.h"
// #include <cstdint>
// #include <cstdio>

// //encoder constants 
// namespace {
//   constexpr uint8_t AS5600Addr = 0x36; 
//   constexpr uint8_t StatusReg = 0x0B; //frame starts here

//   //not much documentation on if this is the correct order or if it should be flipped 
//   //TODO: come back to this and verify w a datasheet
//   constexpr uint8_t StatusMH = 1u << 3; //magnet is too strong 
//   constexpr uint8_t StatusML = 1u << 4; //magnet is too weak 
//   constexpr uint8_t StatusMD = 1u << 5; //magnet is detected
  
//   constexpr uint32_t I2cBaud = 400000; //I2C clock speed in bits per sec, this = 400 kHz; AS5600 can support up to 1MHz
// }

// Encoder::Encoder(Pin SDA, Pin SCL) 
//   : bus_{SDA, SCL}, initialized_{bus_.get_initialized()} {}

// bool Encoder::init() {
//   //fail conditions 
//   if (!initialized_) {
//     printf("Encoder: I2C pins invalid or already taken \n");
//     return false; 
//   }
//   if (!bus_.init(I2cBaud)) {
//     printf("Encoder: I2C init has failed \n");
//     return false; 
//   }

//   uint8_t reg = StatusReg; 
//   uint8_t status = 0; //copy of the chip's status register
//   //print diff messages based on encoder status 
//   if (!bus_.write(AS5600Addr, &reg, 1) || !bus_.read(AS5600Addr, &status, 1)) {
//     printf("Encoder: no response from I2C (check wiring) \n");
//     return false;
//   }
//   if (!(status & StatusMD)) {
//     printf("Encoder: no magnet detected \n");
//     return false; 
//   }
//   if (status & StatusMH) {
//     printf("Encoder: magnet is too strong \n");
//   }
//   if (status & StatusML) {
//     printf("Encoder: magnet is too weak \n");
//   }
//   return true; 
// }

// bool Encoder::start() {
//   //i2c method that reads N bytes from the register of the specified decvice  
//   return bus_.start_transfer(AS5600Addr, StatusReg, frames_, frame_size);
// }

// /* notification is the xTaskNotifyWait 3rd argument*/
// bool Encoder::parse(uint32_t notification, EncoderSample &sample) {
//   //i2c stream failed || notification doesn't fit in the driver's double buffers
//   //won't be able to parse of either r true
//   if (notification == I2C::ERROR_STATE || notification > 1) {
//     return false;
//   }
//   const uint8_t *f = bus_.frame(notification);
//   const uint8_t status = f[0]; //0-status, 1-raw angle high, 2-raw angle low, 3-angle high, 4-angle low

//   //building the 12 bit angle
//   const uint16_t raw = static_cast<uint16_t>(((f[1] & 0x0F) << 8) | f[2]);

//   //done w buffer so let ISR reuse it --> clears pending_ flag
//   bus_.release(); 

//   sample.status = status; 
//   sample.magnet_ok = (status & StatusMD); 
//   sample.angle = raw; 
//   sample.tick = xTaskGetTickCount(); 
//   return true;
// }

// //sleeps until the interrupt notifies the task --> then passes the notif value to parse
// bool Encoder::read(EncoderSample &sample, TickType_t timeout) {
//   uint32_t notif = 0; 
//   if (xTaskNotifyWait(0, 0, &notif, timeout) != pdTRUE) { //!pdTRUE/pdFALSE means we timed out
//     return false;
//   }
//   return parse(notif, sample);
// }

// //recovery path after a read error
// //this stops the stream, waits for 2ms, then starts again
// bool Encoder::restart() {
//   bus_.stop_transfer(); 
//   vTaskDelay(pdMS_TO_TICKS(2)); //converts 2 ms to ticks 
//   return start();
// }

#include "Encoder.h"
#include "I2cDriver.h"
#include <cstdint>
#include <cstdio>

//encoder constants 
namespace {
  constexpr uint8_t AS5600Addr = 0x36; 
  constexpr uint8_t StatusReg = 0x0B; //frame starts here

  //not much documentation on if this is the correct order or if it should be flipped 
  //TODO: come back to this and verify w a datasheet
  constexpr uint8_t StatusMH = 1u << 3; //magnet is too strong 
  constexpr uint8_t StatusML = 1u << 4; //magnet is too weak 
  constexpr uint8_t StatusMD = 1u << 5; //magnet is detected
  
  // CHANGED 400 kHz -> 100 kHz. The chip runs at 16 MHz, and every encoder
  // frame costs CPU time in interrupts. At 400 kHz two encoders streaming
  // nonstop (~5000 frames/s each) used nearly all of it, so with both axes
  // running the console never got to run. 100 kHz still gives ~1300
  // readings/s per encoder, more than the 1 kHz control loop uses.

  //lower this value to slow the I2C clock speed, which will reduce the number of encoder frames per second
  constexpr uint32_t I2cBaud = 100000; //I2C clock speed in bits per sec; AS5600 can support up to 1MHz
}

Encoder::Encoder(Pin SDA, Pin SCL) 
  : bus_{SDA, SCL}, initialized_{bus_.get_initialized()} {}

bool Encoder::init() {
  //fail conditions 
  if (!initialized_) {
    printf("Encoder: I2C pins invalid or already taken \n");
    return false; 
  }
  if (!bus_.init(I2cBaud)) {
    printf("Encoder: I2C init has failed \n");
    return false; 
  }

  uint8_t reg = StatusReg; 
  uint8_t status = 0; //copy of the chip's status register
  //print diff messages based on encoder status 
  if (!bus_.write(AS5600Addr, &reg, 1) || !bus_.read(AS5600Addr, &status, 1)) {
    printf("Encoder: no response from I2C (check wiring) \n");
    return false;
  }
  if (!(status & StatusMD)) {
    printf("Encoder: no magnet detected \n");
    return false; 
  }
  if (status & StatusMH) {
    printf("Encoder: magnet is too strong \n");
  }
  if (status & StatusML) {
    printf("Encoder: magnet is too weak \n");
  }
  return true; 
}

bool Encoder::start() {
  //i2c method that reads N bytes from the register of the specified decvice  
  return bus_.start_transfer(AS5600Addr, StatusReg, frames_, frame_size);
}

/* notification is the xTaskNotifyWait 3rd argument*/
bool Encoder::parse(uint32_t notification, EncoderSample &sample) {
  //i2c stream failed || notification doesn't fit in the driver's double buffers
  //won't be able to parse of either r true
  if (notification == I2C::ERROR_STATE || notification > 1) {
    return false;
  }
  const uint8_t *f = bus_.frame(notification);
  const uint8_t status = f[0]; //0-status, 1-raw angle high, 2-raw angle low, 3-angle high, 4-angle low

  //building the 12 bit angle
  const uint16_t raw = static_cast<uint16_t>(((f[1] & 0x0F) << 8) | f[2]);

  //done w buffer so let ISR reuse it --> clears pending_ flag
  bus_.release(); 

  sample.status = status; 
  sample.magnet_ok = (status & StatusMD); 
  sample.angle = raw; 
  sample.tick = xTaskGetTickCount(); 
  return true;
}

//sleeps until the interrupt notifies the task --> then passes the notif value to parse
bool Encoder::read(EncoderSample &sample, TickType_t timeout) {
  uint32_t notif = 0; 
  if (xTaskNotifyWait(0, 0, &notif, timeout) != pdTRUE) { //!pdTRUE/pdFALSE means we timed out
    return false;
  }
  return parse(notif, sample);
}

//recovery path after a read error
//this stops the stream, waits for 2ms, then starts again
bool Encoder::restart() {
  bus_.stop_transfer(); 
  vTaskDelay(pdMS_TO_TICKS(2)); //converts 2 ms to ticks 
  return start();
}