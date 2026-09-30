#ifndef GPIO_DRIVER_H
#define GPIO_DRIVER_H

#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"

// Plain digital pin. Analog belongs to the ADC and the interupt can be later
class GPIO {
public:
  enum class Mode : uint32_t {
    Input = GPIO_MODE_INPUT,
    Output = GPIO_MODE_OUTPUT_PP,
  };
  enum class Pull : uint32_t {
    None = GPIO_NOPULL,
    Up = GPIO_PULLUP,
    Down = GPIO_PULLDOWN,
  };

  // Only claims the pin; touches no hardware, like I2C and PWMOut
  GPIO(Pin pin, Mode mode, Pull pull = Pull::None);

  bool init(); // call after SystemClock_Config; outputs start low
  void write(bool high);
  void toggle();
  bool read() const; // pin level, for inputs and outputs alike

private:
  Pin pin_;
  Mode mode_;
  Pull pull_;
  bool claimed_ = false;  // pin was free and is now ours
  bool hw_ready_ = false; // init() configured the pin
};

#endif
