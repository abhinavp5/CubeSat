#ifndef PWM_OUT_H
#define PWM_OUT_H

#include "peripheral_map.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>

extern "C" {

TIM_HandleTypeDef *TIM_init(TIM_TypeDef *inst, uint32_t prescaler,
                            uint32_t period);
void HAL_TIM_MspPostInit_custom(TIM_TypeDef *timHandle, Pin pin, uint8_t af);
}

class PWMOut {
private:
  inline constexpr static uint8_t MAX_INSTANCES = PWM_INSTANCE_LEN * 4;
  bool initialized_ = false;
  pwm_peripheral peripheral_ = {};
  uint8_t index_ = 0;
  Pin pin_;
  uint8_t af_;
  TIM_HandleTypeDef *hal_ = nullptr;
  static inline std::bitset<PWM_INSTANCE_LEN> used_timers;
  static inline std::bitset<MAX_INSTANCES> used_channels;
  static inline std::array<uint32_t, PWM_INSTANCE_LEN> timer_freq_ = {};
  static inline std::array<TIM_HandleTypeDef *, PWM_INSTANCE_LEN> timer_hal_{};

  uint32_t freq_;
  uint32_t channel_ = 0; // TIM_CHANNEL_1..4

  bool _validate_pwm_pins();
  std::pair<uint32_t, uint32_t> _calculate_prescaler_period(uint32_t freq);

public:
  PWMOut(Pin pin, uint32_t frequency_hz = 20000);

  bool init();            // call after SystemClock_Config, like I2C::init()
  void write(float duty); // [0-1] takes effect next period
  float read() const;     // current duty
  void stop();            // output back to low
};

#endif
