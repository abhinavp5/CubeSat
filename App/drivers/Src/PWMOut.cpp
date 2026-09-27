

#include "PWMOut.h"
#include "FreeRTOSConfig.h"
#include "peripheral_map.h"
#include <array>
#include <vector>

// Inits the timer
PWMOut::PWMOut(Pin pin, uint32_t frequency_hz)
    : pin_{pin}, freq_{frequency_hz} {
  if (_validate_pwm_pins()) {
    initialized_ = true;
  }
}

std::pair<uint32_t, uint32_t>
PWMOut::_calculate_prescaler_period(uint32_t freq) {
  /* General Formulas
  f_pwm = f_tclk/ (prescsaler+1)* (period+1)
  */
  uint32_t ticks = SystemCoreClock / freq;
  // 2^16 in period(arr) register max value
  uint32_t prescaler = (ticks - 1) / 65536;
  uint32_t period = (ticks / (prescaler + 1)) - 1;
  return std::pair<uint32_t, uint32_t>{prescaler, period};
}

bool PWMOut::_validate_pwm_pins() {
  if (!pin_is_available(pin_))
    return false;

  for (const bool shared : {true, false}) {

    uint8_t idx = 0;
    for (const valid_pwm_configs &p : pwm_peripheral_list) {
      if (used_timers[idx] != shared) {
        ++idx;
        continue;
      }
      const std::array<const std::array<pin_option, PWM_MAX_PIN_OPTIONS> *, 4>
          channels{&p.CH1, &p.CH2, &p.CH3, &p.CH4};

      for (uint8_t ch = 0; ch < 4; ++ch) {
        int af = find_af(*channels[ch], pin_);
        if (af < 0)
          continue;
        if (used_channels[idx * 4 + ch])
          continue;
        index_ = idx;
        channel_ = ch * 4;
        af_ = static_cast<uint8_t>(af);
        peripheral_.tim_handle = p.handle();
        peripheral_.pin = pin_;
        used_channels[idx * 4 + ch] = true;
        used_timers[idx] = true;
        claim_pin(pin_);
        return true;
      }
      ++idx;
    }
  }
  return false;
}

bool PWMOut::init() {
  if (!initialized_) {
    return false;
  }
  // INIT timer

  auto [prescaler, period] = _calculate_prescaler_period(freq_);
}

void PWMOut::write(float duty) {}

float PWMOut::read() const {}

void PWMOut::stop() {}
