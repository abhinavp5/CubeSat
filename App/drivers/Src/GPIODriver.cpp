#include "GPIODriver.h"

GPIO::GPIO(Pin pin, Mode mode, Pull pull)
    : pin_{pin}, mode_{mode}, pull_{pull} {
  // Any pin can be a GPIO, so the only check is that nobody else owns it
  claimed_ = claim_pin(pin_);
}

bool GPIO::init() {
  if (!claimed_) {
    return false; // NC, reserved, or owned by another driver
  }
  if (hw_ready_) {
    return true;
  }
  enable_port_clock(pin_.block);
  if (mode_ == Mode::Output) {
    // Latch low before switching to output so the pin never glitches high
    HAL_GPIO_WritePin(pin_.block, pin_.block_mask, GPIO_PIN_RESET);
  }
  GPIO_InitTypeDef cfg{};
  cfg.Pin = pin_.block_mask;
  cfg.Mode = static_cast<uint32_t>(mode_);
  cfg.Pull = static_cast<uint32_t>(pull_);
  cfg.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(pin_.block, &cfg);
  hw_ready_ = true;
  return true;
}

void GPIO::write(bool high) {
  if (hw_ready_) {
    HAL_GPIO_WritePin(pin_.block, pin_.block_mask,
                      high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

void GPIO::toggle() {
  if (hw_ready_) {
    HAL_GPIO_TogglePin(pin_.block, pin_.block_mask);
  }
}

bool GPIO::read() const {
  return hw_ready_ &&
         HAL_GPIO_ReadPin(pin_.block, pin_.block_mask) == GPIO_PIN_SET;
}
