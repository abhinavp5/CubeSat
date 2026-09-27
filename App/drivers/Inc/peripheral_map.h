#ifndef PERIPHERAL_MAP_H
#define PERIPHERAL_MAP_H

// Valid pin/AF tables (valid_*_configs, *_peripheral_list, *_INSTANCE_LEN)
// are generated for the configured MCU by tools/generate_pins.py
#include "peripheral_pins.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>

// Main Connectivity Peripherals
struct i2c_peripheral {
  I2C_TypeDef *i2c_handle;
  Pin SDA;
  Pin SCL;
};

struct spi_peripheral {
  SPI_TypeDef *spi_handle;
  Pin MOSI;
  Pin MISO;
  Pin SCLK;
};

struct can_peripheral {
  FDCAN_GlobalTypeDef *can_handle;
  Pin CAN_Rx;
  Pin Can_tx;
};

struct usart_peripheral {
  USART_TypeDef *usart_handle;
  Pin Tx;
  Pin Rx;
  Pin Clk; // Allowed to be optional if async
  uint16_t baud_rate;
};

struct pwm_peripheral {
  TIM_TypeDef *tim_handle;
  Pin pin;
};

// AF for `pin` among one signal's `options`, or -1 if the pin can't carry it
template <size_t N>
constexpr int find_af(const std::array<pin_option, N> &options,
                      const Pin &pin) {
  if (pin.id == NC_ID) {
    return -1;
  }
  for (const pin_option &o : options) {
    if (o.id == pin.id) {
      return o.af;
    }
  }
  return -1;
}

/* Pin ownership
 * Every driver claims its pins here, so two peripherals can never be
 * configured onto the same pin. Not thread-safe: construct drivers from one
 * place at startup. */

// Pins the board uses for fixed functions; never handed to a driver
inline constexpr std::array<uint8_t, 9> RESERVED_PINS{
    PA11_ID, PA12_ID, // USB_DM / USB_DP
    PA13_ID, PA14_ID, // SWDIO / SWCLK (debugger)
    PC14_ID, PC15_ID, // LSE crystal
    PF0_ID,  PF1_ID,  // HSE crystal
    PG10_ID,          // NRST
};

inline std::bitset<PIN_ID_COUNT> claimed_pins;

inline bool pin_is_available(const Pin &pin) {
  if (pin.id >= PIN_ID_COUNT || claimed_pins[pin.id]) {
    return false; // NC, invalid, or already owned by a driver
  }
  for (uint8_t reserved : RESERVED_PINS) {
    if (pin.id == reserved) {
      return false;
    }
  }
  return true;
}

inline bool claim_pin(const Pin &pin) {
  if (!pin_is_available(pin)) {
    return false;
  }
  claimed_pins[pin.id] = true;
  return true;
}

inline void release_pin(const Pin &pin) {
  if (pin.id < PIN_ID_COUNT) {
    claimed_pins[pin.id] = false;
  }
}

inline void enable_port_clock(GPIO_TypeDef *port) {
  if (port == GPIOA) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
  } else if (port == GPIOB) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
  } else if (port == GPIOC) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
  } else if (port == GPIOD) {
    __HAL_RCC_GPIOD_CLK_ENABLE();
  } else if (port == GPIOE) {
    __HAL_RCC_GPIOE_CLK_ENABLE();
  } else if (port == GPIOF) {
    __HAL_RCC_GPIOF_CLK_ENABLE();
  } else if (port == GPIOG) {
    __HAL_RCC_GPIOG_CLK_ENABLE();
  }
}

#endif /*PERIPHERAL_MAP_H*/
