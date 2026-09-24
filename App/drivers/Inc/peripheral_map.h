#ifndef PERIPHERAL_MAP_H
#define PERIPHERAL_MAP_H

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

struct valid_i2c_configs {
  I2C_TypeDef *i2c_handle;
  uint64_t SDA;
  uint64_t SCL;
};

struct spi_peripheral {
  SPI_TypeDef *spi_handle;
  Pin MOSI;
  Pin MISO;
  Pin SCLK;
};

struct spi_configs {
  SPI_TypeDef *spi_handle;
  uint64_t MOSI;
  uint64_t MISO;
  uint64_t SCLK;
};

struct can_peripheral {
  FDCAN_GlobalTypeDef *can_handle;
  Pin CAN_Rx;
  Pin Can_tx;
};

struct valid_can_confgis {
  FDCAN_GlobalTypeDef *can_handle;
  uint64_t CAN_Rx;
  uint64_t Can_tx;
};

struct usart_peripheral {
  USART_TypeDef *usart_handle;
  Pin Tx;
  Pin Rx;
  Pin Clk; // Allowed to be optional if async
  uint16_t baud_rate;
};

struct valid_usart_configs {
  USART_TypeDef *usart_handle;
  uint64_t Tx;
  uint64_t Rx;
  uint64_t Clk;
};

// Valid Configurations: matches pindef
inline const std::array<valid_i2c_configs, 4> i2c_peripheral_list{
    {{I2C1, PA14.global_mask | PB7.global_mask | PB9.global_mask,
      PA13.global_mask | PA15.global_mask | PB8.global_mask},
     {I2C2, PA8.global_mask | PF0.global_mask,
      PA9.global_mask | PC4.global_mask},
     {I2C3, PB5.global_mask | PC9.global_mask | PC11.global_mask,
      PA8.global_mask | PC8.global_mask},
     {I2C4, PB7.global_mask | PC7.global_mask,
      PA13.global_mask | PC6.global_mask}}};

inline const std::array<spi_configs, 3> spi_peripheral_list{
    {{SPI1, PA7.global_mask | PB5.global_mask,
      PA6.global_mask | PB4.global_mask, PA5.global_mask | PB3.global_mask},
     {SPI2, PA11.global_mask | PB15.global_mask,
      PA10.global_mask | PB14.global_mask, PB13.global_mask | PF1.global_mask},
     {SPI3, PB5.global_mask | PC12.global_mask,
      PB4.global_mask | PC11.global_mask, PB3.global_mask | PC10.global_mask}}};

inline const std::array<valid_can_confgis, 3> can_peripheral_list{
    {{FDCAN1, PA11.global_mask | PB8.global_mask,
      PA12.global_mask | PB9.global_mask},
     {FDCAN2, PB5.global_mask | PB12.global_mask,
      PB6.global_mask | PB13.global_mask},
     {FDCAN3, PA8.global_mask | PB3.global_mask,
      PA15.global_mask | PB4.global_mask}}};

inline const std::array<valid_usart_configs, 6> usart_peripheral_list{{

    // instance, Tx,                                          Rx, Clk
    {USART1, PA9.global_mask | PB6.global_mask | PC4.global_mask,
     PA10.global_mask | PB7.global_mask | PC5.global_mask, PA8.global_mask},
    {USART2, PA2.global_mask | PA14.global_mask | PB3.global_mask,
     PA3.global_mask | PA15.global_mask | PB4.global_mask,
     PA4.global_mask | PB5.global_mask},
    {USART3, PB9.global_mask | PB10.global_mask | PC10.global_mask,
     PB8.global_mask | PB11.global_mask | PC11.global_mask,
     PB12.global_mask | PC12.global_mask},
    {UART4, PC10.global_mask, PC11.global_mask, 0},
    {UART5, PC12.global_mask, PD2.global_mask, 0},
    {LPUART1, PA2.global_mask | PB11.global_mask | PC1.global_mask,
     PA3.global_mask | PB10.global_mask | PC0.global_mask, 0}}};

// Length of the functions
inline constexpr uint8_t i2c_device_count = i2c_peripheral_list.size();
inline constexpr uint8_t spi_device_count = spi_peripheral_list.size();
inline constexpr uint8_t can_peripheral_count = can_peripheral_list.size();
inline constexpr uint8_t usart_peripheral_count = usart_peripheral_list.size();

#endif /*PERIPHERAL_MAP_H*/
