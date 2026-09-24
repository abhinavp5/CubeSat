#ifndef PERIPHERAL_MAP_H
#define PERIPHERAL_MAP_H

#include "pindef.h"
#include "stm32l476"

// Main Connectivity Peripherals
struct i2c_peripheral
{
    I2C_HandleTypeDef *i2c_handle;
    Pin *SDA;
    Pin *SCL;
};

struct spi_peripheral
{
    SPI_HandleTypeDef *spi_handle;
    Pin *MOSI;
    Pin *MISO;
};

struct can_peripheral
{
    FDCAN_HandleTypeDef *can_handle;
    Pin *CAN_Rx;
    Pin *Can_tx;
};

struct usart_peripheral
{
    USART_TypeDef *usart_handle;
    Pin *Tx;
    Pin *Rx;
    Pin *Clk; // Allowed to be optional if async
    uint16_t baud_rate;
};




// Valid Configurations
const i2c_peripheral i2c_peripheral_list[] = {
    {I2C1, PA14.universal_mask | PB7.universal_mask | PB9.universal_mask, PA13.universal_mask | PA15.universal_mask},
    {I2C2, PA8.universal_mask, PC4.universal_mask | PA9.universal_mask},
    {I2C3, PC9.universal_mask | PC11.universal_mask | PB5.universal_mask, PC8.universal_mask | PA8.universal_mask},
    {I2C4, PC7.universal_mask | PB7.universal_mask, PC6.universal_mask | PA13.universal_mask}
};
const spi_peripheral spi_peripheral_list[] = {
    {SPI2, PB15.universal_mask, PB14.universal_mask, PB13.universal_mask}
};
const can_peripheral can_peripheral_list[] = {
    {FDCAN1, PA11.universal_mask, PA12.universal_mask | PB9.universal_mask},
    {FDCAN2, PB12.universal_mask | PB5.universal_mask, PB13.universal_mask | PB6.universal_mask},
    {FDCAN3, PA8.universal_mask | PB3.universal_mask, PA15.universal_mask | PB4.universal_mask}
};
const uart_peripheral uart_peripheral_list[] = {
    {UART4, PC11.universal_mask, PC10.universal_mask},
    {UART5, PD2.universal_mask, PC12.universal_mask},
    {USART1, PC5.universal_mask | PA10.universal_mask | PB7.universal_mask, PC4.universal_mask | PA9.universal_mask | PB6.universal_mask},
    {USART2, PA3.universal_mask | PA15.universal_mask | PB4.universal_mask, PA2.universal_mask | PA14.universal_mask | PB3.universal_mask},
    {USART3, PB11.universal_mask | PC11.universal_mask, PB10.universal_mask | PC10.universal_mask | PB9.universal_mask}
};

#endif /*PERIPHERAL_MAP_H*/