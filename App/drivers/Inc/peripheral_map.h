#ifndef PERIPHERAL_MAP_H
#define PERIPHERAL_MAP_H

#include "pindef.h"
#include "stm32g474xx.h"

// Main Connectivity Peripherals
struct i2c_peripheral
{
    Pin * SDA;
};

struct spi_peripheral
{
    Pin *pin;
};

struct can_peripheral
{
    Pin *pin;
};

struct adc_peripheral
{
    Pin *pin;
};

struct uart_peripheral
{
    Pin *pin;
};

// Functions to keep track of the valid pins
const i2c_peripheral[] i2c_peripheral_list = {

}

#endif /*PERIPHERAL_MAP_H*/