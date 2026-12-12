#ifndef BOARD_PINS_H
#define BOARD_PINS_H

// Gimbal pins for each board. TEST_MODE (test_config.h) picks the set; every
// test and the flight code take their pins from here.

#include "pindef.h"
#include "test_config.h"

#if TEST_MODE == PCB
// From the CubeSat Science PCB schematic (STM32G474VET3).
//   J3 MotorDriver1: TIM1_CH1-3 = PC0/PC1/PC2, MD1 EN
//   J5 MotorDriver2: TIM2_CH1-3 = PA0/PA1/PA2, MD2 EN
//   J6 MotorEncoder1: I2C1 SDA/SCL = PB7/PA15 (pin 3 = GPIO_PD4, unused)
//   J7 MotorEncoder2: I2C2 SDA/SCL = PA8/PC4 (pin 3 = GPIO_PD5, unused)
//   INA226s share I2C3 SDA/SCL = PC9/PC8. U1 motor 1 addr 0x40 alert PD8,
//   U10 motor 2 addr 0x44 alert PD9, U13 CM4 5V addr 0x45 alert PD9.
//   D1 LED on PE10 (high = on)
// TODO: MD1 EN / MD2 EN MCU pins aren't on the MCU sheet. Until they are set,
// enable is NC, so the driver must have EN pulled up to turn on.
#define MOTOR_X_EN NC
#define MOTOR_X_U PC0
#define MOTOR_X_V PC1
#define MOTOR_X_W PC2
#define MOTOR_Y_EN NC
#define MOTOR_Y_U PA0
#define MOTOR_Y_V PA1
#define MOTOR_Y_W PA2
#define ENCODER_X_SDA PB7
#define ENCODER_X_SCL PA15
#define ENCODER_Y_SDA PA8
#define ENCODER_Y_SCL PC4
#define INA226_SDA PC9
#define INA226_SCL PC8
#define STATUS_LED PE10
// W25Q128 SPI NOR flash on SPI1 (all AF5). PA4 is SPI1_NSS, driven as a GPIO.
#define FLASH_MISO PB4
#define FLASH_MOSI PB5
#define FLASH_SCK PA5
#define FLASH_CS PA4
// Pentacube ADCS board is the SPI master, we are the slave (SPI4, all AF5).
// It only sends, so MISO is not wired; SPI needs the pin to pick the
// peripheral.
#define ADCS_MISO PE5
#define ADCS_MOSI PE6
#define ADCS_SCK PE2
#define ADCS_CS PE3

// CM4 is the SPI master, we are the slave (SPI2). PD15 NSS is AF6.
#define CM4_MISO PB14
#define CM4_MOSI PB15
#define CM4_SCK PF9
#define CM4_CS PD15

#else
// NUCLEO-G474RE bench setup.
//   Motor X: TIM1 CH1-3, EN tied to 3V3
//   Motor Y: TIM2 CH1-3. PB10, not PA2: PA2 is the debug UART (printf)
//   Encoder X on I2C3, encoder Y on I2C4. The INA226 shares I2C3 with
//   encoder X, so test 9 can't run alongside the encoders.
//   LED: LD2 on PA5
#define MOTOR_X_EN NC
#define MOTOR_X_U PC0
#define MOTOR_X_V PC1
#define MOTOR_X_W PC2
#define MOTOR_Y_EN NC
#define MOTOR_Y_U PA0
#define MOTOR_Y_V PA1
#define MOTOR_Y_W PB10
#define ENCODER_X_SDA PC9
#define ENCODER_X_SCL PC8
#define ENCODER_Y_SDA PC7
#define ENCODER_Y_SCL PC6
#define INA226_SDA PC9
#define INA226_SCL PC8
#define STATUS_LED PA5
// Same as the PCB. PA5 is also LD2, so the LED can't be used with the flash.
#define FLASH_MISO PB4
#define FLASH_MOSI PB5
#define FLASH_SCK PA5
#define FLASH_CS PA4
// ADCS on SPI1 (the LQFP64 has no SPI4). Shares PA4/PA5 with the flash, so the
// two can't share a Nucleo build. MISO is not wired, same as the PCB.
#define ADCS_MISO PA6
#define ADCS_MOSI PA7
#define ADCS_SCK PA5
#define ADCS_CS PA4
// CM4 on SPI2. The LQFP64 has no PF9/PD15; PB12 NSS is AF5 like SCK.
#define CM4_MISO PB14
#define CM4_MOSI PB15
#define CM4_SCK PB13
#define CM4_CS PB12
#endif

#endif /* BOARD_PINS_H */
