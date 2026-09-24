#ifndef PINDEF_H
#define PINDEF_H

#include "stm32g474xx.h"
#include <cstdint>

// One bit per physical package pin (bit = physical pin number - 1).
// This numbering matches the LQFP64 package (STM32G474RETx).

struct Pin
{
    GPIO_TypeDef *block;  // ex. GPIOA, GPIOB
    uint16_t block_mask;  // GPIO_PIN_x, needs 16 bits for pins 8-15
    uint64_t global_mask; // needs 64 bits for physical pins up to 64
};

// All Pins on the board Ordered by physical pins

#define NC (Pin{nullptr, 0, 0})

#define PC13 (Pin{GPIOC, 1U << 13, 1ULL << 1})
#define PC14 (Pin{GPIOC, 1U << 14, 1ULL << 2}) // LSE (OSC32_IN)
#define PC15 (Pin{GPIOC, 1U << 15, 1ULL << 3}) // LSE (OSC32_OUT)
#define PF0 (Pin{GPIOF, 1U << 0, 1ULL << 4})   // HSE (OSC_IN)
#define PF1 (Pin{GPIOF, 1U << 1, 1ULL << 5})   // HSE (OSC_OUT)

#define PC0 (Pin{GPIOC, 1U << 0, 1ULL << 7})
#define PC1 (Pin{GPIOC, 1U << 1, 1ULL << 8})
#define PC2 (Pin{GPIOC, 1U << 2, 1ULL << 9})
#define PC3 (Pin{GPIOC, 1U << 3, 1ULL << 10})

#define PA0 (Pin{GPIOA, 1U << 0, 1ULL << 11})
#define PA1 (Pin{GPIOA, 1U << 1, 1ULL << 12})
#define PA2 (Pin{GPIOA, 1U << 2, 1ULL << 13})
#define PA3 (Pin{GPIOA, 1U << 3, 1ULL << 16})
#define PA4 (Pin{GPIOA, 1U << 4, 1ULL << 17})
#define PA5 (Pin{GPIOA, 1U << 5, 1ULL << 18})
#define PA6 (Pin{GPIOA, 1U << 6, 1ULL << 19})
#define PA7 (Pin{GPIOA, 1U << 7, 1ULL << 20})

#define PC4 (Pin{GPIOC, 1U << 4, 1ULL << 21})
#define PC5 (Pin{GPIOC, 1U << 5, 1ULL << 22})

#define PB0 (Pin{GPIOB, 1U << 0, 1ULL << 23})
#define PB1 (Pin{GPIOB, 1U << 1, 1ULL << 24})
#define PB2 (Pin{GPIOB, 1U << 2, 1ULL << 25})

#define PB10 (Pin{GPIOB, 1U << 10, 1ULL << 29})
#define PB11 (Pin{GPIOB, 1U << 11, 1ULL << 32})
#define PB12 (Pin{GPIOB, 1U << 12, 1ULL << 33})
#define PB13 (Pin{GPIOB, 1U << 13, 1ULL << 34})
#define PB14 (Pin{GPIOB, 1U << 14, 1ULL << 35})
#define PB15 (Pin{GPIOB, 1U << 15, 1ULL << 36})

#define PC6 (Pin{GPIOC, 1U << 6, 1ULL << 37})
#define PC7 (Pin{GPIOC, 1U << 7, 1ULL << 38})
#define PC8 (Pin{GPIOC, 1U << 8, 1ULL << 39})
#define PC9 (Pin{GPIOC, 1U << 9, 1ULL << 40})

#define PA8 (Pin{GPIOA, 1U << 8, 1ULL << 41})
#define PA9 (Pin{GPIOA, 1U << 9, 1ULL << 42})
#define PA10 (Pin{GPIOA, 1U << 10, 1ULL << 43})
#define PA11 (Pin{GPIOA, 1U << 11, 1ULL << 44})
#define PA12 (Pin{GPIOA, 1U << 12, 1ULL << 45})

#define PA13 (Pin{GPIOA, 1U << 13, 1ULL << 48}) // SWDIO
#define PA14 (Pin{GPIOA, 1U << 14, 1ULL << 49}) // SWCLK
#define PA15 (Pin{GPIOA, 1U << 15, 1ULL << 50})

#define PC10 (Pin{GPIOC, 1U << 10, 1ULL << 51})
#define PC11 (Pin{GPIOC, 1U << 11, 1ULL << 52})
#define PC12 (Pin{GPIOC, 1U << 12, 1ULL << 53})

#define PD2 (Pin{GPIOD, 1U << 2, 1ULL << 54})

#define PB3 (Pin{GPIOB, 1U << 3, 1ULL << 55})
#define PB4 (Pin{GPIOB, 1U << 4, 1ULL << 56})
#define PB5 (Pin{GPIOB, 1U << 5, 1ULL << 57})
#define PB6 (Pin{GPIOB, 1U << 6, 1ULL << 58})
#define PB7 (Pin{GPIOB, 1U << 7, 1ULL << 59})
#define PB8 (Pin{GPIOB, 1U << 8, 1ULL << 60}) // shared with BOOT0
#define PB9 (Pin{GPIOB, 1U << 9, 1ULL << 61})

#endif /*PINDEF_H*/