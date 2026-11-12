
#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cstdio>
#include <cstring>

namespace {

SPI_HandleTypeDef hspi2_test = {};

/*
 * Test 5: CM4 to STM32 SPI2 Communication
 *
 * CM4:   SPI0 Master
 * STM32: SPI2 Slave (NUCLEO-G474RE)
 *
 * NUCLEO SPI2 pins (CN10 Morpho header):
 *   PB13 - SCK  (CN10 pin 30)
 *   PB14 - MISO (CN10 pin 28)
 *   PB15 - MOSI (CN10 pin 26)
 *   PB12 - NSS  (CN10 pin 16)
 *
 * SPI Mode 0, 8-bit data, MSB first.
 *
 * CM4 transmits "CM4HELLO".
 * STM32 transmits "STM32OK!" during the same transfer.
 *
 * ST-LINK serial is used for debugging only.
 */

void spi2TestTask(void *) {

    // Enable the SPI2 peripheral and GPIOB clock.
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {};

    // Configure PB13 (SCK), PB14 (MISO), and PB15 (MOSI).
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    // Configure PB12 as the hardware NSS input.
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    // Configure SPI2 as an 8-bit slave using Mode 0.
    hspi2_test.Instance = SPI2;
    hspi2_test.Init.Mode = SPI_MODE_SLAVE;
    hspi2_test.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2_test.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2_test.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2_test.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2_test.Init.NSS = SPI_NSS_HARD_INPUT;
    hspi2_test.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi2_test.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2_test.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2_test.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2_test.Init.CRCPolynomial = 7;
    hspi2_test.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi2_test.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

    // Initialize SPI2 hardware.
    if (HAL_SPI_Init(&hspi2_test) != HAL_OK) {
        printf("SPI2 initialization FAILED\r\n");
        vTaskDelete(nullptr);
        return;
    }

    printf("SPI2 slave initialized successfully\r\n");
    printf("Waiting for CM4 data...\r\n");

    // Known response transmitted by the STM32.
    uint8_t tx[8] = {
        'S', 'T', 'M', '3', '2', 'O', 'K', '!'
    };

    // Expected message from the CM4.
    const uint8_t expected[8] = {
        'C', 'M', '4', 'H', 'E', 'L', 'L', 'O'
    };

    uint8_t rx[8] = {};

    while (1) {

        // Clear the receive buffer before each attempt.
        memset(rx, 0, sizeof(rx));

        // Receive and transmit eight bytes simultaneously.
        HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
            &hspi2_test,
            tx,
            rx,
            sizeof(rx),
            HAL_MAX_DELAY
        );

        if (status == HAL_OK) {

            // Verify that the CM4 sent the expected message.
            if (memcmp(rx, expected, sizeof(rx)) == 0) {
                printf("PASS: Received CM4HELLO\r\n");
            } else {
                printf("FAIL: Unexpected SPI message\r\n");

                // Print received bytes for debugging.
                for (unsigned i = 0; i < sizeof(rx); i++) {
                    printf("%02X ", rx[i]);
                }

                printf("\r\n");
            }

        } else if (status == HAL_ERROR) {

            // Report SPI hardware errors.
            printf("SPI2 error: 0x%08lX\r\n",
                (unsigned long)HAL_SPI_GetError(&hspi2_test));
        }

        // Timeouts are possible while the CM4 is idle.
        // Yield before preparing the next transfer.
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

} // namespace

/*
 * Creates the SPI2 communication test task.
 * Called from app_main() when GIMBAL_TEST_NUMBER == 5.
 */
void createSpi2SmokeTestTask() {

    BaseType_t result = xTaskCreate(
        spi2TestTask,
        "SPI2 Test",
        768,
        nullptr,
        tskIDLE_PRIORITY + 1,
        nullptr
    );

    if (result != pdPASS) {
        printf("Failed to create SPI2 test task\r\n");
    }
}
