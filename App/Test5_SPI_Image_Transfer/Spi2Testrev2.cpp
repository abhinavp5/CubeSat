
#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cstdio>
#include <cstring>

namespace {

// UART is only used for visual confirmation. 
// Used to send the received image bytes from STM32 to the PC for reconstruction. 
// Once testing phase is complete and successful, change this var to false. This won't affect the spi comms between the CM4 and STM32
constexpr bool SEND_UART_IMAGE = true;
// Size/ Number of bytes received in each SPI transfer. 
constexpr uint32_t CHUNK_SIZE = 512;
// Maximum image size allowed for this test (12 MB).
constexpr uint32_t MAX_IMAGE_SIZE = 12000000; 
// Handles for configuring SPI2
SPI_HandleTypeDef spi2 = {};

// Buffers used to send and receive 512 bytes during each SPI transfer.
uint8_t spi_rx[CHUNK_SIZE] = {}; // Stores the bytes recieved from CM4.
uint8_t spi_tx[CHUNK_SIZE] = {}; // Stores the bytes transmitted from STM32 while SPI recieves data. 


// Using little-endian byte order
 // Read four bytes and combine them into one 32-bit number. Used between CM4 -> STM32.
 uint32_t read_u32(const uint8_t *bytes) {
    return uint32_t(bytes[0]) |
           (uint32_t(bytes[1]) << 8) |
           (uint32_t(bytes[2]) << 16) |
           (uint32_t(bytes[3]) << 24);
}

// Split a 32-bit number into four bytes. Used between the STM32 -> my laptop for uart.
void write_u32(uint8_t *bytes, uint32_t number) {
    bytes[0] = uint8_t(number);
    bytes[1] = uint8_t(number >> 8);
    bytes[2] = uint8_t(number >> 16);
    bytes[3] = uint8_t(number >> 24);
}


// CRC32 algorithm is a digital fingerprint checker basically. The CM4 will also use this, it will calculate a CRC32 (fingerprint) of the image bytes before transmitting.
// The STM32 will calculate it as well when it recieves the bytes. If both CRC32 match, the image transmitted correctly without any corruption. 
// crc (Current crc32 calculation) gets updated every 512-bytes as chunks arrive in the STM32.
uint32_t crc32_update(uint32_t crc, const uint8_t *bytes, uint32_t size) {
    for (uint32_t i = 0; i < size; i++) {
        crc ^= bytes[i];

        for (int bit = 0; bit < 8; bit++) { // core logic of the algorithm
            if (crc & 1U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}


// Initialize SPI2 as a slave so the STM32 can receive images from the CM4. 
// CM4 is the master bcz it generates the processed image data. 
// CM4 does need to verify the STM32 is ready before sending each packet. 
bool init_spi2() {

    // Enable the GPIOB and SPI2 peripheral clocks.
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {};

    // Configure PB13 (SCK), PB14 (MOSI), and PB15 (MISO) for SPI2 communication.
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    // PB12 (NSS), controlled by the CM4 chip-select signal CE0 pin (GPIO8 / pin 24 on 40 pin header) 
    gpio.Pin = GPIO_PIN_12;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    // Configure SPI2 as a slave using Mode 0 and 8-bit data.
    spi2.Instance = SPI2;
    spi2.Init.Mode = SPI_MODE_SLAVE; // follow CM4's SPI clock
    spi2.Init.Direction = SPI_DIRECTION_2LINES; // seperate data lines for tx and rx
    spi2.Init.DataSize = SPI_DATASIZE_8BIT;
    spi2.Init.CLKPolarity = SPI_POLARITY_LOW; 
    spi2.Init.CLKPhase = SPI_PHASE_1EDGE; // data sampled on first clock edge
    spi2.Init.NSS = SPI_NSS_HARD_INPUT; // uses the physical CE0 signal
    spi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; // STM32 is slave so CM4 decides the SPI clock speed but still kept it 
    spi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi2.Init.TIMode = SPI_TIMODE_DISABLE;
    spi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE; // not used bcz its not comptaible with python and this only verifies at the spi lvl, I want the whole image verified.
    spi2.Init.CRCPolynomial = 7;
    spi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    spi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

    // Verify SPI2 initialization.
    return HAL_SPI_Init(&spi2) == HAL_OK;
}

// Send received image bytes from the STM32 to the laptop through UART, return true if successful.
bool send_uart(const uint8_t *bytes, uint16_t size) {

    for (uint16_t i = 0; i < size; i++) {

        uint32_t start = HAL_GetTick();

        // Wait until the UART transmit register can accept another byte.
        while (!(LPUART1->ISR & USART_ISR_TXE_TXFNF)) {
            if (HAL_GetTick() - start >= 2000U) {
                return false;
            }
        }

        // Send the original JPEG byte without changing its value.
        LPUART1->TDR = bytes[i];
    }

    return true;
}


// Wait until the final UART byte has finished transmitting.
bool finish_uart() {
    uint32_t start = HAL_GetTick();

    while (!(LPUART1->ISR & USART_ISR_TC)) {
        if (HAL_GetTick() - start >= 2000U) {
            return false;
        }
    }

    return true;
}



// Send the image information to the laptop before sending the JPEG bytes.
// The header contains an identifier, image size, and expected CRC32.
bool start_pc_image(uint32_t image_size, uint32_t crc) {

    // 12-byte header beginning with JPG1.
    uint8_t header[12] = {'J', 'P', 'G', '1'};

    // Store the image size and CRC32 in the remaining eight bytes.
    write_u32(&header[4], image_size);
    write_u32(&header[8], crc);

    // Send the header to my laptop through UART.
    return send_uart(header, sizeof(header));
}


// Main task for receiving the JPEG image from the CM4, SPI for tx and UART for visual verification.
void image_task(void *) {

    // Initialize SPI2 before receiving image data.
    if (!init_spi2()) {
        printf("SPI2 initialization failed\r\n");
        vTaskDelete(nullptr);
        return;
    }

    printf("SPI2 ready for CM4 JPEG\r\n");

    // Continuously wait for an image sent by the CM4.
    while (true) {

        // The CM4 sends a 12-byte header before the entire JPEG data.
        uint8_t header_rx[12] = {};
        uint8_t header_tx[12] = {};

        // Receive the image header through SPI2.
        HAL_StatusTypeDef status = HAL_SPI_TransmitReceive( 
            &spi2,
            header_tx,
            header_rx,
            sizeof(header_rx),
            HAL_MAX_DELAY // Ik this isn't efficient but I was doing very concentrated testing so it didn't concern me to make it efficient. 
        );

        // Confirm that SPI transfer was successful.
        if (status != HAL_OK) {
            HAL_SPI_Abort(&spi2);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Check that the received header begins with IMG1.
        if (memcmp(header_rx, "IMG1", 4) != 0) {
            printf("Unexpected SPI header\r\n");
            continue;
        }

        // Read the total image size and expected CRC32 from the SPI header.
        uint32_t image_size = read_u32(&header_rx[4]);
        uint32_t expected_crc = read_u32(&header_rx[8]);

        // Reject the image if the size is zero or exceeds the test limit.
        if (image_size == 0 || image_size > MAX_IMAGE_SIZE) {
            printf("Invalid image size\r\n");
            continue;
        }

        // Send the image header to my laptop if UART verification is enabled.
        bool uart_ok = true;

        if (SEND_UART_IMAGE) {
            uart_ok = start_pc_image(image_size, expected_crc);
        } 
        // Keep track of # JPEG bytes received from the CM4.
        uint32_t received = 0;
        // Initialize the CRC32 calculation before receiving image data.
        uint32_t crc = 0xFFFFFFFFU;
        // Track whether the SPI transfer completes without errors.
        bool spi_ok = true;
        
        
        // Keep receiving the JPEG in 512-byte chunks until the full image arrives.
        while (received < image_size) {

            // Receive the next chunk from the CM4 through SPI2.
            status = HAL_SPI_TransmitReceive(
                &spi2,
                spi_tx,
                spi_rx,
                CHUNK_SIZE,
                HAL_MAX_DELAY
            );

            // Stop receiving if an SPI error occurs.
            if (status != HAL_OK) {
                spi_ok = false;
                HAL_SPI_Abort(&spi2);
                break;
            }

            // Determine how many bytes in this chunk belong to the image.
            uint32_t valid = image_size - received;

            // Limit each chunk to 512 bytes.
            if (valid > CHUNK_SIZE) {
                valid = CHUNK_SIZE;
            }

            // Update CRC32 using only the valid image bytes.
            crc = crc32_update(crc, spi_rx, valid);

            // Forward the received bytes to the PC for reconstruction.
            if (SEND_UART_IMAGE && uart_ok) {
                uart_ok = send_uart(spi_rx, uint16_t(valid));
            }

            // Update the number of image bytes received so far.
            received += valid;
        }

        // Finalize the CRC32 calculation from the received JPEG.
        uint32_t actual_crc = ~crc;

        // Check that SPI succeeded, all bytes arrived, and CRC32 matches.
        bool passed = spi_ok && received == image_size &&
                      actual_crc == expected_crc;

        // Send the verification result back to the CM4 through SPI.
        if (spi_ok) {

            // Eight-byte response: PASS/FAIL followed by the calculated CRC32.
            uint8_t result_tx[8] = {};
            uint8_t result_rx[8] = {};

            // Store the transfer result in the first four bytes.
            memcpy(result_tx, passed ? "PASS" : "FAIL", 4);
            // Store the calculated CRC32 in the remaining four bytes.
            write_u32(&result_tx[4], actual_crc);

            // Wait for the CM4 to clock the response out of the STM32.
            status = HAL_SPI_TransmitReceive(
                &spi2,
                result_tx,
                result_rx,
                sizeof(result_rx),
                HAL_MAX_DELAY
            );

            // Check whether the response was transmitted successfully.
            if (status != HAL_OK) {
                HAL_SPI_Abort(&spi2);
                spi_ok = false;
            }
        }

        // Wait for the final UART byte before printing debug results.
        if (SEND_UART_IMAGE) {
            bool finished = finish_uart();
            uart_ok = uart_ok && finished;
        }

        // Print the final SPI result. 
        if (passed && spi_ok) {
            printf("SPI JPEG PASS: %lu bytes CRC32=%08lX\r\n",
                   (unsigned long)received,
                   (unsigned long)actual_crc);
        } else {
            printf("SPI JPEG FAIL: %lu bytes CRC32=%08lX expected=%08lX\r\n",
                   (unsigned long)received,
                   (unsigned long)actual_crc,
                   (unsigned long)expected_crc);
        }

        // Alert if UART forwarding failed during image reconstruction.
        if (SEND_UART_IMAGE && !uart_ok) {
            printf("UART forwarding failed: PC image is incomplete\r\n");
        }

        // Allow other FreeRTOS tasks to run before the next image.
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

} // namespace


// Create the SPI2 image-reception task when Test 5 is selected.
void createSpi2ImageTestTask() {

    // Start the task responsible for receiving and verifying JPEG images.
    if (xTaskCreate(
            image_task,
            "SPI2 image",
            1024,
            nullptr,
            tskIDLE_PRIORITY + 1,
            nullptr
        ) != pdPASS) {

        printf("Could not create SPI2 task\r\n");
    }
}
