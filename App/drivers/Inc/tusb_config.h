#ifndef TUSB_CONFIG_H
#define TUSB_CONFIG_H

// TinyUSB settings: one USB CDC serial port (device only), FreeRTOS.
// Used by UsbSerial.cpp when TEST_MODE == PCB.

#define CFG_TUSB_MCU OPT_MCU_STM32G4
#define CFG_TUSB_OS OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG 0
#define CFG_TUSB_MEM_ALIGN __attribute__((aligned(4)))

#define CFG_TUD_ENABLED 1
#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC 1
#define CFG_TUD_CDC_RX_BUFSIZE 512
#define CFG_TUD_CDC_TX_BUFSIZE 2048
#define CFG_TUD_CDC_EP_BUFSIZE 64

#endif /* TUSB_CONFIG_H */
