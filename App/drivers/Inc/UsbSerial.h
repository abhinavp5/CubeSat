#ifndef USB_SERIAL_H
#define USB_SERIAL_H

#include "FreeRTOS.h"
#include "queue.h"

// USB CDC virtual COM port on the PCB's own USB connector (PA11/PA12), via
// TinyUSB. The PC sees /dev/tty.usbmodem*; the baud setting is ignored.
// DebugUart.cpp uses this for printf and the console when TEST_MODE == PCB.

// Call once from main(), after startup_init() (MX_USB_PCD_Init selects the
// HSI48 clock and enables the USB peripheral) and before the scheduler starts.
// Received characters are pushed into rx_queue (char items).
bool usb_serial_init(QueueHandle_t rx_queue);

// Sends len bytes as-is. Dropped if no terminal has the port open. Gives up
// after ~50 ms if the PC stops reading, so a caller never hangs on USB.
void usb_serial_write(const char *buf, int len);

// Waits until a terminal opens the port, up to timeout ticks.
bool usb_serial_wait_connected(TickType_t timeout);

#endif /* USB_SERIAL_H */
