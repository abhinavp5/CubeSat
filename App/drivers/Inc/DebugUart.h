#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#include "FreeRTOS.h"

// Routes printf to LPUART1 TX on PA2 (115200 8N1), which the NUCLEO-G474RE's
// ST-LINK exposes as a USB virtual COM port. Call once from main(), before
// the scheduler starts. Returns false if PA2 is already claimed.
//
// Also receives on PA3 (LPUART1 RX, the same virtual COM port) so a serial
// terminal can send commands. If PA3 is taken, receiving is just disabled.
bool debug_uart_init();

// Get one received character. Waits up to `timeout` ticks; false if none.
// Call from a task, not an interrupt.
bool debug_uart_getc(char &c, TickType_t timeout);

#endif /* DEBUG_UART_H */



/*
#ifndef DEBUG_UART_H
#define DEBUG_UART_H

// Routes printf to LPUART1 TX on PA2 (115200 8N1), which the NUCLEO-G474RE's
// ST-LINK exposes as a USB virtual COM port. Call once from app_main(), before
// creating tasks. Returns false if PA2 is already claimed.
bool debug_uart_init();

#endif /* DEBUG_UART_H */

*/
