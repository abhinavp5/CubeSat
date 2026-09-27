#ifndef DEBUG_UART_H
#define DEBUG_UART_H

// Routes printf to LPUART1 TX on PA2 (115200 8N1), which the NUCLEO-G474RE's
// ST-LINK exposes as a USB virtual COM port. Call once from app_main(), before
// creating tasks. Returns false if PA2 is already claimed.
bool debug_uart_init();

#endif /* DEBUG_UART_H */
