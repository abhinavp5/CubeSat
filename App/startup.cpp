// Entry point. Replaces CubeMX's main.c (excluded in CMakeLists.txt) so the
// startup sequence is ours: MCU setup, then the scheduler runs app_main().
#include "DebugUart.h"
#include "cmsis_os.h"

extern "C" {
void startup_init(void);     // Platform/STM32G474VET3/Src/startup_init.c
void MX_FREERTOS_Init(void); // Core/Src/app_freertos.c: defaultTask -> app_main()
}

int main(void) {
  startup_init();
  debug_uart_init(); // printf -> ST-LINK COM port (NUCLEO) or PCB USB port
  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();
  while (1) {
  }
}
