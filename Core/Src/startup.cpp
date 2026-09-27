// Entry point. Replaces CubeMX's main.c (excluded in CMakeLists.txt) so the
// startup sequence is ours: MCU setup, then the scheduler runs app_main().
#include "cmsis_os.h"

extern "C" {
void startup_init(void);     // Drivers/STM32G474VET3_Setup/Src/startup_init.c
void MX_FREERTOS_Init(void); // Core/Src/app_freertos.c: defaultTask -> app_main()
}

int main(void) {
  startup_init();
  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();
  while (1) {
  }
}
