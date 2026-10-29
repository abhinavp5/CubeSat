cmake_minimum_required(VERSION 3.22)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
project(adcs_f446re C ASM)

set(STM32_CUBE_F4_ROOT "$ENV{HOME}/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3" CACHE PATH "STM32CubeF4 firmware package")
if(NOT EXISTS "${STM32_CUBE_F4_ROOT}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c")
  message(FATAL_ERROR "Set STM32_CUBE_F4_ROOT to an installed STM32CubeF4 package")
endif()

set(HAL_DIR "${STM32_CUBE_F4_ROOT}/Drivers/STM32F4xx_HAL_Driver")
set(CMSIS_DIR "${STM32_CUBE_F4_ROOT}/Drivers/CMSIS")

add_executable(adcs_f446re
  Core/Src/main.c
  Core/Src/adcs_frame.c
  startup_stm32f446xx.s
  "${CMSIS_DIR}/Device/ST/STM32F4xx/Source/Templates/system_stm32f4xx.c"
  "${HAL_DIR}/Src/stm32f4xx_hal.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_cortex.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_dma.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_gpio.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_rcc.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_rcc_ex.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_spi.c"
  "${HAL_DIR}/Src/stm32f4xx_hal_uart.c"
)
target_include_directories(adcs_f446re PRIVATE
  Core/Inc
  "${HAL_DIR}/Inc"
  "${CMSIS_DIR}/Include"
  "${CMSIS_DIR}/Device/ST/STM32F4xx/Include"
)
target_compile_definitions(adcs_f446re PRIVATE STM32F446xx USE_HAL_DRIVER)
target_compile_options(adcs_f446re PRIVATE -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections -Wall -Wextra)
target_link_options(adcs_f446re PRIVATE -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F446xx_FLASH.ld --specs=nano.specs -Wl,--gc-sections -Wl,-Map=adcs_f446re.map)
target_link_libraries(adcs_f446re PRIVATE m)
