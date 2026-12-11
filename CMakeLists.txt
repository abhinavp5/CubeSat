cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# C++ compiler settings
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME CubeSatScience)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# adding Eigen library
find_package(Eigen3 NO_MODULE)

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Startup is ours (Rivanna3S pattern): main() is App/startup.cpp and I2C/SPI
# are set up at runtime by the imported CubeMX code in Platform/STM32G474VET3,
# so drop CubeMX's main.c / i2c.c / spi.c / tim.c / fdcan.c. Filtering survives CubeMX
# regeneration.
get_target_property(PROJECT_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
list(FILTER PROJECT_SOURCES EXCLUDE REGEX "Core/Src/(main|i2c|spi|tim|fdcan)\\.c$")
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SOURCES "${PROJECT_SOURCES}")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Platform/STM32G474VET3/Src/startup_init.c
    Platform/STM32G474VET3/Src/i2c.c
    Platform/STM32G474VET3/Src/spi.c
    Platform/STM32G474VET3/Src/tim.c
    Platform/STM32G474VET3/Src/fdcan.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Platform/STM32G474VET3/Inc)

# I2C is configured by App/drivers (I2cDriver::init), not CubeMX. Once I2C is
# disabled in the .ioc, CubeMX stops compiling the HAL I2C module; add it back
# so the driver keeps building.
get_target_property(STM32_DRIVERS_SOURCES STM32_Drivers SOURCES)
if(NOT STM32_DRIVERS_SOURCES MATCHES "stm32g4xx_hal_i2c\\.c")
    target_sources(STM32_Drivers PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_i2c.c
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_i2c_ex.c
    )
    target_compile_definitions(stm32cubemx INTERFACE HAL_I2C_MODULE_ENABLED)
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths

)

# Add sources to executable
file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/App/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/App/*.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${APP_SOURCES}
)

# Bench tests live in tests/ and stay out of a flight image. Reconfigure to
# switch: cmake --preset Debug -DGIMBAL_TEST_NUMBER=6
set(GIMBAL_TEST_NUMBER 0 CACHE STRING
    "0 = flight. 1-7, 9-12 = one bench test (list in App/test_config.h)")
if(NOT GIMBAL_TEST_NUMBER MATCHES "^[0-9]+$")
    message(FATAL_ERROR
        "GIMBAL_TEST_NUMBER must be an integer, got '${GIMBAL_TEST_NUMBER}'")
endif()
message(STATUS "GIMBAL_TEST_NUMBER: ${GIMBAL_TEST_NUMBER}")

# Which board the image is for; picks the pins in App/board_pins.h
set(TEST_MODE PCB CACHE STRING "PCB or NUCLEO (App/test_config.h)")
if(NOT TEST_MODE MATCHES "^(PCB|NUCLEO)$")
    message(FATAL_ERROR "TEST_MODE must be PCB or NUCLEO, got '${TEST_MODE}'")
endif()
message(STATUS "TEST_MODE: ${TEST_MODE}")
if(NOT GIMBAL_TEST_NUMBER EQUAL 0)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/bench_tests.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/GimbalTestTasks.cpp
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE tests)
    if(GIMBAL_TEST_NUMBER EQUAL 11)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/ImageTransferTest/Spi2TestRev.cpp)
    endif()
endif()

# TinyUSB (git submodule): device stack + CDC class + STM32 FS driver only.
# Config lives in App/drivers/Inc/tusb_config.h.
set(TINYUSB_SRC ${CMAKE_CURRENT_SOURCE_DIR}/third_party/tinyusb/src)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${TINYUSB_SRC}/tusb.c
    ${TINYUSB_SRC}/common/tusb_fifo.c
    ${TINYUSB_SRC}/device/usbd.c
    ${TINYUSB_SRC}/device/usbd_control.c
    ${TINYUSB_SRC}/class/cdc/cdc_device.c
    ${TINYUSB_SRC}/portable/st/stm32_fsdev/dcd_stm32_fsdev.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${TINYUSB_SRC})

# littlefs (git submodule) on the W25Q128, glue in App/drivers/Src/FlashFs.cpp.
# The defines change struct lfs_config, so they apply to the whole target.
set(LITTLEFS_SRC ${CMAKE_CURRENT_SOURCE_DIR}/third_party/littlefs)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${LITTLEFS_SRC}/lfs.c
    ${LITTLEFS_SRC}/lfs_util.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${LITTLEFS_SRC})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    LFS_NO_MALLOC
    LFS_THREADSAFE
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App/drivers/Inc
    App/tasks/Inc
    Core/Inc
    App
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    GIMBAL_TEST_NUMBER=${GIMBAL_TEST_NUMBER}
    TEST_MODE=${TEST_MODE}
)

#disable exceptions and RTTI for C++, ad 
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
)


# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    $<TARGET_NAME_IF_EXISTS:Eigen3::Eigen>
    # Add user defined libraries
)
