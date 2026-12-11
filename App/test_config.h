#ifndef TEST_CONFIG_H
#define TEST_CONFIG_H

// Which bench test to build. Pass it at configure time, then build and flash:
//
//   cmake --preset Debug -DGIMBAL_TEST_NUMBER=6
//   cmake --build --preset Debug
//
// 0 (the default) is flight and does not link tests/. The bodies are
// tests/bench_tests.cpp.
//
//   0  Flight: gimbal follows the ADCS; camera, flash, CAN, housekeeping
//   1  Test 1: LED blink. LD2 (PA5) toggles every 500 ms, nothing else
//   2  Test 2: encoders only. Prints both angles over serial, blinks LED
//   3  Test 3: open loop, motor X. Spins at 1 rev/s on boot; `v`/`s` change it
//   4  Test 4: 1-axis gimbal, closed loop. Moves to an angle you type. Setup
//              mode (kSetupMode in GimbalControlTask.cpp) runs here too
//   5  Test 5: sweep. Motor X swings 0 <-> 180 deg on its own; prints
//              progress, the LED shows status (see GimbalTestTasks.cpp)
//   6  Test 6: ADCS SPI slave only. Takes frames the master clocks, prints 1 Hz
//   7  Test 7: 1-axis gimbal following the ADCS, as in flight
//   9  Test 9: INA226 power monitor on I2C3, prints V/I/P at 1 Hz
//  10  Test 10: W25Q128 flash + littlefs console on SPI1 (list, write, dump,
//              delete, wipe). Pull files to the PC with tools/flash_dump.py
//  11  Test 11: SPI2 JPEG from the CM4 (STM32 slave). On NUCLEO the image is
//              also forwarded on the ST-LINK UART for tests/recieve_uart32_binary.py
//  12  Test 12: CM4 JPEGs over SPI2 saved to flash as imgNNNN.jpg (flight
//              camera + flash tasks). Send with CM4SpiImageCode.py; list and
//              pull the files with test 10
// Serial terminal: the ST-LINK virtual COM port, 115200 baud. Type h + Enter
// for the commands of the current test.

// Which board the build is for. NUCLEO: printf and the console use the
// ST-LINK virtual COM port (LPUART1). PCB: they use the board's own USB port
// (USB CDC, shows up as /dev/tty.usbmodem*).
// PCB unless the build says otherwise: compile.py --nucleo, or
// cmake --preset Debug -DTEST_MODE=NUCLEO
#define NUCLEO 1
#define PCB 2
#ifndef TEST_MODE
#define TEST_MODE PCB
#endif

#endif /* TEST_CONFIG_H */
