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
//   0  Flight: ADCS attitude -> gimbal targets -> both axes
//   1  Test 1: LED blink. LD2 (PA5) toggles every 500 ms, nothing else
//   2  Test 2: encoders only. Prints both angles over serial, blinks LED
//   3  Test 3: open loop. Spins at 1 rev/s on boot; `v`/`s` change it
//   4  Test 4: closed loop. Moves each axis to an angle you type
//   5  Test 5: sweep. Motor X swings 0 <-> 180 deg on its own, no serial
//              needed; the LED shows status (see GimbalTestTasks.cpp)
//   6  Test 6: ADCS SPI slave only. Takes frames the master clocks, prints 1 Hz
//   7  Test 7: cube reaction. ADCS roll/pitch drive the motors open loop
//              (no encoders), +/-45 deg
//   8  Test 8: cube reaction, closed loop. ADCS roll/pitch drive the motors
//              closed loop (with encoders), +/-45 deg. Not written yet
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
#define NUCLEO 1
#define PCB 2
#define TEST_MODE PCB

#endif /* TEST_CONFIG_H */
