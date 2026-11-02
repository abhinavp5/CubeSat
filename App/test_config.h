#ifndef TEST_CONFIG_H
#define TEST_CONFIG_H

// Which test to build. Change the number, rebuild, flash.

//
//   0  Flight: ADCS attitude -> gimbal targets -> both axes
//   1  Test 1: encoders only. Prints both angles over serial, blinks LED
//   2  Test 2: open loop. Spins the motors at a speed you type
//   3  Test 3: closed loop. Moves each axis to an angle you type
//   4  Test 4: sweep. Motor X swings 0 <-> 180 deg on its own, no serial
//              needed; the LED shows status (see GimbalTestTasks.cpp)
//   5  Test 5: ADCS SPI only. Polls the F446 bridge, prints 1 Hz over serial
//   6  Test 6: cube reaction. ADCS roll/pitch drive the motors open loop
//              (no encoders), +/-45 deg
//
//   7  Test 7: cube reaction, closed loop. ADCS roll/pitch drive the motors closed loop
//              (with encoders), +/-45 deg
// Serial terminal: the ST-LINK virtual COM port, 115200 baud. Type h + Enter
// for the commands of the current test.
#define GIMBAL_TEST_NUMBER 6

#endif /* TEST_CONFIG_H */
