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
//
// Serial terminal: the ST-LINK virtual COM port, 115200 baud. Type h + Enter
// for the commands of the current test.
#define GIMBAL_TEST_NUMBER 4

#endif /* TEST_CONFIG_H */
