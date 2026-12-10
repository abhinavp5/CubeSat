# Gimbal tests

One firmware image runs one test. The list of numbers is in `App/test_config.h`. A plain configure is flight (`GIMBAL_TEST_NUMBER` defaults to 0) and does not link `tests/`. To build a bench image, pass the number at configure time and flash that build:

```
cmake --preset Debug -DGIMBAL_TEST_NUMBER=6
cmake --build --preset Debug
```

Serial is the ST-LINK virtual COM port at **115200 baud**. On tests 2–4, type `h` then Enter for that test's commands.

### Debug output: NUCLEO vs PCB

`TEST_MODE` in `App/test_config.h` picks where `printf` and the console go. Every test uses the same path (`DebugUart.cpp`), so no test needs changes.

- `NUCLEO`: LPUART1 on PA2/PA3, out through the ST-LINK virtual COM port at 115200 baud.
- `PCB`: the board's own USB connector (USB CDC via TinyUSB, `UsbSerial.cpp`). It shows up as `/dev/tty.usbmodem*`; the baud setting doesn't matter, and `python3 monitor.py` finds it. `app_main` waits up to 5 s for a terminal to open the port so the init lines aren't lost. Output while no terminal is open is dropped; open one later and type `h` to reprint help.

`app_main()` runs once from `StartDefaultTask` after the FreeRTOS scheduler is already running. The default task has a higher priority than the tasks it creates, so those tasks start only after `app_main()` returns. When `GIMBAL_TEST_NUMBER` is not 0 it calls `run_bench_test()` in `tests/bench_tests.cpp`. Tests 1, 6, 7, and 9 never return: they sit in a `for (;;)` loop in the default task.

## Hardware the tests share

Pins live in `App/board_pins.h`; `TEST_MODE` in `App/test_config.h` picks the NUCLEO or PCB set.

| | NUCLEO (`TEST_MODE NUCLEO`) | PCB (`TEST_MODE PCB`) | Notes |
| --- | --- | --- | --- |
| Motor X (J3) | PC0 / PC1 / PC2 (TIM1 CH1–3), EN `NC` | PC0 / PC1 / PC2 (TIM1 CH1–3), EN `NC` for now | PCB EN is net `MD1 EN`; MCU pin still to be confirmed |
| Motor Y (J5) | PA0 / PA1 / PB10 (TIM2 CH1–3), EN `NC` | PA0 / PA1 / PA2 (TIM2 CH1–3), EN `NC` for now | NUCLEO uses PB10 because PA2 is the ST-LINK UART. PCB EN is net `MD2 EN` |
| Encoder X (J6) | SDA/SCL = PC9 / PC8 (I2C3) | SDA/SCL = PB7 / PA15 (I2C1) | AS5600 |
| Encoder Y (J7) | SDA/SCL = PC7 / PC6 (I2C4) | SDA/SCL = PA8 / PC4 (I2C2) | AS5600 |
| INA226 (U1, motor 1) | SDA/SCL = PC9 / PC8 (I2C3) | SDA/SCL = PC9 / PC8 (I2C3), alert PD8 | Address 0x40, 0.02 ohm shunt. On the NUCLEO it shares I2C3 with encoder X |
| ADCS SPI | CS PA4, SCK PA5, MISO PA6, MOSI PA7 | same (not mapped for the PCB yet) | Tests 6 and 7. On the PCB, PA6/PA7 are QuadSPI flash |
| Status LED | PA5 (LD2) | PE10 (D1) | Tests 1, 2, and 5 |

Both motors are 2804s: **7 pole pairs**. One electrical revolution of the magnetic field is `360/7 ≈ 51.4` degrees of shaft motion.

Shared numbers between tasks live in `gimbal::` (`App/tasks/Inc/GimbalShared.h`). Each field is a `std::atomic`, so one task writes and another reads with no lock.

- `target_rad[2]` — mechanical radians, relative to that axis's zero. Axis 0 is X (roll), axis 1 is Y (pitch).
- `mode_request[2]` — console asks the axis task to change mode. `0xFF` means "no request".
- `zero_request[2]` — console asks the axis task to call the current encoder angle 0.
- `status[2]` — the axis or encoder task writes; the console prints it.

---

## Test 0 — flight

`GIMBAL_TEST_NUMBER` is 0, the configure default. The bench sources in `tests/` are not compiled.

What the code does today: it creates a length-1 ADCS queue and an `Adcs` on PA6/PA7/PA5/PA4, then returns. Every task that would use them is commented out:

- `startGimbalAxes(GimbalAxis::Mode::Correct)` — both closed-loop axis tasks
- `createCanTask()`, `createWriteToFlashTask()`, `createReadFromCameraTask()`
- `createAdcsTask` and `createMotorControllerTask`

The intended flight path, once those lines are uncommented:

1. `AdcsTask` polls the F446 bridge every 10 ms and overwrites the latest `ADCSsample` in the queue.
2. `MotorControllerTask` waits on that queue, turns the quaternion into roll and pitch, and stores `-roll` / `-pitch` in `gimbal::target_rad`. It does not drive the motors.
3. One `GimbalAxisTask` per axis (see [GimbalAxisTask](#gimbalaxistaskcpp) below) reads that target and moves the motor.

Quaternion convention assumed in `MotorControllerTask.cpp`: `quaternion[0]` is `w` (scalar first). Roll and pitch use yaw-pitch-roll (Z-Y-X):

```
roll  = atan2(2(wx + yz), 1 - 2(x² + y²))
pitch = asin(clamp(2(wy - zx), -1, 1))
```

The camera is meant to counter-rotate, so the stored targets are the negatives.

---

## Test 1 — LED blink

`app_main` inits LD2 on PA5 and toggles it every 500 ms from the default task, forever. No serial, no motors, no sensors. If it blinks at 1 Hz, the firmware flashed, the clocks are right, and the FreeRTOS tick is running.

---

## Test 2 — encoders only

`app_main` calls `encoderX().init()` and `encoderY().init()`, inits LD2 on PA5, then starts two `encoderTestTask`s and one console (`test_number = 2`). Motors are not touched.

Each encoder task (`encoderTestTask` in `GimbalTestTasks.cpp`):

1. Calls `Encoder::start()` in a retry loop (1 s between tries). `start()` must run in this task: the encoder notifies the task that started it.
2. Blocks up to 50 ms on `Encoder::read`.
3. On timeout or I2C error, stores `encoder.errors()` into `status[i].i2c_errors` and calls `encoder.restart()`.
4. On a good sample, publishes the raw angle in radians, the 0–4095 count, the AS5600 STATUS byte, magnet-ok, and increments `samples`.
5. Delays 5 ms, so it samples at about 200 Hz. That is slower than the encoder's own frame rate because this test only needs numbers you can read.

The console prints both axes once a second (`next_status` advances by `pdMS_TO_TICKS(1000)`). The help text says "5x per second"; that string is stale. Each print is:

```
X: <deg> deg  raw <0-4095>  magnet yes|NO [(too weak)|(too strong)]  frames <n>  i2c errs <n>  |  Y: ...
```

Magnet flags come from the AS5600 STATUS register: bit 0x20 present, 0x10 too weak, 0x08 too strong. LD2 toggles on every status line. `q` pauses printing. There is no other command: you turn the shafts by hand.

---

## Test 3 — open loop

`app_main` inits both motors, starts `openLoopTestTask`, and starts the console with `test_number = 3`. Encoders are not used.

`openLoopTestTask` enables both motors, then loops at about 1 kHz (`vTaskDelay(1)`):

1. Measures `dt` from the FreeRTOS tick.
2. Reads `ol_velocity` (mechanical rad/s) and `ol_volts` (default 1.0 V, about 0.4 A peak).
3. For each motor, `spinOpenLoop` advances that motor's electrical field angle by `velocity * 7 * dt` and wraps it with `fmodf` into one turn, then calls `setPhaseVoltage(0, volts, angle)`.

`setPhaseVoltage(Ud, Uq, angle)` puts a voltage vector on the three phases. Here `Ud` is 0 and `Uq` is the field strength, so the field just spins. The rotor follows it like a stepper. Nothing checks whether it actually did.

Console commands:

| Command | What it writes |
| --- | --- |
| `v <rad/s>` | `ol_velocity`. `6.28` is one mechanical rev/s. Negative reverses both motors. |
| `u <volts>` | `ol_volts`, clamped to 0 … 2.0 V (about 0.8 A peak). |
| `s` | velocity 0. The field freezes where it is; the motors stay enabled and hold. |
| `q` | pause the 1 Hz status line |
| `h` | reprint help |

Status line: current velocity in rad/s and rev/s, and the voltage.

---

## Test 4 — closed loop

`app_main` calls `startGimbalAxes(GimbalAxis::Mode::Correct)` and the console with `test_number = 4`.

`startGimbalAxes`:

1. Builds one `GimbalAxis` per shaft (motor + encoder).
2. Calls `init()` on both from `app_main`, before any task runs, so two tasks never claim pins or touch clocks at the same time. Failures print `Gimbal X init FAILED` / `Gimbal Y init FAILED`.
3. Creates two `GimbalAxisTask`s, both starting in `Mode::Correct`.

The console does not move the motors. It only writes atomics. The axis task applies them on its next loop. Commands (`x` is selected at startup):

| Command | What it writes |
| --- | --- |
| `x` / `y` | which axis the next command applies to |
| `t <deg>` | `target_rad[axis]`. Degrees above 180 are folded by subtracting 360, so `270` is the same as `-90`. |
| `m <0\|1\|2>` | `mode_request[axis]`: 0 OpenLoop, 1 Monitor, 2 Correct |
| `z` | `zero_request[axis] = true`. The axis task then treats the latest encoder reading as 0 and sets the target to 0. |
| `l` | toggles a 50 Hz CSV log: `LOG,<ms>,<X\|Y>,<target_deg>,<angle_deg>` for the selected axis |
| `q` / `h` | pause the 1 Hz status / reprint help |

The 1 Hz status line, once `calibrated` is true:

```
X: <mode>  target <deg>  angle <deg>  err <deg>  slips <n> [SLIPPED] [NO MAGNET]
```

`err` is encoder angle minus where the stepper model says the rotor should be. `SLIPPED` is set while that error is past about 6 degrees (`kSlipRad = 0.10` rad in `GimbalAxis.cpp`).

How the axis actually moves is [GimbalAxisTask](#gimbalaxistaskcpp) plus `GimbalAxis::update`.

---

## Test 5 — sweep

`app_main` inits both motors and encoders (printing `ok`/`FAILED` for each), then starts one `sweepTestTask` per axis. Y waits 3 s (`start_delay_ms`) so it calibrates after X and the two motors never pull calibration current at once.

Each task prints its progress and failure reason over serial, prefixed `[Sweep X]` / `[Sweep Y]`, including how far the shaft moved during calibration. The LED belongs to motor X only. With both axes blinking one LED you can't tell which axis failed. The LED codes for X:

| LED | Meaning |
| --- | --- |
| Solid on | `init` / `start` / calibration (a few seconds) |
| Off, then toggles | running; toggles each time a swing reaches an end |
| 1 blink, pause | `motor.init`, `encoder.init`, or `encoder.start` failed, or a calibration read failed |
| 2 blinks, pause | shaft barely moved during calibration (power, EN, wiring) |
| 3 blinks, pause | shaft moved, but not one electrical turn's worth (`2π/7` rad). Pole pairs or the encoder are wrong |
| Fast blink | encoder reads failing while running. The motor is disabled until reads resume |

`fail()` disables the motor and blinks that code forever.

### Calibration (local to this test)

This is not `GimbalAxis::calibrate`. It lives in the `sweep` namespace:

1. Hold a 2.0 V field at electrical angle 0 for 600 ms. Read the encoder twice so the sample is fresh.
2. Ramp the field through one full electrical turn in steps of 0.1 rad, 15 ms each, then hold angle 0 again for 600 ms. One electrical turn should move the shaft `2π/7` radians.
3. If `|delta| < 0.2` rad, blink code 2. If the move is more than 35% off the expected distance, blink code 3.
4. `dir` is +1 if the encoder rose with the field, −1 otherwise. `zero_el` is the electrical angle that corresponds to the shaft position at the end of calibration.

"0 degrees" after this is wherever the rotor sits. The AS5600 has no absolute mechanical zero.

### Run loop

An `AngleTracker` unwraps the 0–4095 count into a continuous angle (a step from 4095 to 1 counts as +2, not −4094) and low-passes velocity over windows of at least 5 ms.

The setpoint starts at the home angle and ramps toward home or home+π at `kSweepRateRadS` (3.14 rad/s, 180 degrees in about 1 second). Which end it heads for comes from the shared tick count: it flips every `kHalfPeriodTicks` (2 s, counting the move), so both axes swing together even though Y finishes calibrating about 3 s after X. Y may make a partial first move when it joins mid-cycle. The LED toggles each time the direction flips. Keep `kHalfPeriodTicks` longer than the move time (π / `kSweepRateRadS`), or the motor never reaches the full 180 degrees.

The drive is a PD law, not the stepper used by tests 3, 4, and 7:

```
err    = target - unwrapped angle
torque = 2.0 * err - 0.06 * velocity
uq     = clamp(dir * torque, -2 V, +2 V)
elec   = wrap(dir * 7 * mechanical_angle - zero_el)
setPhaseVoltage(uq, 0, elec)
```

`Ud = uq` and `Uq = 0`: the voltage is along the measured shaft angle, so this is torque about the rotor rather than a field the rotor chases. If a read times out (20 ms), the motor is disabled, the LED toggles every 50 ms, and `encoder.restart()` is called until reads return. The velocity filter is resynced when the stream comes back.

---

## Test 6 — ADCS SPI only

`app_main` creates a length-1 queue, an `Adcs` on PA6/PA7/PA5/PA4, and `createAdcsTask`. No motors, no encoders, no LED (PA5 is SCK).

`adcsTask` calls `Adcs::init` with that queue, then `Adcs::poll()` every 10 ms. `poll` clocks in one 40-byte frame. A frame that passes sync, stale, and CRC checks is written into the queue (overwrite, not a backlog) and increments `adcs.ok`. Rejected frames increment `adcs.bad`; of those, `stale` and `spi_fail` are the two sub-counts. `last_raw` keeps the last bytes whether or not they were valid.

`app_main` itself then prints once a second. `printf` here cannot print floats (`nano.specs` has no `%f`), so quaternion and gyro components are multiplied by 1000 and printed as integers.

- No sample yet: `ADCS no valid frame  ok … bad … (stale …, spi fail …)` plus the 40 raw bytes in hex.
- A sample: timestamp in ms, `q` as four ×1000 ints, `gyro` as three ×1000 ints, and the ok/bad/stale counters.

---

## Test 7 — cube reaction, open loop

This is the build selected right now.

`app_main`:

1. Same ADCS queue, `Adcs`, and `createAdcsTask` as test 6.
2. `createMotorControllerTask` — the same task as flight. It waits for a sample, computes roll and pitch, and stores `-roll` in `target_rad[0]` and `-pitch` in `target_rad[1]`. It still does not drive motors.
3. Inits and enables both motors. A motor whose `init()` failed is skipped for the rest of the loop.
4. Never returns. The default task is the motor loop, at about 1 kHz (`vTaskDelay(1)`).

Per axis, each tick:

1. Reads that axis's own target: motor X uses `target_rad[0]` (`-roll`), motor Y uses `target_rad[1]` (`-pitch`). Each motor has its own `field[]` slew, so a failed init on one axis does not stop the other.
2. Clamps that target to ±0.785 rad (±45 degrees mechanical).
3. Slews an unwrapped electrical field angle toward `target * 7` by at most 0.02 rad per tick (20 electrical rad/s).
4. `setPhaseVoltage(0, 1.0 V, field)`.

There is no encoder, so a fast cube or a stalled rotor slips and the code does not notice. The comment in `app_main` says to switch to test 4's `GimbalAxis` path once both encoders answer.

Once a second (`n % 1000 == 0`) it prints target X/Y in degrees, field X/Y converted back to mechanical degrees (`field / 7`), and the ADCS ok/bad/stale counters.

---

## Test 8 — cube reaction, closed loop

Reserved. Not written yet, so this number currently builds the flight `#else`.

---

## Test 9 — INA226 power monitor

`app_main` inits an `Ina226` on I2C3 (PC9/PC8, address 0x40) with a 0.02 ohm shunt and a 4 A max (81.92 mV full scale caps it at 4.096 A), then prints once a second from the default task: `bus <mV>  shunt <uV>  current <mA>  power <mW>`. A failed init or read prints `INA226 read failed`. With no load, current should sit near 0 mA; check a known load against a multimeter (current = shunt voltage / 0.02).

---

## Test 11 — 1-axis gimbal control loop

For the 1-axis gimbal, where motors X and Y turn the same shaft. Code: `App/tasks/Src/GimbalControlTask.cpp`; everything to fill in is at the top of that file.

Nothing calibrates at boot. Each motor has fixed settings: `home_deg` (its encoder angle at home), `sign` (so +offset turns the gimbal the same way on both), and `dir` + `elec_offset` (which way its field turns it, and where its field lines up with the encoder; the drive needs these to push the right way). A move is one offset from home: `target = home + sign * offset` on each motor.

1. **Setup mode** (`kSetupMode = true`, the default). Measures `dir` and `elec_offset` for X with Y unpowered, then for Y with X unpowered. Each turns the shaft about 26 degrees. Then both motors are off and it prints both encoder angles twice a second. Move the gimbal to home and read `home_deg`; type `r`, tilt it the positive way, and it prints `kY.sign`. Both "moved" numbers should match; if they don't, fix the encoders first. The offsets only change if a motor, magnet, or encoder is remounted.
2. **Run** (`kSetupMode = false`). One task reads both encoders and runs one PD loop on encoder X's offset. The single torque goes to both motors, each turned into its own field angle with its own `dir`/`elec_offset`. It starts holding wherever the gimbal is and ramps to the command at 60 deg/s. Console: `t <deg>`, `s` (stop), `g` (go), `q`, `h`.

`kSharedShaft`: `true` for the real gimbal (as above). `false` for the bench, with the two motors not connected: each motor runs the same PD law on its own encoder toward the same offset from its own home, and there is no X/Y agreement check.

Safety: the command is clamped to ±`kMaxOffsetDeg`. Both motors go off while either encoder is silent or reports no magnet, and resume on their own. If X and Y disagree by more than `kMaxDisagreeDeg`, both go off and stay off until `g`. It refuses to run while any setting is unfilled.

ADCS input: set `kUseAdcsInput = true`, fill in `readInput()` (quaternion order) and `offsetFromInput()` (your if/range rules), and give the config an `Adcs` started with `createAdcsTask`. `offsetFromInput` runs once per new ADCS sample.

---

## GimbalAxisTask.cpp

Used by test 4 and by flight (`startGimbalAxes`). The other tests do not call it.

`createGimbalAxisTask` starts `gimbalAxisTask` with a 768-word stack (it calls `printf`) at `DEFAULT_PRIORITY + 2`, one above the console (`+1`), so a control tick is not stuck behind a status print. The `GimbalAxisTaskConfig` pointer is the task argument and must outlive the task; `startGimbalAxes` keeps both configs `static`.

### Startup

1. `axis.setMode(cfg.start_mode)` and stores that mode into `status[i]` immediately, so the console can show it before calibration finishes.
2. `while (!axis.start())` — retry every 3 s, printing `axis.startError()`. `start()` has to run in this task because the encoder notifies the task that called it.

`GimbalAxis::start()` (`App/drivers/Src/GimbalAxis.cpp`):

- Re-runs `init()` if it failed at boot (for example the magnet was missing).
- `encoder.start()`, then `motor.enable()`.
- `calibrate()`, about 4 seconds. The rotor moves. On failure the motor is disabled and the task retries.

Calibration:

1. Ramp a field at electrical angle 0 up to 1.5 V over 500 ms, hold 700 ms, read the encoder (`freshAngle` reads twice and restarts the encoder up to 3 times).
2. Ramp the field through half an electrical turn (π rad electrical, about 26 degrees mechanical) over 1 s, hold 300 ms, read again.
3. Reject the run if the shaft moved less than half or more than 1.5× the expected `π/7` radians. Too little means power or wiring. Too much means pole pairs or wiring. `direction_` is +1 if the encoder rose with the field.
4. Ramp back to electrical 0, hold 500 ms, and store that encoder angle as `m0_` — where the rotor sits when the field angle is 0.
5. Hold at 0.8 V. `calibrated_` becomes true. The task stores `status.calibrated` and prints `[Gimbal X] calibrated` (or Y).

### Loop

About 1 kHz (`vTaskDelay(1)`), slower than the encoder's own ~5 kHz, so the task does not run on every frame.

Each pass, in order:

1. **Mode request.** `mode_request[i].exchange(0xFF)` takes the console's request and puts `0xFF` back. If the value is 0, 1, or 2, `axis.setMode` applies it. `0xFF` is ignored.
2. **Zero request.** `zero_request[i].exchange(false)` : if it was true, `axis.setZero(sample.radians())` and `target_rad[i] = 0`. `sample` is the previous good read. On the first pass it is zero-initialized, so a `z` before the first successful read zeros against 0 rad, not the shaft.
3. **Encoder read**, 20 ms timeout. On failure, store `encoder.errors()` into `status.i2c_errors`. After 3 misses in a row, `encoder.restart()` and the miss count resets. The loop `continue`s, so the motor is not updated and keeps its last field. A good read clears the miss count.
4. **Move.** `axis.setTarget(target_rad[i])` then `axis.update(sample)`.
5. **Publish** into `status[i]`: relative angle, error, raw count, encoder status, magnet-ok, slip flag, slip count, mode, and `samples += 1`.

### What `update` does with the sample

Angles inside `GimbalAxis` are mechanical radians relative to `setZero`. The default limit is ±π; `setTarget` clamps to that and clears the learned trim if the target moved more than about 1 degree.

Three modes. Test 4 starts in Correct. Flight is written to start in Correct.

**OpenLoop.** The encoder is ignored after startup (a lost magnet does not limp the motor). The field angle `f_cmd_` slews toward the target at 2 rad/s mechanical. `error` stays 0 and slips are not counted. Drive voltage is 1.2 V while the goal is still farther than one step, otherwise 0.8 V.

**Monitor.** Same slew. It also computes where the rotor should be (`m0_ + direction_ * f_cmd_ / 7`) and sets `error` to the wrapped difference from the encoder. Crossing ±0.10 rad (~6 deg) increments `slip_count_` once per new slip. A bad magnet reading sets the phase voltage to 0 and returns, so the motor goes limp instead of acting on a bad sample.

**Correct.** Monitor, plus three corrections:

- Whole-step slips: if the error is about an integer number of electrical turns (`2π/7` rad mechanical), `f_cmd_` is shifted by that many electrical turns. That does not move the physical field; it fixes the bookkeeping so later steps start from where the rotor actually is.
- Load limit: the field is not allowed to lead the rotor by more than 1.2 electrical radians. If it would, `f_cmd_` is pulled back.
- Settled trim: once the slew has arrived, a miss larger than ~0.3 deg nudges `trim_` by `0.002 * miss`, clamped to ±0.05 rad (~3 deg). The trim is added to the target only in Correct mode, so switching to Monitor or OpenLoop in test 4 does not keep using it. A new target (more than ~1 deg away) zeroes the trim.
