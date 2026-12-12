### Cubesat Science Board

### Requirements
- **Python 3**
- **CMake**
- **Ninja**
- **ARM GNU Toolchain** (`arm-none-eabi-gcc`)

#### Windows Installation (via winget or choco)
```powershell
# Using winget (Windows Package Manager)
winget install Kitware.CMake
winget install Ninja-build.Ninja
winget install Arm.GNUArmEmbeddedToolchain

# Or using Chocolatey
choco install cmake ninja gcc-arm-embedded
```

#### macOS Installation (via Homebrew)
```sh
brew install cmake ninja
brew install --cask gcc-arm-embedded
```

### Build

```sh
# Standard Debug build
python3 compile.py

# Clean build
python3 compile.py -c

# Release build preset
python3 compile.py --preset Release
```

### Visualizers

Run every command from the repo root.

#### Console (science board logs, status and images)

One serial stream, split into panes: Power, Encoder, Gimbal, ADCS, Flash, and System. Each pane is that reading's log, and its header is the latest value. Housekeeping prints one tagged line per reading every 5 s: `[PWR]`, `[ENC]`, `[GIM]`, `[ADCS]`, `[FLA]`, `[SYS]`. A raw serial monitor shows those same tags. Images is a separate view (`l` lists files, `d <name>` downloads one).

1. Plug in the science board and close any other serial terminal.
2. Start the server:
   ```sh
   python3 -m http.server 8777 --bind 127.0.0.1 -d tools
   ```
3. Open http://localhost:8777/console.html in Chrome or Edge (other browsers
   may not support Web Serial).
4. Press **Connect** and pick "CubeSat Science" (or the ST-LINK on a Nucleo).

#### Tilt cube (ADCS simulator)

Shows the roll and pitch printed by the Arduino running
`tests/adcs_sim/adcs_sim.ino`. It reads the Arduino's port, not the science
board's. Needs Node.js (macOS: `brew install node`). macOS/Linux only.

1. Install the web packages (first time only):
   ```sh
   npm --prefix tests/adcs_sim/web install
   ```
2. Find the Arduino's port. Unplug and replug it to see which one changes:
   ```sh
   ls /dev/cu.usb*    # Linux: ls /dev/ttyACM* /dev/ttyUSB*
   ```
3. Terminal 1, the serial bridge, with your port (close the Arduino Serial
   Monitor first):
   ```sh
   python3 tests/adcs_sim/viz.py /dev/cu.usbmodem101
   ```
4. Terminal 2, the web page:
   ```sh
   npm --prefix tests/adcs_sim/web run dev
   ```
5. Open http://localhost:3000.

"NO LOCK" means no tilt data in the last second: check the port, that
`viz.py` is still running, and the MPU6050 wiring.

Press Ctrl+C in each terminal to stop. "Address already in use" means a copy is
already running.

'''
```

python3 upload.py -t 11

Then on the CM4:

python3 current_cm4_code.py image.jpg
```



