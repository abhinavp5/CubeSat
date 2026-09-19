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
