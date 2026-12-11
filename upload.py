import argparse
import subprocess
import sys
from pathlib import Path

from compile import compile as build

PROJECT_ROOT = Path(__file__).parent.resolve()


def upload(preset="Debug"):
    elf = PROJECT_ROOT / "build" / preset / "CubeSatScience.elf"
    binary = elf.with_suffix(".bin")
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "binary", str(elf), str(binary)], check=True
    )
    res = subprocess.run(
        [
            "STM32_Programmer_CLI",
            "-c",
            "port=SWD",
            "-w",
            str(binary),
            "0x08000000",
            "-v",
            "-rst",
        ]
    )
    if res.returncode != 0:
        sys.exit(res.returncode)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--preset", default="Debug")
    parser.add_argument(
        "-t",
        "--test",
        type=int,
        default=0,
        help="Bench test number. 0 (default) is the whole board",
    )
    parser.add_argument(
        "--nucleo",
        action="store_true",
        help="Build for the NUCLEO-G474RE instead of the PCB",
    )
    args = parser.parse_args()
    build(args.preset, test=args.test, nucleo=args.nucleo)  # never flash a stale build
    upload(args.preset)


if __name__ == "__main__":
    main()
