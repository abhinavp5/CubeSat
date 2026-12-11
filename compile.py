"""
python3 compile.py              whole board (test 0)
python3 compile.py -t 6         one bench test: 1-7, 9, 10, 11
python3 compile.py -c           delete build/<preset> first
python3 compile.py -c -t 6      both
python3 compile.py --nucleo -t 7   for the NUCLEO-G474RE, not the PCB

Compiles only. Flash with upload.py (same -t / --nucleo).
"""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).parent.resolve()


def compile(preset="Debug", clean=False, test=0, nucleo=False):
    build_dir = PROJECT_ROOT / "build" / preset
    if clean and build_dir.exists():
        shutil.rmtree(build_dir, ignore_errors=True)

    # 0 is flight (the whole board). Any other number is one bench test.
    # Always pass it and the board: the CMake cache otherwise keeps the last one.
    cmd = (
        f"cmake --preset {preset} -DGIMBAL_TEST_NUMBER={test}"
        f" -DTEST_MODE={'NUCLEO' if nucleo else 'PCB'}"
        f" && cmake --build --preset {preset}"
    )
    res = subprocess.run(cmd, shell=True)
    if res.returncode != 0:
        sys.exit(res.returncode)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--preset", default="Debug")
    parser.add_argument(
        "-c",
        "--clean",
        action="store_true",
        help="Clean build directory before building",
    )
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
    compile(args.preset, args.clean, args.test, args.nucleo)


if __name__ == "__main__":
    main()
