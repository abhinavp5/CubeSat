import argparse
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).parent.resolve()


def compile(preset="Debug", clean=False):
    build_dir = PROJECT_ROOT / "build" / preset
    if clean and build_dir.exists():
        shutil.rmtree(build_dir, ignore_errors=True)

    cmd = f"cmake --preset {preset} && cmake --build --preset {preset}"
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
    args = parser.parse_args()
    compile(args.preset, args.clean)


if __name__ == "__main__":
    main()
