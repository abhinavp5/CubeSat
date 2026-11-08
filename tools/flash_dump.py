"""Pull a file off the W25Q128 (test 10 console) and save it on the PC.

    python3 tools/flash_dump.py img.jpg            # saves ./img.jpg
    python3 tools/flash_dump.py img.jpg -o out.jpg

Close monitor.py first: only one program can hold the port.
"""

import argparse
import glob
import sys
import zlib

import serial


def parse_dump(lines):
    """Bytes between BEGIN/END, checked against the size and CRC-32 sent."""
    size = None
    data = bytearray()
    for line in lines:
        line = line.strip()
        if line.startswith("BEGIN "):
            size = int(line.rsplit(" ", 1)[1])
        elif size is None:
            continue  # command echo, prompts
        elif line.startswith("ERROR"):
            raise ValueError(line)
        elif line.startswith("END "):
            crc = int(line[4:], 16)
            if len(data) != size:
                raise ValueError(f"got {len(data)} bytes, expected {size}")
            if zlib.crc32(data) != crc:
                raise ValueError("CRC mismatch")
            return bytes(data)
        elif line:
            data += bytes.fromhex(line)
    if size is None:
        raise ValueError("no BEGIN line: wrong file name, or not running test 10?")
    raise ValueError("no END line: dump cut off")


def serial_lines(ser):
    while True:
        line = ser.readline()
        if not line:
            raise TimeoutError("board stopped answering")
        yield line.decode("ascii", errors="ignore")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name", help="file name on the flash")
    parser.add_argument("-o", "--out", help="output path (default: name)")
    parser.add_argument("-p", "--port", help="default: first /dev/tty.usbmodem* or /dev/tty.usbserial*")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    args = parser.parse_args()

    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/tty.usbserial*"))
    port = args.port or next(iter(ports), None)
    if port is None:
        sys.exit("No USB serial port found. Is the board plugged in?")

    with serial.Serial(port, args.baud, timeout=5.0) as ser:
        ser.reset_input_buffer()
        ser.write(f"d {args.name}\r".encode())
        try:
            data = parse_dump(serial_lines(ser))
        except (ValueError, TimeoutError) as e:
            sys.exit(f"Dump failed: {e}")

    out = args.out or args.name
    with open(out, "wb") as f:
        f.write(data)
    print(f"Saved {len(data)} bytes to {out}")


if __name__ == "__main__":
    main()
