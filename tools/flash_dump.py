"""Pull a file off the W25Q128 (test 10 console) and save it on the PC.

    python3 tools/flash_dump.py img.jpg            # saves ./img.jpg
    python3 tools/flash_dump.py img.jpg -o out.jpg

Close monitor.py first: only one program can hold the port.
"""

import argparse
import glob
import sys
import time
import zlib

import serial

# Console replies that mean the dump will never start
_FAIL = ("open failed", "ERROR", "needs a file", "file system not mounted",
         "unknown command")


def parse_dump(lines):
    """Bytes between BEGIN/END, checked against the size and CRC-32 sent."""
    size = None
    data = bytearray()
    noise = []
    for line in lines:
        line = line.strip()
        if line.startswith("BEGIN "):
            size = int(line.rsplit(" ", 1)[1])
        elif size is None:
            if line.startswith(_FAIL):
                raise ValueError(line)
            if line:
                noise.append(line)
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
        if not noise:
            raise ValueError(
                "no reply. Flash test 10, and close anything else on the port")
        raise ValueError("no BEGIN line. Last from board: " + noise[-1])
    raise ValueError("no END line: dump cut off")


def serial_lines(ser):
    while True:
        line = ser.readline()
        if not line:
            return
        yield line.decode("ascii", errors="ignore")


def find_port():
    # cu.* on macOS: tty.* waits on carrier and often reads back nothing
    for pat in ("/dev/cu.usbmodem*", "/dev/cu.usbserial*",
                "/dev/tty.usbmodem*", "/dev/tty.usbserial*"):
        found = sorted(glob.glob(pat))
        if found:
            return found[0]
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name", help="file name on the flash")
    parser.add_argument("-o", "--out", help="output path (default: name)")
    parser.add_argument("-p", "--port", help="default: first /dev/cu.usbmodem* or /dev/cu.usbserial*")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    args = parser.parse_args()

    port = args.port or find_port()
    if port is None:
        sys.exit("No USB serial port found. Is the board plugged in?")

    with serial.Serial(port, args.baud, timeout=2.0) as ser:
        time.sleep(0.2)  # CDC drops bytes sent before DTR is seen
        ser.reset_input_buffer()
        ser.write(f"d {args.name}\r".encode())
        try:
            data = parse_dump(serial_lines(ser))
        except ValueError as e:
            sys.exit(f"Dump failed: {e}")

    out = args.out or args.name
    with open(out, "wb") as f:
        f.write(data)
    print(f"Saved {len(data)} bytes to {out}")


def _self_check():
    try:
        parse_dump(["d img.jpg", "open failed (-2)"])
    except ValueError as e:
        assert str(e).startswith("open failed"), e
    else:
        raise AssertionError("open failed was ignored")
    try:
        parse_dump([])
    except ValueError as e:
        assert "no reply" in str(e), e
    else:
        raise AssertionError("empty dump was ignored")


if __name__ == "__main__":
    _self_check()
    main()
