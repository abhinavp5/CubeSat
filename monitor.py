import argparse
import glob
import sys

import serial


def monitor(port, baud):
    print(f"Monitoring {port} at {baud} baud (Ctrl+C to stop)")
    try:
        with serial.Serial(port, baud, timeout=1.0) as ser:
            while True:
                line = ser.readline().decode("utf-8", errors="ignore")
                if line:
                    sys.stdout.write(line)
                    sys.stdout.flush()
    except KeyboardInterrupt:
        print("\nStopped monitor")
    except serial.SerialException as e:
        sys.exit(f"Serial error: {e}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", nargs="?", help="default: first /dev/tty.usbmodem* or /dev/tty.usbserial*")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    args = parser.parse_args()

    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/tty.usbserial*"))
    port = args.port or next(iter(ports), None)
    if port is None:
        sys.exit("No USB serial port found. Is the adapter plugged in?")
    monitor(port, args.baud)


if __name__ == "__main__":
    main()
