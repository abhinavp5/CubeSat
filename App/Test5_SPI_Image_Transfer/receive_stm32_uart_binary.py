
# Test 5: Reconstruct the JPEG received by the STM32.
# UART is only used to verify image reconstruction on the PC.

import argparse
import struct
import zlib
from pathlib import Path
import serial


def receive_exact(port, length, output):
    # Track received bytes and calculate CRC32 as data arrives.
    received = 0
    crc = 0
    first_bytes = b""
    last_bytes = b""

    while received < length:
        # Read the next available bytes from UART.
        chunk = port.read(min(4096, length - received))

        if not chunk:
            raise TimeoutError(
                f"UART stopped at {received:,}/{length:,} bytes"
            )

        # Write received bytes directly to the output image.
        output.write(chunk)

        # Update CRC32 without storing the full image in memory.
        crc = zlib.crc32(chunk, crc)

        # Keep the JPEG beginning and ending bytes for verification.
        first_bytes = (first_bytes + chunk)[:2]
        last_bytes = (last_bytes + chunk)[-2:]

        received += len(chunk)

        # Display progress approximately every 50,000 bytes.
        if received // 50000 != (received - len(chunk)) // 50000 or received == length:
            print(f"Received {received:,}/{length:,} bytes")

    return crc & 0xFFFFFFFF, first_bytes, last_bytes


def main():
    # Set the UART port and output image location.
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("stm32_reconstructed.jpg")
    )
    args = parser.parse_args()

    # Save to a temporary file until the image passes verification.
    partial_file = args.output.with_suffix(".part")

    print(f"Listening on {args.port} at {args.baud} baud")

    # Open the STM32 serial connection.
    with serial.Serial(args.port, args.baud, timeout=5) as port:

        # Wait for the JPG1 image header from the STM32.
        marker = b""

        while marker != b"JPG1":
            byte = port.read(1)

            if not byte:
                continue

            marker = (marker + byte)[-4:]

        # Read the image size and expected CRC32.
        info = port.read(8)

        if len(info) != 8:
            raise TimeoutError("Incomplete UART image header")

        image_size, expected_crc = struct.unpack("<II", info)

        if not 0 < image_size <= 12_000_000:
            raise ValueError(f"Invalid image size: {image_size}")

        print(f"Expected image: {image_size:,} bytes")
        print(f"Expected CRC32: {expected_crc:08X}")

        # Receive and save the JPEG bytes.
        with partial_file.open("wb") as output:
            actual_crc, first, last = receive_exact(
                port, image_size, output
            )

    # Compare the reconstructed image CRC32.
    print(f"Actual CRC32: {actual_crc:08X}")

    if actual_crc != expected_crc:
        raise ValueError(
            f"CRC32 mismatch. Image kept at {partial_file}"
        )

    # Check the standard JPEG start and end markers.
    if first != b"\xff\xd8" or last != b"\xff\xd9":
        raise ValueError(
            f"Invalid JPEG markers. Image kept at {partial_file}"
        )

    # Rename the verified image to JPG.
    partial_file.replace(args.output)

    print(f"PASS: JPEG reconstructed: {args.output.resolve()}")
    print("Open the image to verify it displays correctly.")


if __name__ == "__main__":
    main()
