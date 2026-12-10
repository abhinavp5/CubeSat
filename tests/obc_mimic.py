"""
Mimics the OBC on the SpaceCAN bus (HAB Requirements Appendix B) through a
FYSETC UCAN (candleLight firmware, gs_usb) so the board can be tested alone.

Setup:
  pip install python-can gs_usb pyusb      (macOS also needs: brew install libusb)
  Wire UCAN CANH/CANL/GND to the board's nominal bus transceiver (FDCAN1).
  Exactly two terminations on the bus: the UCAN's is fitted by default.

Usage:
  python3 tests/obc_mimic.py                     heartbeat only, print all frames
  python3 tests/obc_mimic.py --request 17 1      ping, expect REP 17,2
  python3 tests/obc_mimic.py --request 3 27 1 1  one housekeeping report (count 1, report 1)
  python3 tests/obc_mimic.py --request 3 5 1 1   start 1 Hz housekeeping reports (3 6 1 1 stops)
  python3 tests/obc_mimic.py --request 8 1 0x04  prepare for power-off (REP 1,2: not written yet)
  python3 tests/obc_mimic.py --no-heartbeat      board should switchBus() after 5 s
  Requests answered get REP 1,1 (accepted), the result, then REP 1,7 (done).
  Linux: --interface socketcan --channel can0 (set bitrate with ip link first)


    Compile (flight image, which starts SpaceCAN):
    cmake --preset Debug -DGIMBAL_TEST_NUMBER=0
    cmake --build --preset Debug


    Upload (ST-LINK connected to the board's SWD header, board powered):
    "/Applications/STMicroelectronics/STM32Cube/STM32CubeProgrammer/STM32CubeProgrammer.app/Contents/Resources/bin/STM32_Programmer_CLI" -c port=SWD -w build/Debug/CubeSatScience.elf -v -rst


    .venv/bin/python tests/obc_mimic.py --request 17 1
"""

import argparse
import json
import pathlib
import platform
import struct
import time

import can
import usb.core

if platform.system() == "Darwin":
    # gs_usb detaches the kernel driver from interface 0 before use, which
    # macOS only lets root do. Nothing is bound to that interface on macOS
    # (only the composite device is), so there is nothing to detach.
    usb.core.Device.is_kernel_driver_active = lambda self, interface: False

HEARTBEAT = 0x700
SYNC = 0x080
SCET_TIME = 0x180
UTC_TIME = 0x200
REQUEST = 0x280
REPLY = 0x300
HEARTBEAT_PERIOD_S = 0.5  # SpaceCan::HEARTBEAT_INTERVAL_MS

NAMES = {HEARTBEAT: "HEARTBEAT", SYNC: "SYNC", SCET_TIME: "SCET", UTC_TIME: "UTC"}


# LibreCube SpaceCAN: a packet [service, subtype, data...] is sent as frames of
# [frames - 1, frame index, up to 6 packet bytes]; numbers are big-endian.
SERVICES = json.loads(
    (pathlib.Path(__file__).parent.parent / "tools/services_pentacube.json").read_text()
)
STRUCT_CODES = {"u8": "B", "i8": "b", "u16": "H", "i16": "h", "u32": "I", "i32": "i"}


def decode_housekeeping(data):
    """data: the 3,25 packet after service and subtype. Returns {name: value}."""
    report = next(r for r in SERVICES["housekeeping_reports"] if r["report_id"] == data[0])
    params = {p["parameter_id"]: p for p in SERVICES["parameters"]}
    fields = [params[i] for i in report["parameter_ids"]]
    values = struct.unpack("!" + "".join(STRUCT_CODES[f["encoding"]] for f in fields), data[1:])
    return {f["parameter_name"]: v for f, v in zip(fields, values)}


class Assembler:
    """Joins the frames of one node's replies. add() returns a finished packet or None."""

    def __init__(self):
        self.frames = {}

    def add(self, data):
        if len(data) < 2:
            return None
        if data[1] == 0:
            self.frames = {}  # a new packet; drop leftovers of one with a lost frame
        self.frames[data[1]] = data[2:]
        if len(self.frames) != data[0] + 1:
            return None
        packet = b"".join(self.frames[n] for n in sorted(self.frames))
        self.frames = {}
        return packet


def describe_packet(packet):
    if packet[:2] == bytes([3, 25]):
        try:
            hk = decode_housekeeping(packet[2:])
        except (StopIteration, struct.error, IndexError) as e:
            return f"REP 3,25 can't decode ({e!r}): {packet.hex(' ')}"
        hk["flags"] = f"{hk['flags']:#04x}"
        return "REP 3,25 " + "  ".join(f"{k}={v}" for k, v in hk.items())
    name = {(1, 1): "accepted", (1, 2): "REJECTED", (1, 7): "done", (17, 2): "ping reply"}
    return f"REP {packet[0]},{packet[1]} {name.get(tuple(packet[:2]), '')} {packet[2:].hex(' ')}"


def describe(msg, node):
    data = bytes(msg.data)
    if msg.is_error_frame:
        # SocketCAN error class in the ID: 0x20 = no ACK (nobody else on the bus)
        no_ack = " NO ACK: is the board powered, flashed and wired?" if msg.arbitration_id & 0x20 else ""
        return f"ERROR FRAME {data.hex(' ')}{no_ack}"
    if REQUEST < msg.arbitration_id < REPLY:
        return f"REQ node {msg.arbitration_id - REQUEST:#x} {data.hex(' ')}"
    if REPLY < msg.arbitration_id < HEARTBEAT:
        return f"REP from node {msg.arbitration_id - REPLY:#x} {data.hex(' ')}"
    return f"{NAMES.get(msg.arbitration_id, 'UNKNOWN')} {data.hex(' ')}"


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--interface", default="gs_usb")
    ap.add_argument("--channel", default="0")
    ap.add_argument("--bitrate", type=int, default=1_000_000)  # SpaceCan::init default
    ap.add_argument("--node", type=lambda s: int(s, 0), default=0x05)  # PENTACUBE
    ap.add_argument("--no-heartbeat", action="store_true")
    ap.add_argument(
        "--sync",
        type=float,
        metavar="PERIOD_S",
        help="send SYNC every PERIOD_S seconds",
    )
    ap.add_argument(
        "--request",
        nargs="+",
        type=lambda s: int(s, 0),
        metavar="SERVICE SUBTYPE [DATA]",
        help="e.g. 17 1 for ping",
    )
    args = ap.parse_args()
    if args.request and len(args.request) < 2:
        ap.error("--request needs at least SERVICE and SUBTYPE")
    if args.request and len(args.request) > 6:
        ap.error("--request is limited to one frame: 6 bytes after the header")

    with can.Bus(
        interface=args.interface, channel=args.channel, bitrate=args.bitrate
    ) as bus:
        if not args.no_heartbeat:
            bus.send_periodic(
                can.Message(arbitration_id=HEARTBEAT, data=[], is_extended_id=False),
                HEARTBEAT_PERIOD_S,
            )
        if args.sync:
            bus.send_periodic(
                can.Message(arbitration_id=SYNC, data=[], is_extended_id=False),
                args.sync,
            )
        if args.request:
            time.sleep(HEARTBEAT_PERIOD_S)  # let the board see a heartbeat first
            req = can.Message(
                arbitration_id=REQUEST + args.node,
                data=[0, 0, *args.request],  # one frame, index 0
                is_extended_id=False,
            )
            bus.send(req)
            print(f"-> {describe(req, args.node)}")

        print("listening, Ctrl-C to stop")
        start = time.monotonic()
        replies = Assembler()
        try:
            for msg in bus:
                if msg.arbitration_id == HEARTBEAT:
                    continue  # our own, if the adapter echoes
                if msg.arbitration_id == REPLY + args.node and not msg.is_error_frame:
                    packet = replies.add(bytes(msg.data))
                    if packet is None or len(packet) < 2:
                        continue  # more frames to come
                    text = describe_packet(packet)
                else:
                    text = describe(msg, args.node)
                print(f"{time.monotonic() - start:8.3f}  {msg.arbitration_id:#05x}  {text}")
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
