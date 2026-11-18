'''
Mimics the OBC on the SpaceCAN bus (HAB Requirements Appendix B) through a
FYSETC UCAN (candleLight firmware, gs_usb) so the board can be tested alone.

Setup:
  pip install python-can gs_usb pyusb      (macOS also needs: brew install libusb)
  Wire UCAN CANH/CANL/GND to the board's nominal bus transceiver (FDCAN1).
  Exactly two terminations on the bus: the UCAN's is fitted by default.

Usage:
  python3 tests/obc_mimic.py                     heartbeat only, print all frames
  python3 tests/obc_mimic.py --request 17 1      ping, expect REP 17,2
  python3 tests/obc_mimic.py --request 8 1 0x04  prepare for power-off
  python3 tests/obc_mimic.py --no-heartbeat      board should switchBus() after 5 s
  python3 tests/obc_mimic.py --sync 1 --request 3 5   periodic REP 3,25 on each SYNC
  Linux: --interface socketcan --channel can0 (set bitrate with ip link first)
'''
import argparse
import time

import can

HEARTBEAT = 0x700
SYNC = 0x080
SCET_TIME = 0x180
UTC_TIME = 0x200
REQUEST = 0x280
REPLY = 0x300
HEARTBEAT_PERIOD_S = 0.5  # SpaceCan::HEARTBEAT_INTERVAL_MS

NAMES = {HEARTBEAT: "HEARTBEAT", SYNC: "SYNC", SCET_TIME: "SCET", UTC_TIME: "UTC"}


def describe(msg, node):
    data = bytes(msg.data)
    if msg.arbitration_id == REPLY + node and len(data) >= 2:
        return f"REP {data[0]},{data[1]} {data[2:].hex(' ')}"
    if REQUEST < msg.arbitration_id < REPLY:
        return f"REQ node {msg.arbitration_id - REQUEST:#x} {data.hex(' ')}"
    if REPLY < msg.arbitration_id < HEARTBEAT:
        return f"REP from node {msg.arbitration_id - REPLY:#x} {data.hex(' ')}"
    return f"{NAMES.get(msg.arbitration_id, 'UNKNOWN')} {data.hex(' ')}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--interface", default="gs_usb")
    ap.add_argument("--channel", default="0")
    ap.add_argument("--bitrate", type=int, default=1_000_000)  # SpaceCan::init default
    ap.add_argument("--node", type=lambda s: int(s, 0), default=0x05)  # PENTACUBE
    ap.add_argument("--no-heartbeat", action="store_true")
    ap.add_argument("--sync", type=float, metavar="PERIOD_S", help="send SYNC every PERIOD_S seconds")
    ap.add_argument("--request", nargs="+", type=lambda s: int(s, 0),
                    metavar="SERVICE SUBTYPE [DATA]", help="e.g. 17 1 for ping")
    args = ap.parse_args()
    if args.request and len(args.request) < 2:
        ap.error("--request needs at least SERVICE and SUBTYPE")
    if args.request and len(args.request) > 8:
        ap.error("--request is limited to one 8-byte classic CAN frame")

    with can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate) as bus:
        if not args.no_heartbeat:
            bus.send_periodic(can.Message(arbitration_id=HEARTBEAT, data=[], is_extended_id=False),
                              HEARTBEAT_PERIOD_S)
        if args.sync:
            bus.send_periodic(can.Message(arbitration_id=SYNC, data=[], is_extended_id=False), args.sync)
        if args.request:
            time.sleep(HEARTBEAT_PERIOD_S)  # let the board see a heartbeat first
            req = can.Message(arbitration_id=REQUEST + args.node, data=args.request, is_extended_id=False)
            bus.send(req)
            print(f"-> {describe(req, args.node)}")

        print("listening, Ctrl-C to stop")
        start = time.monotonic()
        try:
            for msg in bus:
                if msg.arbitration_id == HEARTBEAT:
                    continue  # our own, if the adapter echoes
                print(f"{time.monotonic() - start:8.3f}  {msg.arbitration_id:#05x}  {describe(msg, args.node)}")
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
