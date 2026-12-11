#!/usr/bin/env python3
"""Serial bridge for the tilt cube. Stdlib only.

    python3 tests/adcs_sim/viz.py [/dev/cu.usbmodem101]
    cd tests/adcs_sim/web && npm run dev
"""
import json
import os
import re
import sys
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEV = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"
LINE = re.compile(rb"seq (\d+) roll ([-0-9.]+) pitch ([-0-9.]+)")
state = {"seq": 0, "roll": 0.0, "pitch": 0.0, "t": 0.0}
lock = threading.Condition()


def serial_loop():
    while True:
        try:
            fd = os.open(DEV, os.O_RDWR | os.O_NOCTTY)
            attr = termios.tcgetattr(fd)
            attr[0] = attr[1] = attr[3] = 0
            attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attr[4] = attr[5] = termios.B115200
            attr[6][termios.VMIN] = 1
            attr[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attr)
            buf = b""
            while True:
                chunk = os.read(fd, 256)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    m = LINE.search(line)
                    if not m:
                        continue
                    with lock:
                        state["seq"] = int(m.group(1))
                        state["roll"] = float(m.group(2))
                        state["pitch"] = float(m.group(3))
                        state["t"] = time.time()
                        lock.notify_all()
            os.close(fd)
        except OSError as e:
            print("serial:", e, file=sys.stderr)
            time.sleep(1)


class Handler(BaseHTTPRequestHandler):
    disable_nagle_algorithm = True  # send each sample now, don't batch them

    def stream(self):
        """Server-sent events: one message per sample, as soon as it arrives."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")  # page is on :3000
        self.end_headers()
        sent = time.time() - 1.0  # skip a stale sample
        try:
            while True:
                with lock:
                    new = lock.wait_for(lambda: state["t"] > sent, timeout=1.0)
                    sent = max(sent, state["t"])
                    msg = json.dumps({k: state[k] for k in ("seq", "roll", "pitch")})
                # The comment line keeps a closed tab from holding its thread forever
                self.wfile.write(f"data: {msg}\n\n".encode() if new else b":\n\n")
        except OSError:
            pass  # tab closed

    def do_GET(self):
        if self.path == "/stream":
            self.stream()
            return
        if self.path.startswith("/tilt"):
            with lock:
                fresh = time.time() - state["t"] < 1.0
                body = json.dumps(
                    {"roll": state["roll"], "pitch": state["pitch"], "ok": fresh}
                ).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        body = b"live samples: /stream   latest as json: /tilt\n"
        self.send_response(200)
        self.send_header("Content-Type", "text/plain")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    threading.Thread(target=serial_loop, daemon=True).start()
    httpd = ThreadingHTTPServer(("127.0.0.1", 8765), Handler)
    print(f"tilt json  http://127.0.0.1:8765/tilt  ({DEV})", flush=True)
    httpd.serve_forever()
