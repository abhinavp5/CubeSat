#!/bin/sh
# Demo: ADCS tilt cube + board console. Ctrl-C stops both.
#   ./demo.sh                      # Arduino on /dev/cu.usbmodem101
#   ./demo.sh /dev/cu.usbmodem1101 # another port (ls /dev/cu.usbmodem*)
# The board's own port is picked in the console page's Connect dialog.
cd "$(dirname "$0")" || exit 1
trap 'trap - EXIT INT TERM; kill 0' EXIT INT TERM
python3 tests/adcs_sim/viz.py "$@" &
(cd tests/adcs_sim/web && npm run dev) &
sleep 4 # let next dev bind :3000
open -a "Google Chrome" http://localhost:3000 tools/console.html # Web Serial: Chrome or Edge
wait
