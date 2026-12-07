#!/bin/bash
# Run the picking cell with the guard on this Mac (step 1, before QNX).
# Window keys: 1 away, 2 near, 3 INTO cell, 8 glitch AI, 9 freeze AI.
# Kill the guard from another terminal (pkill -f build/guard) to see the drives brake on their own.
set -e
cd "$(dirname "$0")"
# Python with mujoco, numpy, aiohttp (requirements.txt): ./.venv if present, else python3 / mjpython
if [ -x .venv/bin/python ]; then PY=.venv/bin/python; MJPY=.venv/bin/mjpython; else PY=python3; MJPY=mjpython; fi
mkdir -p build
cc -O2 -Wall -Wextra -o build/guard guard/guard.c -lm
build/guard --rules rules.conf --blackbox build/blackbox.log &
GUARD=$!
trap 'kill $GUARD 2>/dev/null' EXIT
"$MJPY" sim/arm_cell.py "$@"
