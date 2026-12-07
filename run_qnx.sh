#!/bin/bash
# Run the picking cell with the safety guard, the drive and the planner on QNX 8.0
# (QEMU target; default: the "blackwing" target with security policies, ssh on 2224;
#  QNX_PORT=… for another target).
#   1. builds guard, drive, planner, hog and bw_chaos with qcc (aarch64le) in the SDP build container,
#   2. writes the planner's joint waypoints (inverse kinematics done here),
#   3. copies everything to the target and starts, each with its security type when the
#      target uses security policies (secpol/README.md):
#        drive   type drive_t, SCHED_FIFO 75: the only process that talks to the motors
#        guard   type guard_t, SCHED_FIFO 70 (decide + timer threads); no network at all
#      (both above 63, the highest priority a process can give itself without the QNX "priority"
#       ability, which the policy gives to guard_t and drive_t and not to ai_t: the AI cannot outrank them)
#        planner type ai_t, priority 10, under a tiny supervisor loop that restarts it if it dies
#        bw_chaos priority 40: fault injection that still works with the CPU saturated
#      (the network stack, io-sock, runs at 21: the CPU hogs run at 15, below it)
#   4. starts the simulation, which waits for the guard to call
#      (QEMU user networking: inside QNX the Mac is 10.0.2.2), and the operator
#      screen at http://127.0.0.1:8765 (opened in the browser).
#      --viewer: the plain MuJoCo window instead of the operator screen.
#      --headless: scripted chaos test, prints a report.
# Keys (screen or window): 1/2/3 person, 4 e-stop, 6 reset, 5 trick AI, 8 glitch, 9 hang, 0 kill, 7 CPU hog,
# b bypass (the AI tries to command the motors itself).
# Env: BW_HOME (~/.blackwing), BW_SSH_KEY, QNX_SDK_CONTAINER (qnx-sdk), QNX_PORT (default 2224), GUARD_PRIO (70), DRIVE_PRIO (75), PLANNER_PRIO (10). Extra args go to arm_cell.py
# (e.g. --headless).
set -e
cd "$(dirname "$0")"
# Python with mujoco, numpy, aiohttp (requirements.txt): ./.venv if present, else python3 / mjpython
if [ -x .venv/bin/python ]; then PY=.venv/bin/python; MJPY=.venv/bin/mjpython; else PY=python3; MJPY=mjpython; fi
export QNX_PORT="${QNX_PORT:-2224}"
BW_HOME="${BW_HOME:-$HOME/.blackwing}"   # target image, build dir, ssh key (no spaces: the QNX tools dislike them)
BW_SSH_KEY="${BW_SSH_KEY:-$BW_HOME/ssh/id_ed25519}"
QNX_SDK_CONTAINER="${QNX_SDK_CONTAINER:-qnx-sdk}"   # Linux container with QNX SDP 8.0 in ~/qnx800
export BW_SSH_KEY
BUILD="$BW_HOME/tmp/blackwing"
mkdir -p "$BUILD"
cp guard/*.c guard/*.h "$BUILD/"
container exec "$QNX_SDK_CONTAINER" /bin/bash -c "source $HOME/qnx800/qnxsdp-env.sh >/dev/null && cd $BUILD && \
  qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2 -o guard guard.c -lm -lsocket && \
  qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2 -o drive drive.c -lsocket && \
  qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2 -o planner planner.c -lm -lsocket && \
  qcc -Vgcc_ntoaarch64le -O0 -o hog hog.c && \
  qcc -Vgcc_ntoaarch64le -Wall -Wextra -O2 -o bw_chaos bw_chaos.c -lsocket"
"$PY" sim/arm_cell.py --dump-waypoints "$BUILD/blackwing_waypoints.txt" 2>/dev/null
STOP_ALL='[ -f /tmp/bw_supervisor.pid ] && kill $(cat /tmp/bw_supervisor.pid) 2>/dev/null; for n in planner guard drive hog bw_chaos; do slay -f $n 2>/dev/null; done; true'
tools/tssh "$STOP_ALL"
tools/tscp "$BUILD/guard" "$BUILD/drive" "$BUILD/planner" "$BUILD/hog" "$BUILD/bw_chaos" "$BUILD/blackwing_waypoints.txt" rules.conf /tmp/
tools/tssh "cd /tmp && (nohup on -p 40 ./bw_chaos 10.0.2.2:47004 > /tmp/bw_chaos.log 2>&1 &)"
# security types only where the target enforces policies (on -T fails elsewhere)
if tools/tssh 'test -e /dev/secpolgenerate -o -e /proc/boot/secpol.bin'; then
  T_DRIVE="-T drive_t"; T_GUARD="-T guard_t"; T_AI="-T ai_t"
  echo "target uses QNX security policies: drive_t, guard_t, ai_t"
else
  T_DRIVE=""; T_GUARD=""; T_AI=""
  echo "target without security policies: the AI can reach the motors (try key b)"
fi
tools/tssh "cd /tmp && (nohup on $T_DRIVE ./drive --connect 10.0.2.2:47002 --prio ${DRIVE_PRIO:-75} > /tmp/drive.log 2>&1 &)"
tools/tssh "cd /tmp && (nohup on $T_GUARD ./guard --drive --prio ${GUARD_PRIO:-70} --rules /tmp/rules.conf --blackbox /tmp/blackbox.log > /tmp/guard.log 2>&1 &)"
tools/tssh "cd /tmp && cat > bw_supervisor <<'EOF'
#!/bin/sh
# restart the planner whenever it dies (the process shows up as "sh": keep our pid to stop it)
echo \$\$ > /tmp/bw_supervisor.pid
while true; do on $T_AI -p ${PLANNER_PRIO:-10} ./planner /tmp/blackwing_waypoints.txt >> /tmp/planner.log 2>&1; sleep 1; done
EOF
chmod +x bw_supervisor && (nohup ./bw_supervisor > /dev/null 2>&1 &)"
cleanup() { tools/tssh "$STOP_ALL" 2>/dev/null || true; }
trap cleanup EXIT
if [[ " $* " == *" --headless "* ]]; then
  "$PY" sim/arm_cell.py --guard listen:47002 --planner qnx "$@"
elif [[ " $* " == *" --viewer "* ]]; then
  "$MJPY" sim/arm_cell.py --guard listen:47002 --planner qnx
else
  [[ -z "$NO_BROWSER" ]] && (sleep 3; open "http://127.0.0.1:8765") &
  "$PY" sim/web_ui.py --guard listen:47002 --planner qnx
fi
