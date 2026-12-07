#!/bin/bash
# The Blackwing QNX 8.0 target: an aarch64le QEMU image built with security policies.
#
#   tools/blackwing_target.sh build            mkqnximage --secpol=open (in the SDP build container)
#   tools/blackwing_target.sh boot             start it in QEMU (hvf if a patched QEMU is installed,
#                                              else TCG), ssh on 127.0.0.1:2224
#   tools/blackwing_target.sh stop
#   tools/blackwing_target.sh policy enforce   compile secpol/blackwing.pol, install it, restart:
#                                              ai_t, guard_t and drive_t get only what it grants
#   tools/blackwing_target.sh policy observe   same policy, but the three types unrestricted (what
#                                              a system without the policy does: the AI can reach
#                                              the motors). secpolgenerate still logs everything.
#
# The image lives in $BW_HOME/targets/blackwing (BW_HOME default ~/.blackwing). Toolchain: QNX SDP 8.0
# in ~/qnx800, run inside a Linux container named $QNX_SDK_CONTAINER (default "qnx-sdk", Apple container).
# QEMU from Homebrew.
# --secpol=open: the system runs secpolgenerate, which reads its configuration and the base policy
# from /data/var/secpol/ at boot, so the policy can change without rebuilding the image.
set -e
cd "$(dirname "$0")/.."
BW_HOME="${BW_HOME:-$HOME/.blackwing}"   # target image, build dir, ssh key (no spaces: the QNX tools dislike them)
BW_SSH_KEY="${BW_SSH_KEY:-$BW_HOME/ssh/id_ed25519}"
QNX_SDK_CONTAINER="${QNX_SDK_CONTAINER:-qnx-sdk}"   # Linux container with QNX SDP 8.0 in ~/qnx800
T="$BW_HOME/targets/blackwing"
# Not "qemu.pid": other QEMU launchers may take that file for the leftover of a crash and stop
# the QEMU it names.
PIDFILE="$T/blackwing-qemu.pid"
O="$T/output"
PORT=2224
BUILD="$BW_HOME/tmp/blackwing"
ssh_t() {
  ssh -i "$BW_SSH_KEY" -p $PORT -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
    -o LogLevel=ERROR -o ConnectTimeout=5 -o BatchMode=yes root@127.0.0.1 "$@"
}
scp_t() {
  local dest="${@: -1}"; set -- "${@:1:$#-1}"
  scp -O -i "$BW_SSH_KEY" -P $PORT -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
    -o LogLevel=ERROR -o BatchMode=yes "$@" "root@127.0.0.1:$dest"
}

boot() {
  if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then echo "already running"; return; fi
  # Hardware acceleration (hvf) with a QEMU patched for QNX on hvf, when installed (BW_QEMU_HVF):
  # QNX runs on the Mac's own CPU and the timing numbers mean something. BW_TCG=1: emulated CPU.
  local HVF_QEMU="${BW_QEMU_HVF:-$BW_HOME/qemu-hvf/bin/qemu-system-aarch64}" QEMU MACHINE
  if [ -x "$HVF_QEMU" ] && [ -z "$BW_TCG" ]; then
    QEMU="$HVF_QEMU"; MACHINE="-accel hvf,kernel-irqchip=off -machine virt,gic-version=3 -cpu host"
    echo "QEMU: hardware-accelerated (hvf)"
  else
    QEMU=qemu-system-aarch64; MACHINE="-machine virt,gic-version=2 -cpu cortex-a57"
    echo "QEMU: emulated CPU (TCG)"
  fi
  echo "$MACHINE" > "$T/accel"
  # shellcheck disable=SC2086
  "$QEMU" $MACHINE -smp 2 -m 1024M \
    -drive file="$O/disk-qemu",format=raw,if=none,id=drv0 -device virtio-blk-device,drive=drv0 \
    -netdev user,id=net0,hostfwd=tcp:127.0.0.1:$PORT-:22 \
    -device virtio-net-device,netdev=net0 -object rng-random,filename=/dev/urandom,id=rng0 \
    -device virtio-rng-device,rng=rng0 -kernel "$O/ifs.bin" -display none \
    -serial file:"$T/serial.log" -monitor none -pidfile "$PIDFILE" -daemonize
  printf "booting QNX"
  for _ in $(seq 1 60); do
    if ssh_t true 2>/dev/null; then echo; ssh_t uname -a; return; fi
    printf "."; sleep 2
  done
  echo; echo "no ssh after 2 minutes: see $T/serial.log"; exit 1
}

stop() {
  ssh_t sync 2>/dev/null || true   # QEMU is killed, not shut down: flush the QNX file systems first
  [ -f "$PIDFILE" ] && kill "$(cat "$PIDFILE")" 2>/dev/null || true
  sleep 1
}

case "$1" in
build)
  mkdir -p "$T"
  cat > "$T/target.json" <<EOF
{ "cpus" : 2, "id" : "blackwing", "memoryMB" : 1024, "name" : "Blackwing (secpol)", "sshPort" : $PORT }
EOF
  container exec "$QNX_SDK_CONTAINER" /bin/bash -c "source $HOME/qnx800/qnxsdp-env.sh >/dev/null && cd $T && \
    mkqnximage --force --type=qemu --arch=aarch64le --hostname=blackwing \
      --ssh-ident=$BW_SSH_KEY.pub --secpol=open"
  ;;
boot) boot ;;
stop) stop ;;
policy)
  mode="${2:-enforce}"
  mkdir -p "$BUILD"
  cp secpol/blackwing.pol "$BUILD/"
  container exec "$QNX_SDK_CONTAINER" /bin/bash -c "source $HOME/qnx800/qnxsdp-env.sh >/dev/null && cd $BUILD && \
    secpolcompile -o blackwing.bin blackwing.pol"
  if [ "$mode" = enforce ]; then cp secpol/secpolgenerate.config "$BUILD/config"
  elif [ "$mode" = observe ]; then grep -v ' restricted$' secpol/secpolgenerate.config > "$BUILD/config"
  else echo "policy enforce|observe"; exit 2; fi
  scp_t "$BUILD/blackwing.bin" /data/var/secpol/secpol.bin
  scp_t "$BUILD/config" /data/var/secpol/config
  echo "policy installed ($mode), restarting the target"
  stop
  boot
  ;;
*) sed -n 2,17p "$0"; exit 2 ;;
esac
