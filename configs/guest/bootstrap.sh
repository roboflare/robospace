#!/bin/bash
# Bring up vcan, the IMU pty, and a virtual Xbox pad inside the simulated RDK X5.
set -u
HOST="${1:-10.0.2.2}"
CAN_PORT="${2:-8772}"
IMU_PORT="${3:-8773}"
JOY_PORT="${4:-8774}"
export DEBIAN_FRONTEND=noninteractive
# Serial login is a real TTY. Give it a usable size so `ls`, editors and
# full-screen tools wrap like a normal Ubuntu console.
for dev in /dev/ttyAMA0 /dev/console; do
  stty -F "$dev" rows 32 cols 120 2>/dev/null || true
done
# The host enlarges the cloud-image qcow2 before boot. Grow `/` so ROS 2 and
# `roboparty_deploy` have room; a full 2 GiB root cannot even create a clone.
# growpart writes a temp dir, so keep that off a full root filesystem.
export TMPDIR=/dev/shm
root_src=$(findmnt -n -o SOURCE / || true)
case "$root_src" in
  /dev/vd[a-z][0-9]*)
    disk=${root_src%%[0-9]*}
    part=${root_src##*[!0-9]}
    growpart "$disk" "$part" || true
    resize2fs "$root_src" || true
    ;;
esac
apt-get update
apt-get install -y python3 socat can-utils iproute2 kmod || true
modprobe can || true
modprobe vcan || true
modprobe uinput || true
modprobe joydev || true
chmod 666 /dev/uinput 2>/dev/null || true
for index in 0 1 2 3; do
  ip link add "can${index}" type vcan 2>/dev/null || true
  ip link set "can${index}" up || true
done
python3 /var/lib/robospace/can_relay.py "$HOST" "$CAN_PORT" &
python3 /var/lib/robospace/joy_relay.py "$HOST" "$JOY_PORT" &
if command -v socat >/dev/null; then
  socat TCP:"${HOST}:${IMU_PORT}",forever,interval=2,reuseaddr \
    PTY,link=/dev/ttyUSB0,raw,echo=0,mode=666 &
fi
echo "robospace guest bridge ready"
