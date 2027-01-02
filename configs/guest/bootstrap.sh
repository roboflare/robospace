#!/bin/bash
# Bring up the Kvaser PCI CAN links, the IMU pty, a virtual Xbox pad
# and the host depth bridge inside the simulated RDK X5.
set -u
HOST="${1:-10.0.2.2}"
CAN_PORT="${2:-8772}"
IMU_PORT="${3:-8773}"
JOY_PORT="${4:-8774}"
CAN_BITRATE="${5:-1000000}"
IMU_BAUD="${6:-921600}"
DEPTH_PORT="${7:-8775}"
export DEBIAN_FRONTEND=noninteractive
# Ubuntu cloud images start unattended-upgrades after boot and hold
# /var/lib/dpkg/lock-frontend. Interactive `apt` then prints
# "Waiting for cache lock" and can fail. This guest is a lab board, so
# turn automatic upgrades off and let apt wait if dpkg is still busy.
disable_auto_upgrades() {
  mkdir -p /etc/apt/apt.conf.d
  cat >/etc/apt/apt.conf.d/99robospace-apt <<'EOF'
APT::Periodic::Enable "0";
APT::Periodic::Update-Package-Lists "0";
APT::Periodic::Download-Upgradeable-Packages "0";
APT::Periodic::Unattended-Upgrade "0";
DPkg::Lock::Timeout "1800";
EOF
  systemctl stop apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true
  systemctl disable apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true
  systemctl mask apt-daily.service apt-daily-upgrade.service >/dev/null 2>&1 || true
  systemctl stop unattended-upgrades.service >/dev/null 2>&1 || true
  systemctl disable unattended-upgrades.service >/dev/null 2>&1 || true
}
disable_auto_upgrades
# Cloud images wait on LABEL=UEFI and serial-getty@ttyAMA0. Under TCG those
# device jobs can expire and drop systemd into emergency mode, so the serial
# console never reaches login: and SSH stays down.
if [ -f /etc/fstab ]; then
  sed -i 's/^LABEL=UEFI/# LABEL=UEFI/' /etc/fstab || true
fi
mkdir -p /etc/systemd/system.conf.d
cat >/etc/systemd/system.conf.d/99robospace.conf <<'EOF'
[Manager]
DefaultTimeoutStartSec=300s
DefaultDeviceTimeoutSec=300s
EOF
systemctl enable serial-getty@ttyAMA0 >/dev/null 2>&1 || true
systemctl start serial-getty@ttyAMA0 >/dev/null 2>&1 || true
# Serial login is a real TTY. Give it a usable size so `ls`, editors and
# full-screen tools wrap like a normal Ubuntu console. After the page opens,
# the host sets `/dev/ttyAMA0` to the visible console rows and columns.
# Leave a size the page already applied; cloud-init can finish after login.
for dev in /dev/ttyAMA0 /dev/console; do
  size=$(stty -F "$dev" size 2>/dev/null || true)
  rows=${size%% *}
  cols=${size##* }
  if [ -z "$rows" ] || [ "$rows" = "0" ] || [ -z "$cols" ] || [ "$cols" = "0" ]; then
    stty -F "$dev" rows 32 cols 120 2>/dev/null || true
  fi
done
# Gitee returns HTTP 400 (`reject by [gitee]`) when libcurl advertises HTTP/2.
# Keep git on HTTP/1.1 so `git clone https://gitee.com/bangeek/roboparty_deploy.git`
# works in this guest. Write `/etc/gitconfig` even before git is installed.
if ! grep -qs 'version = HTTP/1.1' /etc/gitconfig 2>/dev/null; then
  if command -v git >/dev/null 2>&1; then
    git config --system http.version HTTP/1.1 || true
  else
    printf '\n[http]\n\tversion = HTTP/1.1\n' >>/etc/gitconfig
  fi
fi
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
stamp=/var/lib/robospace/packages.stamp
kernel=$(uname -r)
apt_get() {
  timeout 180 apt-get -o DPkg::Lock::Timeout=1800 -o Acquire::Retries=3 "$@"
}
# Prefer a reachable Ubuntu ports mirror. Direct ports.ubuntu.com is often
# too slow for the first guest boot under TCG.
if [ -f /etc/apt/sources.list ]; then
  sed -i 's|http://ports.ubuntu.com/ubuntu-ports|http://mirrors.aliyun.com/ubuntu-ports|g' /etc/apt/sources.list || true
  sed -i 's|http://ports.ubuntu.com/ubuntu-ports|http://mirrors.aliyun.com/ubuntu-ports|g' /etc/apt/sources.list.d/*.list 2>/dev/null || true
fi
if [ ! -f "$stamp" ]; then
  apt_get update || echo "apt-get update timed out or failed" >&2
  apt_get install -y python3 socat can-utils iproute2 kmod || true
  # Jammy cloud images ship linux-modules, which has SocketCAN core but not
  # kvaser_pci.ko. That driver lives in linux-modules-extra for the running kernel.
  if ! modinfo kvaser_pci >/dev/null 2>&1; then
    # Extra modules trigger a kernel postinst that rebuilds initramfs.
    # The PCI CAN driver is loaded after boot, so skip that rebuild and keep
    # first boot short.
    conf=/etc/initramfs-tools/update-initramfs.conf
    backup=
    if [ -f "$conf" ]; then
      backup=$(mktemp)
      cp "$conf" "$backup"
      if grep -q '^update_initramfs=' "$conf"; then
        sed -i 's/^update_initramfs=.*/update_initramfs=no/' "$conf"
      else
        echo 'update_initramfs=no' >>"$conf"
      fi
    fi
    timeout 600 apt-get -o DPkg::Lock::Timeout=1800 -o Acquire::Retries=3 install -y "linux-modules-extra-${kernel}" || echo "linux-modules-extra-${kernel} install failed" >&2
    if [ -n "$backup" ]; then
      mv "$backup" "$conf"
    fi
  fi
  if modinfo kvaser_pci >/dev/null 2>&1; then
    touch "$stamp"
  fi
fi
# Ubuntu cloud images have no ROS 2 apt source. Official RDK OS images
# already ship TROS / ROS 2 Humble, so RoboParty's
# `sudo apt install -y ros-humble-joy` works there. This guest is Ubuntu
# 22.04, so the matching packages are Humble. packages.ros.org still
# publishes the archive key that expired in 2025; fetch the current key
# and then add the Humble repository.
ros_key_current() {
  key=$1
  [ -f "$key" ] || return 1
  expiry=$(gpg --show-keys --with-colons "$key" 2>/dev/null | awk -F: '$1 == "pub" { print $7; exit }')
  now=$(date +%s)
  [ -n "$expiry" ] && [ "$expiry" -gt "$now" ]
}
fetch_ros_key() {
  dest=/usr/share/keyrings/ros-archive-keyring.gpg
  tmp=$(mktemp)
  for url in \
    https://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
    https://mirrors.ustc.edu.cn/rosdistro/ros.key \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
  do
    if curl -fsSL --max-time 30 "$url" -o "$tmp" && ros_key_current "$tmp"; then
      mkdir -p /usr/share/keyrings
      mv "$tmp" "$dest"
      chmod 644 "$dest"
      return 0
    fi
  done
  rm -f "$tmp"
  return 1
}
setup_ros_apt() {
  if apt-cache show ros-humble-joy >/dev/null 2>&1; then
    return 0
  fi
  if ! ros_key_current /usr/share/keyrings/ros-archive-keyring.gpg; then
    fetch_ros_key || return 1
  fi
  mkdir -p /etc/apt/sources.list.d
  printf 'deb [arch=%s signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main\n' \
    "$(dpkg --print-architecture)" >/etc/apt/sources.list.d/ros2.list
  if ! apt_get update; then
    # Keep Ubuntu apt usable if the ROS index cannot be fetched.
    rm -f /etc/apt/sources.list.d/ros2.list
    return 1
  fi
}
modprobe can || true
modprobe can-dev || true
modprobe sja1000 || true
if ! modprobe kvaser_pci; then
  echo "kvaser_pci driver missing; can0-can3 will not appear until linux-modules-extra is installed" >&2
fi
modprobe uinput || true
modprobe joydev || true
chmod 666 /dev/uinput 2>/dev/null || true
# `ip link show type can` matches rtnl kind `can`. A leftover vcan named
# can0 would hide the PCI controller and leave that listing empty.
for index in 0 1 2 3; do
  name="can${index}"
  if [ -e "/sys/class/net/${name}" ] && [ ! -e "/sys/class/net/${name}/device" ]; then
    ip link delete "$name" || true
  fi
done
for index in 0 1 2 3; do
  name="can${index}"
  waited=0
  while [ ! -e "/sys/class/net/${name}/device" ] && [ "$waited" -lt 50 ]; do
    waited=$((waited + 1))
    sleep 0.1
  done
  ip link set "$name" down || true
  ip link set "$name" type can bitrate "$CAN_BITRATE" || true
  # The SJA1000 default qlen of 10 drops a burst of Damiao feedback.
  ip link set "$name" txqueuelen 1000 || true
  ip link set "$name" up || true
done
if ! ip -details link show type can 2>/dev/null | grep -q 'can0'; then
  echo "can0-can3 are not kind can; kvaser_pci is not bound" >&2
fi
start_relay() {
  name=$1
  shift
  pidfile="/run/robospace-${name}.pid"
  if [ -f "$pidfile" ] && kill -0 "$(cat "$pidfile")" 2>/dev/null; then
    return
  fi
  "$@" &
  echo $! >"$pidfile"
}
start_relay can python3 /var/lib/robospace/can_relay.py "$HOST" "$CAN_PORT"
start_relay joy python3 /var/lib/robospace/joy_relay.py "$HOST" "$JOY_PORT"
start_relay depth python3 /var/lib/robospace/depth_relay.py "$HOST" "$DEPTH_PORT"
if command -v socat >/dev/null; then
  start_relay imu socat TCP:"${HOST}:${IMU_PORT}",forever,interval=2,reuseaddr \
    PTY,link=/dev/ttyUSB0,raw,echo=0,mode=666,ispeed="${IMU_BAUD}",ospeed="${IMU_BAUD}"
  stty -F /dev/ttyUSB0 "${IMU_BAUD}" 2>/dev/null || true
fi
# ROS apt can take a long time on first boot. Bring CAN up first so
# `ip -details link show type can` already lists can0-can3.
setup_ros_apt || true
unit=/etc/systemd/system/robospace-guest.service
cat >"$unit" <<EOF
[Unit]
Description=robospace guest CAN, IMU, depth and gamepad bridges
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/var/lib/robospace/bootstrap.sh ${HOST} ${CAN_PORT} ${IMU_PORT} ${JOY_PORT} ${CAN_BITRATE} ${IMU_BAUD} ${DEPTH_PORT}

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload || true
systemctl enable robospace-guest.service || true
echo "robospace guest bridge ready"
