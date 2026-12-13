#!/usr/bin/env bash
# Jetson Orin Nano Super setup for the humanoid (JetPack 7.2.x, Ubuntu 24.04). Safe to re-run.
#
# From the PC (WSL), after a fresh install + key login (`ssh jetson`):
#   rsync -a ~/humanoid/jetson/setup/ jetson:~/jetson/ && ssh jetson 'sudo bash ~/jetson/setup_jetson.sh'      # all steps
#   ssh jetson 'sudo bash ~/jetson/setup_jetson.sh ch341'                                               # one step
#
# Steps:
#   base     build tools, DKMS, Python venv support, CAN/USB utils; user into dialout (serial adapters)
#   ch341    build + install the CH340 USB-serial driver with DKMS (NVIDIA's kernel lacks it; the motor adapter is one)
#   jetpack  NVIDIA's AI stack: CUDA, cuDNN, TensorRT, VPI, ... (apt nvidia-jetpack, ~160 packages)
#   robot    ~/robstride tools dir + ~/robot-venv (pyserial, numpy) for the bench tools
#   tune     no desktop at boot, NVIDIA's unused DHCP/DNS services off, power mode MAXN_SUPER (may REBOOT to apply)
# Not done here: extra partitions (partition_sd.sh), zram/swap.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
U="${SUDO_USER:-$(id -un)}"
H="$(getent passwd "$U" | cut -d: -f6)"
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
export DEBIAN_FRONTEND=noninteractive

step_base() {
  apt-get update -qq
  apt-get install -y -qq build-essential dkms git curl htop tmux python3-venv python3-pip python3-dev can-utils usbutils v4l-utils
  usermod -aG dialout "$U"
  # Ubuntu's braille daemon grabs CH340 adapters on some installs; it is not wanted on a robot.
  if dpkg -s brltty >/dev/null 2>&1; then apt-get purge -y -qq brltty; fi
  echo "base: ok ($U in dialout from next login)"
}

step_ch341() {
  local ver=6.8.12 src=/usr/src/ch341-6.8.12
  mkdir -p "$src"
  cp "$HERE/ch341/ch341.c" "$HERE/ch341/Makefile" "$HERE/ch341/dkms.conf" "$src/"
  # (grep -q under pipefail can kill the writer with SIGPIPE: match on captured output instead)
  [[ "$(dkms status ch341)" == *"ch341/$ver"* ]] || dkms add -m ch341 -v "$ver"
  dkms build -m ch341 -v "$ver" -k "$(uname -r)" || { tail -40 /var/lib/dkms/ch341/$ver/build/make.log; exit 1; }
  dkms install -m ch341 -v "$ver" -k "$(uname -r)" --force
  modprobe ch341
  [[ "$(lsmod)" == *$'\nch341 '* ]] || { echo "ch341: NOT loaded"; exit 1; }
  echo "ch341: loaded ($(modinfo -F filename ch341))"
}

step_jetpack() {
  apt-get update -qq
  apt-get install -y nvidia-jetpack
  apt-get clean   # the downloaded .debs are ~7 GB
  echo "jetpack: $(dpkg-query -W -f='${Version}' nvidia-jetpack)"
}

step_robot() {
  sudo -u "$U" mkdir -p "$H/robstride"
  [ -d "$H/robot-venv" ] || sudo -u "$U" python3 -m venv "$H/robot-venv"
  sudo -u "$U" "$H/robot-venv/bin/pip" install -q --upgrade pip pyserial numpy
  echo "robot: $H/robot-venv ($("$H/robot-venv/bin/python" -c 'import serial, numpy; print("pyserial", serial.__version__, "numpy", numpy.__version__)'))"
}

step_tune() {
  # The builder 2026-12-04: no desktop needed. With the desktop on, gdm grabs the GPU ~4 ms before nvpmodel.service runs and
  # the power mode silently fails to apply on some boots ("Golden image context is already created ... reboot required").
  systemctl set-default multi-user.target
  # NVIDIA's own preset (/etc/systemd/system-preset/90-jetson.preset) wants these off; they fail every boot (no config).
  # Not removed: the USB-C device-mode network (192.168.55.1) runs the dhcpd binary from isc-dhcp-server itself.
  systemctl disable --now dnsmasq isc-dhcp-server isc-dhcp-server6 2>/dev/null || true
  systemctl reset-failed
  # The builder 2026-12-04: no power cap on the bench (MAXN_SUPER = mode 2). On battery, consider 25W: nvpmodel -m 1
  if [ "$(nvpmodel -q 2>/dev/null | sed -n 2p)" != 2 ]; then
    echo "tune: switching to MAXN_SUPER; nvpmodel may reboot the Jetson now"
    echo YES | nvpmodel -m 2
  fi
  echo "tune: $(systemctl get-default), power mode $(nvpmodel -q 2>/dev/null | head -1)"
}

steps=("$@")
[ ${#steps[@]} -gt 0 ] || steps=(base ch341 jetpack robot tune)
for s in "${steps[@]}"; do
  echo "=== $s"
  "step_$s"
done
echo "=== done: ${steps[*]}"
