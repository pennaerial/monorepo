#!/usr/bin/env bash
# Builds the Pi base image from the official Ubuntu 24.04 server image.
# Run as root on arm64 Ubuntu:
#   image/build.sh <pennair binary> <output.img.xz>
# Writes <output.img.xz>.part0, .part1, ... and <output.img.xz>.sha256.
set -euo pipefail

UBUNTU="ubuntu-24.04.5-preinstalled-server-arm64+raspi.img"
UBUNTU_SHA256="b23371a5c8d02f612c26e7c18cacb81c5a48f968c7c66a2645391320aa94351e"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PENNAIR="$(realpath "$1")"
OUT="$(realpath "$2")"

work="$(mktemp -d)"
cd "$work"

curl -fL -o "$UBUNTU.xz" "https://cdimage.ubuntu.com/releases/24.04/release/$UBUNTU.xz"
echo "$UBUNTU_SHA256  $UBUNTU.xz" | sha256sum -c
xz -d "$UBUNTU.xz"

# The stock image has almost no free space, so grow it to fit ROS and the build tools.
truncate -s +6G "$UBUNTU"
loop="$(losetup --find --show --partscan "$UBUNTU")"
growpart "$loop" 2
e2fsck -fy "${loop}p2"
resize2fs "${loop}p2"

root="$work/root"
mkdir "$root"
mount "${loop}p2" "$root"
# the stock root filesystem doesn't have this folder until first boot
mkdir -p "$root/boot/firmware"
mount "${loop}p1" "$root/boot/firmware"
for dir in dev dev/pts proc sys; do
	mount --bind "/$dir" "$root/$dir"
done

# DNS for the chroot. The image's resolv.conf is a symlink to this path.
mkdir -p "$root/run/systemd/resolve"
cp /etc/resolv.conf "$root/run/systemd/resolve/stub-resolv.conf"

# Stop apt from starting services inside the chroot.
printf '#!/bin/sh\nexit 101\n' >"$root/usr/sbin/policy-rc.d"
chmod +x "$root/usr/sbin/policy-rc.d"

install -m 755 "$PENNAIR" "$root/usr/local/bin/pennair"
cp "$HERE/../monorepo.toml" "$root/tmp/monorepo.toml"

# Everything monorepo.toml lists for prod.
chroot "$root" /bin/bash -e <<'EOF'
export DEBIAN_FRONTEND=noninteractive
pennair --manifest /tmp/monorepo.toml deps sync --prod
apt-get clean
# Laptops send their locale over ssh, usually en_US.UTF-8, and bash warns
# on every command if it isn't installed.
locale-gen en_US.UTF-8
EOF

cp -a "$HERE/rootfs/." "$root/"

# cloud-init copies /etc/skel into penn's home on first boot.
cat >>"$root/etc/skel/.bashrc" <<'EOF'

# pennair
export PENNAIR_MONOREPO_PATH="$HOME/monorepo"
export PENNAIR_ROS_WS_PATH="$PENNAIR_MONOREPO_PATH/ros_ws"
# the drone's ROS domain, which uav_hardware.launch.py also uses: 6 on air-06
case "$(hostname)" in
air-[0-9][0-9]) export ROS_DOMAIN_ID=$((10#$(hostname | cut -d- -f2))) ;;
esac
source /opt/ros/jazzy/setup.bash
# built by `pennair push`
if [ -f "$PENNAIR_ROS_WS_PATH/install/setup.bash" ]; then
	source "$PENNAIR_ROS_WS_PATH/install/setup.bash"
fi
EOF

# TODO: keep the config.txt and cmdlin.txt file committed
# Free the serial ports for PX4, and turn on the camera.
# GPIO14/15 carry DDS (/dev/ttyAMA0) and GPIO12/13 carry MAVLink. The same pins are
# different UARTs on a Pi 4 and a Pi 5: UART5 (/dev/ttyAMA5) or UART4 (/dev/ttyAMA4).
sed -i 's/console=serial0,115200 //' "$root/boot/firmware/cmdline.txt"
cat >>"$root/boot/firmware/config.txt" <<'EOF'

# pennair
camera_auto_detect=0
dtoverlay=imx219

[pi4]
enable_uart=1
dtoverlay=disable-bt
dtoverlay=uart5

[pi5]
dtoverlay=uart0-pi5
dtoverlay=uart4-pi5

[all]
EOF

rm -rf "$root/usr/sbin/policy-rc.d" "$root/run/systemd" "$root/root/.cache" \
	"$root"/tmp/* "$root"/var/lib/apt/lists/*
# Deleted files leave their data in the free space. Trimming zeroes it so it compresses away.
fstrim "$root"
umount -R "$root"
losetup -d "$loop"

# GitHub rejects release files over 2 GiB, so the compressed image is cut into parts.
# `pennair flash` joins them with cat. The .sha256 file lists the parts in order.
xz -T0 -c "$UBUNTU" | split -b 1900M -d -a 1 - "$OUT.part"
(cd "$(dirname "$OUT")" && sha256sum "$(basename "$OUT")".part* >"$OUT.sha256")
ls -lh "$OUT".part*
