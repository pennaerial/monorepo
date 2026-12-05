# Ethernet, Mesh, and SSH

Every Pi's addresses end in its number. For example, `air-09` is `192.168.50.9`
on Ethernet and `10.10.0.9` on the mesh. A laptop is `.254` on both.

## Ethernet

Connect the Pi to your laptop with an Ethernet cable, then connect using your
Pi's name (e.g. `air-09`):

```bash
ssh penn@air-09.local    # or ssh penn@192.168.50.9
```

The password is `123`. The Pi gives your laptop `192.168.50.254` when you plug in.

**Only plug a Pi's Ethernet into a laptop or a switch with nothing but Pis on it.**
The Pi hands out addresses on that port, which disrupts other networks.

If the laptop doesn't get an address, set it by hand.

Linux, replacing `<adapter>` with the wired interface from `ip -br link` (likely `eth0`):

```bash
sudo ip addr add 192.168.50.254/24 dev <adapter>
```

macOS: **System Settings → Network → your Ethernet adapter → Details → TCP/IP**.
Set **Configure IPv4** to **Manually**, IP address `192.168.50.254`, subnet mask
`255.255.255.0`, and leave Router blank.

## Mesh

A Pi joins the mesh by itself when its USB Wi-Fi adapter is plugged in.

A Linux laptop needs a mesh-capable USB Wi-Fi adapter (e.g. the MediaTek MT7612U
the Pis use) and `iw` (`sudo apt install iw`). Save this script as `~/mesh-up.sh`
and make it executable with `chmod +x ~/mesh-up.sh`:

```bash
#!/bin/bash
# Joins the drones' 802.11s mesh from a laptop, on a USB Wi-Fi adapter (wlx*),
# and routes it with batman-adv. Laptop version of /usr/local/bin/pennair-mesh on the Pis.
#
#   ~/mesh-up.sh            join on the first wlx* adapter
#   ~/mesh-up.sh wlxAABB..  join on a specific adapter
#   ~/mesh-up.sh down       leave the mesh and hand the adapter back to NetworkManager
#
# The laptop is 10.10.0.254, the address the Pis expect. Set MESH_IP to use another.
set -e

MESH_IP="${MESH_IP:-10.10.0.254}"

if [[ $EUID -ne 0 ]]; then
    exec sudo MESH_IP="$MESH_IP" "$0" "$@"
fi

if ! command -v iw > /dev/null; then
    echo "iw is not installed. Run: sudo apt install iw" >&2
    exit 1
fi

find_adapter() {
    local dev
    for dev in /sys/class/net/wlx*; do
        [[ -e "$dev" ]] && basename "$dev" && return
    done
    return 1
}

if [[ "$1" == "down" ]]; then
    WIFI="${2:-$(find_adapter || true)}"
    ip link del bat0 2> /dev/null || true
    if [[ -n "$WIFI" ]]; then
        iw dev "$WIFI" mesh leave 2> /dev/null || true
        ip link set "$WIFI" down
        iw dev "$WIFI" set type managed
        ip link set "$WIFI" mtu 1500
        nmcli device set "$WIFI" managed yes 2> /dev/null || true
    fi
    echo "Left the mesh."
    exit 0
fi

WIFI="${1:-$(find_adapter || true)}"
if [[ -z "$WIFI" ]]; then
    echo "No USB Wi-Fi adapter found (looked for wlx*). Plug one in and try again." >&2
    exit 1
fi
echo "Joining rosmesh on $WIFI as $MESH_IP"

# NetworkManager would otherwise put the adapter back in managed mode.
nmcli device set "$WIFI" managed no 2> /dev/null || true
modprobe batman-adv

iw reg set US
ip link set "$WIFI" down
iw dev "$WIFI" set type mp
ip link set "$WIFI" mtu 1532
ip link set "$WIFI" up
# Leave first so running this twice works.
iw dev "$WIFI" mesh leave 2> /dev/null || true
iw dev "$WIFI" mesh join rosmesh freq 5745 HT20  # 5 GHz channel 149, like the Pis
iw dev "$WIFI" set mesh_param mesh_fwding 0

ip link show bat0 > /dev/null 2>&1 || ip link add bat0 type batadv
ip link set "$WIFI" master bat0
ip link set bat0 up
ip addr replace "${MESH_IP}/24" dev bat0

# Give the drones a few seconds to peer, then show who is in range.
sleep 4
PEERS=$(iw dev "$WIFI" station dump | grep -c '^Station' || true)
echo "On the mesh. $PEERS drone(s) in range. Try: ping 10.10.0.4"
```

Join the mesh, on the first USB Wi-Fi adapter it finds. It asks for your sudo password:

```bash
~/mesh-up.sh
```

If a second laptop joins, give it a different address (e.g. `10.10.0.253`):

```bash
MESH_IP=10.10.0.253 ~/mesh-up.sh
```

To check the mesh, ping a Pi that's powered on with its adapter plugged in
(e.g. `air-09`):

```bash
ping -c 4 10.10.0.9
```

The laptop stays on the mesh until it reboots, the adapter is unplugged, or you
run `~/mesh-up.sh down`, which hands the adapter back to NetworkManager.

## Sharing the laptop's internet

A Pi uses its own Wi-Fi for internet if it has one. Otherwise it sends internet
traffic to the laptop at `.254`, over Ethernet first and then the mesh. To make
your Linux laptop pass that traffic on:

```bash
pennair gateway on
```

When you're done sharing the laptop's internet, turn forwarding off:

```bash
pennair gateway off
```
