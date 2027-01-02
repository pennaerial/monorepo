#!/usr/bin/env bash
# Laptop side of image/rootfs/usr/local/bin/pennair-mesh.
# The CLI passes --adapter as the second script argument.
set -euo pipefail
export LC_ALL=C

MESH_ID="rosmesh"
FREQUENCY="${MESH_FREQ:-5745}"
WIDTH="HT20"
MESH_IP="${MESH_IP:-10.10.0.254}"
COUNTRY="US"
ACTION="${1:-}"
IFACE="${2:-}"

die() {
    printf '%s\n' "$*" >&2
    exit 1
}

(( EUID == 0 )) || die "Run with sudo or use pennair mesh."
[[ $# -le 2 && ( $ACTION == up || $ACTION == down ) ]] \
    || die "Usage: pennair mesh {up|down} [--adapter <interface>]"

for cmd in iw ip awk grep; do
    command -v "$cmd" >/dev/null || die "Missing $cmd. Run pennair deps sync --dev."
done

# Use the supplied interface, or detect a single wlx* adapter.
if [[ -z "$IFACE" ]]; then
    devices=$(iw dev)
    mapfile -t adapters < <(awk '$1 == "Interface" && $2 ~ /^wlx/ {print $2}' <<< "$devices")
    case ${#adapters[@]} in
        0) [[ "$ACTION" == down ]] || die "No wlx* Wi-Fi adapter found. Plug in the adapter." ;;
        1) IFACE="${adapters[0]}" ;;
        *)
            printf 'Available adapters:\n' >&2
            printf '  %s\n' "${adapters[@]}" >&2
            die "Choose one: pennair mesh $ACTION --adapter <interface>"
            ;;
    esac
fi

MASTER=""
if [[ -n "$IFACE" ]]; then
    [[ "$IFACE" == wlx* ]] || die "Expected a wlx* interface name."
    INFO=$(iw dev "$IFACE" info) || die "Wi-Fi interface not found: $IFACE"
    MASTER=$(readlink "/sys/class/net/$IFACE/master" || true)
    [[ -z "$MASTER" || "${MASTER##*/}" == bat0 ]] || die "$IFACE belongs to another network."
fi

# Check an existing bat0 before making changes.
if BAT_INFO=$(ip -d link show dev bat0 2>/dev/null); then
    grep -qw batadv <<< "$BAT_INFO" || die "bat0 exists but is not a batman-adv interface."
    ports=$(ip -o link show master bat0 | awk -F '[:@ ]+' '{print $2}')
    if [[ -n "$ports" && "$ports" != "$IFACE" && ( "$ACTION" == up || -z "$MASTER" ) ]]; then
        if [[ "$ports" == wlx* && "$ports" != *$'\n'* ]]; then
            die "Run 'pennair mesh down --adapter $ports' before switching adapters."
        fi
        die "Another adapter is using bat0: $ports"
    fi
fi

set_managed() {
    if command -v nmcli >/dev/null && nmcli general status >/dev/null 2>&1; then
        nmcli device set "$1" managed "$2"
    fi
}

restore_adapter() {
    if [[ -L "/sys/class/net/$IFACE/master" ]]; then
        ip link set dev "$IFACE" nomaster
    fi
    iw dev "$IFACE" mesh leave 2>/dev/null || true
    ip link set dev "$IFACE" down
    iw dev "$IFACE" set type managed
    ip link set dev "$IFACE" mtu 1500
    set_managed "$IFACE" yes
}

# Leave pre-existing and shared batman-adv interfaces intact.
cleanup_bat0() {
    [[ -e /sys/class/net/bat0 ]] || return 0
    local ports
    ports=$(ip -o link show master bat0) || return 1
    [[ -z "$ports" ]] || return 0
    if [[ $(< /sys/class/net/bat0/ifalias) == pennair-mesh ]]; then
        ip link del dev bat0
    else
        ip -4 address flush dev bat0 label bat0:pennair
    fi
}

if [[ "$ACTION" == down ]]; then
    # An ordinary Wi-Fi adapter should be left alone on a repeated down.
    if [[ -n "$MASTER" ]]; then
        restore_adapter
    fi
    cleanup_bat0
    echo "Left the mesh"
    exit 0
fi

# Validate the radio before changing the laptop's networking.
command -v modprobe >/dev/null || die "Missing modprobe. Run pennair deps sync --dev."
PHY=$(awk '$1 == "wiphy" {print "phy" $2}' <<< "$INFO")
[[ -n "$PHY" ]] || die "Cannot identify the radio for $IFACE."
CAPABILITIES=$(iw phy "$PHY" info)
grep -qE '^[[:space:]]*\* mesh point[[:space:]]*$' <<< "$CAPABILITIES" \
    || die "$IFACE does not advertise 802.11s mesh support."

[[ "$FREQUENCY" == 2437 || "$FREQUENCY" == 5745 ]] \
    || die "Unsupported frequency. Expected 2437 or 5745 MHz."
MESH_IP="${MESH_IP%/24}"
awk -F. '
    NR != 1 || NF != 4 { exit 1 }
    { for (i = 1; i <= 4; i++) if ($i !~ /^[0-9]+$/ || $i > 255) exit 1 }
' <<< "$MESH_IP" || die "Expected an IPv4 address in MESH_IP."

show_status() {
    local stations
    ip -br address show dev bat0
    if stations=$(iw dev "$IFACE" station dump); then
        awk '
            function row(peer, state, signal, rate, idle) {
                printf "%-17s  %-8s  %-9s  %-14s  %s\n", peer, state, signal, rate, idle
            }
            $1 == "Station" {
                if (mac) row(mac, link, rssi, tx, inactive)
                else row("DIRECT PEER", "LINK", "SIGNAL", "TX RATE", "INACTIVE")
                mac = $2
                link = rssi = tx = inactive = "-"
            }
            $1 == "mesh" && $2 == "plink:"    { link = $3 }
            $1 == "signal:"                   { rssi = $2 ($NF == "dBm" ? " dBm" : "") }
            $1 == "tx" && $2 == "bitrate:"    { tx = $3 " " $4 }
            $1 == "inactive" && $2 == "time:" { inactive = $3 " " $4 }
            END {
                if (mac) row(mac, link, rssi, tx, inactive)
                else print "No direct peers visible yet. Discovery continues."
            }
        ' <<< "$stations"
    fi
}

# An IP change on the same adapter and frequency does not require a radio rejoin.
if [[ "${MASTER##*/}" == bat0 &&
      "$INFO" == *"type mesh point"* &&
      "$INFO" == *"($FREQUENCY MHz)"* ]] &&
    [[ -n "$(ip -o -4 addr show dev bat0 up label bat0:pennair)" ]]; then
    if ! ip -o -4 addr show dev bat0 label bat0:pennair |
        grep -Fq " inet $MESH_IP/24 "; then
        echo "Updating mesh IP to $MESH_IP/24."
        ip -4 address flush dev bat0 label bat0:pennair
        ip address replace "$MESH_IP/24" dev bat0 label bat0:pennair
    else
        echo "Mesh already configured on $IFACE at $FREQUENCY MHz."
    fi
    show_status
    exit 0
fi

printf 'Joining %s on %s at %s MHz as %s/24\n' "$MESH_ID" "$IFACE" "$FREQUENCY" "$MESH_IP"
modprobe batman-adv
iw reg set "$COUNTRY"
set_managed "$IFACE" no
# Give the adapter back if setup fails partway through.
trap 'set +e; restore_adapter; cleanup_bat0' EXIT

if [[ -n "$MASTER" ]]; then
    ip link set dev "$IFACE" nomaster
fi
iw dev "$IFACE" mesh leave 2>/dev/null || true
ip link set dev "$IFACE" down
ip address flush dev "$IFACE"
iw dev "$IFACE" set type mp
ip link set dev "$IFACE" mtu 1532
ip link set dev "$IFACE" up
if ! iw dev "$IFACE" set power_save off; then
    echo "Power-save setting unavailable, continuing." >&2
fi

# Match the Pi image. batman-adv handles forwarding instead of 802.11s.
iw dev "$IFACE" mesh join "$MESH_ID" freq "$FREQUENCY" "$WIDTH"
iw dev "$IFACE" set mesh_param mesh_fwding 0

if [[ -z "$BAT_INFO" ]]; then
    ip link add name bat0 type batadv
    ip link set dev bat0 alias pennair-mesh
fi
set_managed bat0 no
ip link set dev "$IFACE" master bat0
ip link set dev bat0 up
# "replace" alone leaves old addresses when switching laptop roles.
ip -4 address flush dev bat0 to 10.10.0.0/24
ip address replace "$MESH_IP/24" dev bat0 label bat0:pennair
trap - EXIT

show_status
