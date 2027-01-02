# Ethernet, Wi-Fi, and SSH

Run these commands on your laptop. Each Pi's IP addresses end in its number.
For example, `air-09` uses `192.168.50.9` on Ethernet, `192.168.51.9` on USB-C,
and `10.10.0.9` on the mesh.

## SSH setup

Use a GitHub account with access to `pennaerial/software-internal`.
`pennair auth setup` downloads and verifies the shared Pi key.

```bash
gh auth login --hostname github.com  # if needed
pennair auth setup
ssh-add ~/.ssh/pennair_pi_ed25519    # once per SSH agent session
```

Run `pennair auth status` to check the installed key without connecting to a Pi.

## Ethernet

**Connect directly to your laptop or an isolated Pi switch.** The Pi runs a
DHCP server that assigns your laptop `192.168.50.254` and can disrupt other networks.

```bash
ssh penn@air-09.local  # or ssh penn@192.168.50.9
```

If the hostname doesn't resolve, try the IP address. If your laptop didn't get
an address, set its Ethernet interface to `192.168.50.254/24`.

## USB-C

The Pi's USB-C port also works as a USB Ethernet adapter, so the cable that
powers it from your laptop can carry SSH too. The Pi assigns your laptop
`192.168.51.254`. The CM4 carrier board uses host mode and cannot provide
this connection.

The Pi 5 and CM5 load `g_ether` during early boot. The Pi 4B waits until
`basic.target` because loading it earlier can stall traffic from the laptop.
When upgrading an existing card, run `pennair rootfs sync` with the updated
CLI and reboot to replace the old unconditional module loader.

```bash
ssh penn@192.168.51.9
```

Your laptop shows a new wired interface named `enx0270656e6efe`. If it didn't get
an address, set that interface to `192.168.51.254/24`. Plug in one Pi at a time:
every Pi gives the laptop the same address.

## Mesh

Plug a mesh-capable USB Wi-Fi adapter into each device. The Pi joins `rosmesh`
automatically. On Linux, `pennair mesh up` assigns the laptop `10.10.0.254`
by default. Ping the Pi to check connectivity before opening SSH.

```bash
pennair mesh up
ping -c 3 10.10.0.9
ssh penn@10.10.0.9
```

Peering can take a few seconds. Repeat the same `mesh up` command to refresh
the peer list. `ESTAB` means a direct Wi-Fi link is established.

| Option | When to use it |
| --- | --- |
| `-a`, `--adapter` | Choose a `wlx*` adapter when several are plugged in. Use the same adapter for `up` and `down`. |
| `-f`, `--frequency` | The Pi image defaults to `5745` MHz. Use `2437` only if the Pis are configured for it too. |
| `-i`, `--ip` | Give a second laptop an unused address, e.g. `pennair mesh up -i 10.10.0.253`. |

After exiting SSH, run `pennair mesh down` to return the adapter to NetworkManager.

## Share internet from the Linux laptop

If the Pi has no internet over Wi-Fi, run `pennair gateway on` on the laptop
at `.254`. The Pi prefers Ethernet, then USB-C, then the mesh.

Run `pennair gateway off` when you're done sharing.
