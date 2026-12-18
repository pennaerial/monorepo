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

### Short ssh names

`pennair ssh-config` adds ssh aliases for every drone, `air-01` to `air-99`, so
you can type the number instead of an address. It writes `~/.ssh/pennair.conf`
and adds one `Include` line to the top of `~/.ssh/config`. Run it again after
updating `pennair`, and run `pennair ssh-config --remove` to undo it.

```bash
pennair ssh-config
ssh 9      # Ethernet if it answers, else USB-C, else the mesh
ssh 9eth   # 192.168.50.9 only
ssh 9usb   # 192.168.51.9 only
ssh 9mesh  # 10.10.0.9 only
```

`ssh 9` waits up to a second for each of Ethernet and USB-C that has a route but
no answer. The aliases also work as targets for other commands, e.g.
`pennair push 9`. All four share one host key entry, `air-09`, so ssh asks you to
confirm the key once per drone, not once per network.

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
powers it from your laptop can carry SSH too. Tested on a CM5 in a
CM5-NANO-A carrier board; Pi 4 and Pi 5 are untested. CM4 can't, because its
carrier board puts the port in host mode. The Pi assigns your laptop
`192.168.51.254`.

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
