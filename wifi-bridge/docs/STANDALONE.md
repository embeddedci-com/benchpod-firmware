# Phone setup, and the generic mode

## The two modes

From 0.1.10 the bridge has two modes. `benchpod wifi-bridge status` and the apps show which one is on.

| Mode | For | Managed by |
|---|---|---|
| **BenchPod** (`pod`) | One pod, paired with it. Carries only that pod's traffic, with the pod's MAC address | The pod |
| **Generic** (`generic`; "standalone" in older versions) | Everything on its Ethernet port, also behind a switch | A paired computer. Also the pod, if it was paired before |

**The first time the cable decides.** A pod on a direct cable gets the BenchPod mode, anything else the generic
one ([how it tells](#direct-cable-or-switch)). It does not matter whether the phone or the cable comes first: a
bridge set up without a cable joins the network and decides at its first cable. After that the bridge never
changes its mode by itself.

**To change it,** in either direction: from the paired pod, or on a generic bridge from a paired computer. The Wi-Fi
network, the identity and the certificate stay, and so does the pairing with the pod: it can switch the bridge back.

- A pod's request takes effect at once, with a restart.
- A computer's request for the BenchPod mode is on trial for a minute, because the bridge leaves the network
  and the computer cannot reach it anymore. When no pod shows up on its Ethernet port, it comes back
  as a generic bridge. With another pod than the one it knows, press PAIR in that minute. If that pod does not
  answer either, the bridge still belongs to the old one.
- In BenchPod mode every other device on the same switch loses its network.
- To make the choice automatic again, [erase the bridge](#reset-and-use-with-a-pod).

## The PAIR button

The same in both modes (0.1.10+):

| Gesture | Effect |
|---|---|
| **Short press** | Opens phone setup, to change the network. Erases nothing: without new settings the old network comes back after five minutes, with the same mode, pod and computers. Settings that were just being tried are tried again |
| **Hold for 10 seconds** | Erases the network, the pod, the paired computers and the mode, and opens phone setup. Like a new bridge, but with its firmware, its label and its identity certificate |

It acts when you let go, or when the 10 seconds are over, never both. Shorter than that counts as a short press.
A short press means something else in three moments, and erases nothing then either:

- A computer is asking to pair with a generic bridge: the press approves it. Before you press to change the network,
  the bridge's status page (`http://` and its address) shows whether one is asking.
- In the minute after a computer asked for the BenchPod mode: another pod than the known one may pair.
- Phone setup is open: the five minutes start again, and a pod behind a switch may pair, if the
  bridge has no pod and is not in generic mode.

**Before 0.1.10** it was different: a short press made a pod's bridge forget its pod and network, and a hold of three
seconds opened phone setup on a standalone bridge. The FACTORY button does nothing anymore while the bridge
runs. It is only the last resort at power-up, which also erases the identity certificate.

**A bridge that belongs to another pod** does not change hands by itself, nor with a short press. Hold PAIR for 10
seconds. The new pod then pairs with it, without the old pod's network.

## First test

Use one new ESP32-WROOM-32E-N8 bridge and an isolated Ethernet switch for the first test. **Unplug the
switch's other uplink before connecting the bridge.** A second path back to the same LAN can loop
broadcasts. This firmware does not run spanning tree. Use a trusted bench LAN. The development image
does not enable flash encryption or secure boot.

## Prepare one board

From `wifi-bridge/`, with Docker running and the developer key available for update signing, run

```sh
./build.sh
uv run --with qrcode --with cryptography python tools/setup_label.py bench-01
./flash.sh --label bench-01 -p /dev/cu.usbserial-REPLACE_WITH_PROGRAMMER_UART
```

The last command uses the normal Tag-Connect UART programming pads. Follow the [programmer wiring
instructions](../README.md#flash) for your adapter. USB-C supplies power only. The programmer writes the
bootloader, partition table, initial OTA data, factory app and the board's setup partition.
Use this path for a blank board only. Boards without a label or setup partition stay in pod mode.

Use a new label name for each board. Repeating the same label preserves the secret and only draws `label.svg` again. Keep
`factory/bench-01/` private and backed up. The first QR code in `label.svg` and the 4 KiB block in `setup.bin`
contain the same random 80-bit WPA2 password. The block at 0x7e0000 is outside both OTA slots and
survives factory reset. A full flash erase removes it.

## LAN updates

Use `benchpod discover` to find the bridge. On a trusted LAN run
`benchpod wifi-bridge pair benchpod-bridge-abcdef` with the reported name. Briefly press
PAIR when prompted. Each computer generates a private key and pins the server certificate
on first contact. A hostile LAN could impersonate the server during first pairing.
Protect `~/.config/benchpod-cli/bridges/`. A bridge can remember four clients.
To revoke this computer run `benchpod wifi-bridge unpair NAME`.

`benchpod wifi-bridge status NAME` reads the authenticated status over HTTPS.
`benchpod wifi-bridge update NAME` fetches the signed release. For local testing use
`benchpod wifi-bridge update NAME build/benchpod-wifi-bridge.bin` with its .sig beside it.
The board-specific QR, TLS server key and setup partition must stay private.

From 0.1.8 the same command also takes a signed EMC test build. The bridge then leaves the network until
PAIR is held for three seconds: [EMC test build](../README.md#emc-test-build).

Only the signed application bundle goes over the LAN. The CLI and bridge verify the Ed25519
manifest and image digest. From 0.1.11 the bridge also needs the post-quantum signature (`.sig2`); an older CLI
cannot send that and has to be updated first. The device writes the inactive OTA slot, then restarts. Expect a
brief interruption for all downstream clients. The trial must start management and obtain a
lease within 120 seconds or the bootloader rolls back. The CLI polls authenticated status,
checks the ELF digest and slot change, and waits for confirmation. The phone setup page is a
fallback. Keep the programmer available for recovery and partition or bootloader changes.

## Phone setup and recovery

1. Scan the first QR code on the label with your phone and join the temporary BenchPod-Setup network. Stay
   connected if the phone warns about no internet. Then scan the second code, or open http://192.168.4.1 in the
   browser. Some phones open the page by themselves. An iPhone that joined with a QR code often does not, until
   you open Settings > Wi-Fi.
2. Connect one wired device directly or attach a switch. Select the 2.4 GHz network or open **Type the network name** to type its name and its WPA2/WPA3
   passphrase (8–63 bytes). Save. The bridge restarts as a station. The phone can return to normal Wi-Fi.
3. New settings are kept once they work: a generic bridge got a DHCP lease, a pod's bridge has been joined for
   five seconds (it has no address, so it cannot see a missing lease). If that fails within a minute, join the
   setup network again: the page names the network and says what was wrong, and the old settings are still there.
4. Look for `benchpod-bridge-<six digits in hex>` in the router's DHCP clients or read the IP from
   the serial log. (In BenchPod mode the network sees only the pod, and this page does not exist.) Open the address over HTTP for firmware version, Wi-Fi signal, link state, counters
   and recently observed IPv4 addresses. Anyone on the LAN can read this page. The hostname is a
   DHCP hint. No .local resolver is required.
5. For a phone-based update, press PAIR briefly and reconnect to the setup network. In a full browser, select the signed
   `update.bpu` under **Signed firmware update**. Create that file with
   `cat blob-bridge.bin.sig2 blob-bridge.bin > update.bpu` (a bridge before 0.1.11 needs `.sig` instead of `.sig2`). Only configured switch mode offers an upload. The bootloader
   rolls back an unconfirmed trial if the station fails to obtain a lease.

**How long setup is open.** Without Wi-Fi settings it opens a few seconds after power-up and stays open until there
are some, from the phone or from the pod. To change the network later, press PAIR briefly. That works in both
modes and interrupts the traffic. Setup is then open for five minutes. After settings that failed it ends
earlier, when no phone has been there for a minute. Then the stored network resumes.

**The phone and the pod do not get in each other's way.** A pod pairs while the phone is on the setup network. The
phone can leave and come back at any time, which phones do on a network without internet. What it saved is stored
before the bridge answers, and the rest needs no phone. If the pod sends a network meanwhile, setup ends and
that one counts.

**Details** at the bottom of the page helps when something goes wrong. It lists what the phone asked for by itself since it
joined: the DNS queries for Apple's check and the first six page requests, each with the seconds after the join.
It also says why the last phone was dropped: the 802.11 reason code, and for how long the Ethernet cable had a link
at that moment.

## Direct cable or switch

A bridge in BenchPod mode carries only its pod: other devices on the same switch get no network. So as long as the
mode is not decided, the bridge pairs by itself only with a pod on a direct cable. On a switch it becomes
generic, and pods work through it like any other device.

After each link-up it listens for at least five seconds, and for at least three seconds after the first
frame it hears, because a switch can start forwarding seconds after its link is up. Meanwhile it asks
silent devices to answer with IPv6 pings to all nodes. Then it keeps listening until
the mode is decided.

- **Direct cable:** no more than one device has been heard. A pod may pair.
- **Switch:** a second device was heard, or the switch itself (STP or LLDP). No pairing. The mode becomes generic
  once the bridge is on its Wi-Fi network. Before that, unplugging the Ethernet cable makes it look again.
- **One device that is not a pod:** also generic, 12 seconds after the bridge could have paired.

Limits: a quiet switch with one pod and nothing else that speaks looks like a direct cable. So does one
where another device first speaks after the pod has paired. Change the mode to generic then.

**To pair with a pod behind a switch,** press PAIR briefly while phone setup is open and the page says that
the mode is automatic. (Once the bridge is on its network, a press approves a computer, never a pod.) The bridge then pairs with the
first pod that answers, until its next restart.

The programming pads' log says what was decided and why (lines with `autopair` and `mode`).

## Reset, and use with a pod

From 0.1.9 a paired computer can reset a standalone bridge, without a button:

```sh
benchpod wifi-bridge reset NAME
```

To use the bridge with a pod, a reset is not needed from 0.1.10: [change its mode](#the-two-modes).

The bridge (`POST /v1/reset`) erases the Wi-Fi network, the mode and every pairing, answers, and restarts into phone
setup. To use it with a pod then, connect it straight to the pod's Ethernet port, without a switch. Before 0.1.10,
also unplug and replug its power: those versions look for a pod only in the first 12 seconds after a start.
The reset keeps

- the setup partition: the QR label stays valid,
- the identity key and its certificate: without them a pod gives the bridge no Wi-Fi,
- the running firmware. The factory image can be older than this command, or have bugs fixed since.

It refuses while a firmware update or new Wi-Fi settings are on trial (at most two minutes).
On a bridge that a pod manages, `benchpod wifi-bridge reset` without a name does the same through the pod.
If that pod is behind a switch, it does not get the bridge back by itself: press PAIR while phone setup is open.

No paired computer, or the bridge is off the network? Hold [PAIR](#the-pair-button) for 10 seconds while the
bridge is running (0.1.10+). It does the same as the command.

Before 0.1.10, hold FACTORY for five seconds **while the bridge is running** instead, then connect the bridge to the
pod's Ethernet port and power-cycle it there. Do not hold it any longer: FACTORY held for five seconds at a start or at
power-up is the last resort. That also goes back to the factory image and
[erases the identity certificate](SECURITY.md#bridge-identity).

## Hardware acceptance checks

- Confirm the phone can join using only the label. Try an incorrect passphrase first and verify recovery.
- Connect the Pi and a second client. Verify **three distinct leases** from the AT&T gateway, including
  the bridge. From the Mac, reach both clients simultaneously by IP and SSH to the Pi. Recheck after
  Wi-Fi loss, Ethernet unplug and a power cycle. Verify that the switch has only one uplink throughout.
- Check mDNS discovery separately from direct IPv4. Test a signed update and rejection of a modified
  bundle on a spare board before relying on wireless recovery.

The uplink translates Ethernet and ARP addresses for up to 32 recently active IPv4 addresses, with
one hour of idle retention. It requests broadcast DHCP replies and retains each client identity.
No IP NAT, DHCP server on the bench LAN, VLAN trunk, IPv6 forwarding or non-IP bridging. Router
restrictions on multiple IPs behind a station, client isolation and multicast filtering may affect
reachability. Wi-Fi modem sleep is disabled on the USB-powered uplink to reduce latency.
