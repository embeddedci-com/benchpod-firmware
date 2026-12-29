# Standalone Wi-Fi setup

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

Use a new label name for each board. Repeating the same label preserves the secret. Keep
`factory/bench-01/` private and backed up. The QR in `join.svg` and the 4 KiB block in `setup.bin`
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
manifest and image digest. The device writes the inactive OTA slot, then restarts. Expect a
brief interruption for all downstream clients. The trial must start management and obtain a
lease within 120 seconds or the bootloader rolls back. The CLI polls authenticated status,
checks the ELF digest and slot change, and waits for confirmation. The phone setup page is a
fallback. Keep the programmer available for recovery and partition or bootloader changes.

## Phone setup and recovery

1. Scan the QR with your phone and join the temporary BenchPod-Setup network. Stay connected if the
   phone warns about no internet. If the captive sheet doesn't appear, open http://192.168.4.1/ .
2. Connect one wired device directly or attach a switch. Select the 2.4 GHz network or expand **Enter a network manually** to type its name and its WPA2/WPA3
   passphrase (8–63 bytes). Save. The bridge restarts as a station. The phone can return to normal Wi-Fi.
3. New settings are committed after the station gets a DHCP lease. If that fails within a minute,
   join the setup network again. The old settings remain available. Setup lasts five minutes, then
   the previous mode resumes, or an unconfigured board turns its radio off and waits for a pod. Hold
   PAIR for three seconds to reopen setup. Doing this interrupts traffic.
4. Look for `benchpod-bridge-<six digits in hex>` in the router's DHCP clients or read the IP from
   the serial log. Open the address over HTTP for firmware version, Wi-Fi signal, link state, counters
   and recently observed IPv4 addresses. Anyone on the LAN can read this page. The hostname is a
   DHCP hint. No .local resolver is required.
5. For a phone-based update, hold PAIR and reconnect to the setup network. In a full browser, select the signed
   `update.bpu` under **Signed firmware update**. Create that file with
   `cat blob-bridge.bin.sig blob-bridge.bin > update.bpu`. Only configured switch mode offers an upload. The bootloader
   rolls back an unconfirmed trial if the station fails to obtain a lease.

A blank bridge allows 12 seconds for a BenchPod to pair over Ethernet before restarting into phone
setup. From 0.1.10 it does that only with a pod on a [direct cable](#direct-cable-or-switch), and a pod can still take it after that, without a replug: during phone setup, and for as
long as the bridge has power after setup closed. The bridge keeps announcing itself on Ethernet, and
when a pod asks to pair it restarts and pairs. The
phone goes first. The pod waits

- while a phone is on the setup network, and for 30 seconds after it left,
- after the phone submitted its settings,
- when those settings failed: until the five minutes are over, so that you can correct them.

For standalone use with a BenchPod on the switch, it is still safest to leave Ethernet unplugged during
initial setup: a quiet switch can pass for a direct cable. Once the phone has
provisioned the network, attaching a pod to the switch cannot change modes. A paired bridge stays
with its pod. To change roles, reset the bridge.

## Direct cable or switch

A bridge paired with a pod carries only that pod: other devices on the same switch get no network. So
from 0.1.10 an unconfigured bridge pairs by itself only with a pod on a direct cable. On a switch it goes
to phone setup and stays generic, and pods work through it like any other device.

After each link-up it listens for at least five seconds, and for at least three seconds after the first
frame it hears, because a switch can start forwarding seconds after its link is up. Meanwhile it asks
silent devices to answer with IPv6 pings to all nodes. Then it keeps listening until a pod is paired.
The 12 seconds for a pod start when it has decided.

- **Direct cable:** no more than one device has been heard. A pod may pair.
- **Switch:** a second device was heard, or the switch itself (STP or LLDP). No pairing, and phone setup
  starts at once instead of after 12 seconds. Only unplugging the Ethernet cable or the bridge's power
  makes it look again.

Limits: a quiet switch with one pod and nothing else that speaks looks like a direct cable. So does one
where another device first speaks after the pod has paired. The bridge does not change mode by itself
once it is paired or has its own Wi-Fi settings. To undo a wrong pairing, reset the bridge.

**To use pod mode through a switch anyway,** press PAIR briefly. The bridge then pairs with the first pod
that answers. If no pod pairs within 12 seconds after the bridge has restarted for it, phone setup opens
and you have to press again. During phone setup a phone on the setup network still goes first.

The programming pads' log says what was decided and why (lines with `autopair`).

## Reset, and use with a pod

From 0.1.9 a paired computer can reset a standalone bridge, without a button:

```sh
benchpod wifi-bridge reset NAME
```

The bridge (`POST /v1/reset`) erases the Wi-Fi network, the uplink settings and every pairing, answers,
and restarts. It then waits 12 seconds for a pod on its Ethernet port before it opens phone setup. To
use it with a pod, connect it straight to the pod's Ethernet port, without a switch. Before 0.1.10, also unplug and replug its
power: those versions look for a pod only in the first 12 seconds after a start. The reset keeps

- the setup partition: the QR label stays valid,
- the identity key and its certificate: without them a pod gives the bridge no Wi-Fi,
- the running firmware. The factory image can be older than this command, or have bugs fixed since.

It refuses while a firmware update or new Wi-Fi settings are on trial (at most two minutes).
On a bridge that a pod manages, `benchpod wifi-bridge reset` without a name does the same through the pod.
If that pod is behind a switch, it does not get the bridge back by itself: press PAIR.

No paired computer, or the bridge is off the network? Hold FACTORY for five seconds **while the
bridge is running**, then let go. That erases the uplink settings and opens phone setup, and it keeps
the identity certificate and the paired computers. Then connect the bridge to the pod's Ethernet port
(before 0.1.10, also power-cycle it there). Do not hold on: the bridge restarts after the five seconds, and FACTORY held for five seconds at a
start or at power-up is the last resort. That also goes back to the factory image and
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
