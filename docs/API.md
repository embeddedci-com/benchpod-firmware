# bench-pod-firmware TCP/JSON API

The firmware exposes a plain-text JSON API over a TCP socket. Commands are sent as single-line JSON objects and responses are returned as one or more single-line JSON objects. The same commands run over the embeddedci.com cloud link (the command channel and the byte tunnels, see [While a cloud job holds the pod](#while-a-cloud-job-holds-the-pod)), and the same socket also speaks [SCPI](#scpi-reference). The USB console has its own text commands: see [usb-serial-interface.md](usb-serial-interface.md).

---

## Transport

| Property | Value |
|---|---|
| Protocol | TCP |
| Port (Ethernet, Wi-Fi) | `8443`, TLS 1.3 (TLS 1.2 up to firmware 4.0.7; firmware 3.9.3+; from 4.0.0 the only port the JSON API answers on there by default); see [LAN TLS](#lan_tls--the-lan-api-over-tls) |
| Port (USB network adapter) | `8080` (plaintext) and `8443` (TLS) |
| Plaintext `8080` on Ethernet and Wi-Fi | Off by default from firmware 4.0.0 (`lan_tls` `"https_only":false` turns it on); the default port up to 3.10.13 |
| Framing | Newline-delimited (`\n`) — one JSON object per line |
| Encoding | UTF-8 |
| Concurrency | Up to 5 LAN connections at once, 3 of them TLS; the commands that use the capture hardware take turns (a second one gets `BP0047`, `pod_busy`). Keep one connection open for your commands, like a test instrument's socket: send them one after another, or several before reading the replies (they come back in order). From firmware 4.0.8 a command connection idle for 120 s is closed, and when a new TLS client finds all 3 TLS connections taken, the one idle the longest (2 s or more) is closed for it; the SDK and `benchpod` dial again by themselves. |

Connect with any TCP client:

```bash
openssl s_client -connect <device-ip>:8443 -quiet     # the LAN (firmware 4.0.0 and later)
nc 10.237.x.y 8080                                    # the USB network adapter
```

**Over USB.** From firmware 3.9.0 the pod's USB port is also a network adapter (CDC-NCM): a computer on the cable reaches port `8080` at the pod's fixed `10.237.x.y` address with no Ethernet or Wi-Fi, and everything below works the same way. The link stays plaintext on `8080` in firmware 4.0.0: it is a point-to-point cable that never crosses a network, and the pod drops packets for its USB subnet that arrive on another interface. `8443` answers there too. See [USB network adapter](usb-serial-interface.md#usb-network-adapter). The `status` field `usb` gives both ends of that link.

The IP address is printed on the USB console (and the USART2 debug pins) at boot, and is also returned by the `status` command and the console `status` command. The pod also advertises itself over mDNS (on Ethernet and Wi-Fi unless the [LAN policy](#lan_policy--what-the-external-lan-may-do) is `off`; on the USB link always). The pod is IPv4-only: it answers an AAAA (IPv6 address) lookup of its `.local` name with an NSEC record saying it has only an A record, so a resolver that asks for both (for example `getaddrinfo` on macOS) gets the IPv4 address at once instead of waiting about 5 s for an IPv6 answer.

**Over TLS.** From firmware 3.9.3 the same API also listens on port `8443`, with TLS 1.2 up to firmware 4.0.7 and TLS 1.3 only from 4.0.8 (X25519; a TLS 1.3 resumption repeats the key exchange, so keep the connection open rather than resuming per command). Everything below works the same way on it (JSON, SCPI when it is on, the raw modes). The pod's certificate is its own (generated on first boot, or one you install), so clients pin its SHA-256 on first use; `benchpod`, the `embeddedci` SDK and the MCP server do this for you, with no user action, and use `8443` by default when the pod has it. From firmware 4.0.0 [HTTPS-only](#lan_tls--the-lan-api-over-tls) is on by default: `8080` answers only on the USB network adapter (and, for SCPI only, on the LAN when SCPI is on). A plaintext JSON line that reaches `8080` from the LAN anyway (SCPI on) gets `BP0075` (`lan_plaintext_off`) and the connection closes.

**Latency.** Small replies (a JSON ack) go out as soon as they are ready. While a connection is a CMSIS-DAP probe (`dap_start`) the pod turns Nagle's algorithm off (`TCP_NODELAY`) on it, because flashing is a stream of small request and response packets. No client action is required.

**Line length.** A JSON command line is at most 1279 bytes; a longer one gets `"command too long"` and is dropped. (A SCPI line is at most 255 bytes.) Bulk data goes through the commands that switch a connection to raw bytes (`load_bin`, `dap_start`, `uart_proxy_start`) or through base64url chunks (`load`, `ota_data`).

---

## Security model

**Read this before putting a pod on a network you do not control.**

The pod has two command channels, and they have deliberately different trust models.

### Pairing: who may use the LAN API

**From firmware 4.0.1 the LAN API needs pairing.** A computer on Ethernet or Wi-Fi gets only
`ping`, `status`, `diag`, `cloud_status`, `identity_public` and `lan_tls` until it is paired; every other command
gets `BP0081` (`lan_not_paired`). Pairing puts the SHA-256 of the computer's TLS client key on the
pod's list ([`lan_clients`](#lan_clients--paired-computers)): `benchpod setup` does it over the
pod's USB-C cable, and embeddedci.com does it for a registered pod. The USB console, the USB
network adapter and the cloud never need pairing. Pairing is on by default, also on a pod updated
from older firmware; `lan_policy` `"pairing":false` (over USB or from the cloud) turns it off,
which is the behavior below. See `docs/design/lan-pairing.md`.

### Without pairing the LAN API is unauthenticated

With pairing off (or on firmware before 4.0.1), the JSON-over-TCP and SCPI interfaces on port
`8080` have **no authentication, no authorization, and no transport encryption** (from firmware 4.0.0 `8080` is off on Ethernet and
Wi-Fi by default, and SCPI is off everywhere by default). Port `8443` (firmware 3.9.3+) is the same API over
TLS: it adds **encryption and integrity** against the network path (a Wi-Fi bridge, a shared
switch), not authentication. Any client that can open a TCP connection to either port has the
full command set, which includes:

- driving the DAC and the analog outputs,
- switching target power on and off (`target_power`),
- driving the SWD probe — i.e. halting, reading, and reflashing an attached target,
- uploading firmware to the pod itself over OTA.

There is no login, no API key, and no allow-list. The USB network adapter (firmware 3.9.0+)
is the same tier as the LAN: port `8080` on it is this API. The LAN policy, though, is for the
external LAN only: the USB adapter stays on and open under every policy (physical presence). The
USB-CDC console is a separate, higher channel and assumes physical access.

**The LAN policy limits this on the external LAN** (Ethernet and Wi-Fi). `lan_policy` (below) is
`open` by default, which is everything above. `locked` keeps the external LAN to reads and
instrument control (tiers T0 and T1 of `src/cmd_tier.c`): persisted settings (Wi-Fi, cloud, DAC
limits, calibration, the policies) and firmware updates then need the cloud or USB. `off` refuses
TCP connections over Ethernet and Wi-Fi and stops the mDNS advertisement there. Only the cloud and the USB console can change it, from the web app's device
settings or `benchpod lan-policy set`.

**HTTPS-only** (`lan_tls` with `https_only`, default on from firmware 4.0.0, off before) keeps
plaintext `8080` off on the external LAN, so only TLS crosses Ethernet and Wi-Fi; the USB network
adapter keeps `8080`. **SCPI** (`lan_tls` with `scpi`, firmware 4.0.0, default off) is switched on
on purpose. Both are changed like the LAN policy: from the USB console, the USB network adapter
or the cloud, never from Ethernet or Wi-Fi (over TLS or not), since an active man-in-the-middle
could otherwise open plaintext or swap the certificate before a client pins it. See
[`lan_tls`](#lan_tls--the-lan-api-over-tls).

**Treat the LAN interface as a trusted-network-only interface.** Put the pod on a lab
VLAN or behind a firewall rule that admits only the hosts that need it. This is the
same posture as most bench instruments (a SCPI-over-LAN scope or DMM is also
unauthenticated), but it is a conscious choice, not an oversight — say so in your own
threat model rather than assuming the pod defends itself.

### The cloud channel *is* authenticated and encrypted

Nothing above applies to the EmbeddedCI cloud path. That channel is protected in both
directions:

| Property | How |
|---|---|
| Confidentiality + integrity | TLS (WSS). The pod dials **out**; it never accepts an inbound cloud connection, so it needs no port forwarded. |
| Server authentication | The server certificate chain is verified against **elliptic-curve roots embedded in the firmware**: ISRG Root X2 (Let's Encrypt, ECDSA P-384) first, plus an SNI/CN-SAN hostname check. From firmware 4.0.8 two more ECDSA roots are embedded as a fallback (GTS Root R4 from Google Trust Services and SSL.com TLS ECC Root CA 2022): the pod loads them only after the first one refused the server's chain, so a switch of the server's CA (Cloudflare issues from several) does not strand pods already deployed. From firmware 4.0.10 the built-in trust is **ECDSA only**: the pod offers only ECDSA signature algorithms and accepts only EC certificates (P-256 or P-384, SHA-256 or SHA-384 signatures) anywhere in the chain, and no RSA root is embedded, so an RSA certificate or an RSA CA key cannot impersonate the server. A [company CA](#cloud_ca--cloud_proxy-company-ca-and-http-proxy-for-the-cloud-link) you install yourself may be RSA (a TLS-inspecting proxy re-signs with it): with one installed the pod accepts RSA again. Verification is enforced, not advisory: a failed verify drops the link. The old unauthenticated bring-up mode was removed, and any stored `verify=0` from older firmware is upgraded on load so it cannot downgrade a link. |
| Device authentication | Ed25519 challenge–response. The pod fetches a server nonce, signs it with its device private key, and presents `device_id` + nonce + signature on the WebSocket upgrade; the server verifies against the public key registered for that device. |
| Key custody | The private key is generated on-device from the hardware TRNG at first boot, stored in its own flash sector, and **never leaves the unit** — the pod only ever signs. |

**Certificate dates.** The pod has no RTC and no network time, so mbedTLS does not check a
certificate's validity dates (`MBEDTLS_HAVE_TIME_DATE` is off). Up to firmware 4.0.7 an
otherwise-valid certificate from a trusted root was accepted after it expired. From 4.0.8 the pod
checks the dates of every certificate the server presents, against two sources:

- the `Date` header of the server's challenge response (the server's own clock, read over the TLS
  link that was just verified), accepted when it is not earlier than the firmware's build date or
  more than ten years after it; and
- a floor, the build date of the firmware (`CLOUD_TIME_FLOOR_EPOCH` in `cloud_cert_time.h`,
  raised with each release). The real time is never earlier than the build.

With a believable `Date`, a certificate past its `notAfter` or more than a day short of its
`notBefore` is refused (`server certificate expired` or `not valid yet`, the link drops and the
pod retries with its normal backoff). Without one, only the floor applies: a certificate that
expired before the firmware was built is refused, and `notBefore` is not checked, so a pod
without a usable `Date` still connects. This is a bound, not a trusted clock: the `Date` comes from the peer, so a
peer holding a stolen certificate could also send a `Date` inside its window. The floor limits
that to certificates that were still valid when the firmware was built.

### Domain separation between the two channels

`identity_pop` (below) is reachable over the *unauthenticated* LAN API, so anyone on
the LAN can obtain a signature over a nonce of their choosing. That deliberately
cannot be replayed as a cloud login: LAN proofs are signed under the context
`benchpod-pop:v1`, cloud WebSocket authentication under `benchpod-ws-auth:v1`, and the
signed message is `context || 0x00 || nonce`. A signature collected from the LAN is
therefore not a valid cloud-auth signature, and vice versa.

---

## Request Format

Every request is a flat JSON object on a single line, terminated with `\n`.

```
{"cmd":"<command>", ...parameters...}\n
```

The `cmd` field is required. All other fields are command-specific and documented below. Unknown fields are silently ignored.

From firmware 4.0.8 the pod reads only the **outermost** object of the line, member by member: a
key nested inside another member's value is never a parameter, and a value that merely contains a
key's text is never a hit. A command sends each key **once**: a line that repeats a key in its
outermost object is refused whole with error `BP0094`
(`duplicate_json_key`, arg `key`), because two readers could pick different copies of the same key.
Earlier firmware found the first `"key":` anywhere in the line, nesting included; no documented
command depends on that. Keys are compared as written (an escaped spelling of a name is a different
key). A line that is malformed in another way is read as far as it goes, as before.

Two fields go with any command: `client_api`, the [client API level](#client-compatibility) the
client was built for, and `client`, its name and version for the refusal text. A client sends them
on every command:

```
{"cmd":"la_pins","client_api":1,"client":"sdk 3.0.6"}\n
```

### Request ids

A third field goes with any command: `req_id`, the client's own id for this command (a string of 1
to 64 characters, or a number), unique per command. It makes a resend safe: when a connection drops
before the reply came, the client sends the same line again, with the same `req_id`, on a new
connection or another transport, and the command never runs twice. Pods that have it announce the
`request_ids` feature (features rev 38).

The pod keeps the last 8 ids of commands above tier T0 (the ones that change something: outputs,
power, flashing, sessions, `sequence`), on every transport (LAN, USB, the cloud command channel and
tunnels), after the gates (a command its caller may not run is refused as before and not recorded).
The same id again does not run the command and answers:

```
{"status":"ok","data":{"repeat":true,"state":"done","ok":true,"run_id":17}}\n
{"status":"ok","data":{"repeat":true,"state":"done","ok":false,"run_id":0,"code":"BP0005"}}\n
{"status":"ok","data":{"repeat":true,"state":"running","ok":null,"run_id":17}}\n
```

| Field | Meaning |
|-------|---------|
| `state` | `done`: the first run finished. `running`: it is still running (a sync `sequence` run: the resend is answered during the run, between its steps; see below). |
| `ok` | The first run's reply: `true` ok, `false` an error, `null` not known (still running, or it sent no reply). |
| `run_id` | The `run_id` in the first run's reply (a `sequence` run: read its result with `op:"result"`), or the running sequence's; 0 for none. |
| `code` | The error code of the first run's error reply, when it had one. |

The first reply's data is not kept: read the state again with the command's read form (a
`sequence` result by its `run_id`). An error outcome is final for that id: to try again, send a new
id. A T0 command (a read) is not recorded and runs again, `req_id` or not. A `req_id` that is empty
or longer than 64 characters is refused with `BP0006` (`missing_argument`). Ids are compared by a
64-bit hash. An id older than the last 8 recorded commands is forgotten: a resend that late runs the
command again, so resend at once.

A resend of a running sync `sequence` run is answered during the run when the pod gets the line
whole in one piece (one write of the line, within the 1279-byte line limit, as the SDK sends it; the line may
be any length within that and `req_id` may be anywhere in it) and the id is a number or a string
without a backslash. Otherwise the resend waits for the run's end and then gets `state` `done`.

Pods without the feature ignore `req_id`. For them a client resends only read-only commands; for
others it reports that the command may have run.

---

## Response Format

### Success

```json
{"status":"ok","data":<value>}\n
```

`data` is command-specific. It may be `null`, a JSON object, or a JSON array.

### Error

```json
{"status":"error","code":"BP0031","args":{"la":4,"owner":"gpio","function":"gpio","instance":""}}\n
{"status":"error","message":"<description>"}\n
```

A refusal a client acts on carries a stable error code (`BP0001` and up) and the values that go
with it in `args` (left out when the code has none), and no `message` (firmware 4.0.0 and
later; firmware 3.10.8 to 3.10.13 sent a message next to some codes). The client renders the
code's message and its fix from the catalog: [`errors/errors.json`](../errors/errors.json),
generated from [`errors/catalog.toml`](../errors/catalog.toml), with each code's message template
(`{la}` is an arg), cause and fix for the SDK, CLI, MCP and the web app. Codes never change meaning
and are never reused; each is on `https://embeddedci.com/docs/errors#<code>`, and
[`errors/ERRORS.md`](../errors/ERRORS.md) lists them. One code also carries a `message`: `BP0030`
(see [Client compatibility](#client-compatibility)), for clients too old to know it.

The second form is a refusal without a code: a bad argument or a failure that only a person
reads (`"unknown waveform"`, `"missing cmd"`). Clients show its text as it
is and do not match on it. Over the cloud command channel the envelope's `"error"` is the
message, or the code when there is none, with `"code"` and `"args"` beside it.

### Chunked data (multi-packet responses)

Commands that return sample arrays (`capture`, `measure`, `test`, `capture_dual`, `capture_read`, `la_capture`, `sensor_la`) send the data in several packets. The first packet uses `"status":"ok"` and the ones after it `"status":"chunk"`. Every packet has a `"more"` boolean that says whether more packets follow. The packet size follows the connection's send buffer (at most 256 samples), so do not count on a fixed size.

```json
{"status":"ok",    "bits":16, "adc_sample_rate_hz":400000, "b64":"AAABAP__...", "more":true}\n
{"status":"chunk", "b64":"NBL_f...", "more":true}\n
{"status":"chunk", "b64":"QBQ0Fz...", "more":false}\n
```

ADC samples are 16-bit counts (`"bits":16`); see [ADC sample values](#adc-sample-values). A client must read until it receives a packet with `"more":false` to know the transfer is complete. If the client stops reading for a few seconds the pod ends the transfer and closes the connection.

#### Base64 samples (the default)

The 16-bit samples of `capture`, `measure`, `test`, `capture_dual` and `capture_read` come as `"b64"`: unpadded base64url (RFC 4648 §5) of the little-endian `uint16` values. That is 8/3 bytes per sample instead of up to 6 as decimal, and it reads back about 6.7x faster (2M ADC samples: 4.2 s instead of 28 s over the LAN). `capture_dual`'s LA region still comes as `la_edges`. Firmware 4.0.0 made it the default; up to 3.10.13 a request had to say `"enc":"b64"`, which still works.

Add `"enc":"dec"` for the decimal `"data"` array instead (what firmware up to 3.10.13 sent by default):

```json
{"status":"ok",    "bits":16, "data":[32768,33012,33270,...], "more":true}\n
{"status":"chunk", "data":[33501,33790,34012,...], "more":false}\n
```

---

## Commands

Every command the firmware accepts is in this table. **Tier** decides who may run it (see
`src/cmd_tier.c` and `docs/design/policy-commands.md`): T0 reads, T1 instrument control, T2
persisted settings, T3 firmware. A locked LAN keeps T2 and T3 for the cloud and the USB console,
and a cloud tunnel never goes above the tier the server allowed its user (T2 and T3 need an
organization owner or admin). "T0/T2" commands read at T0 and change a setting at T2.
Commands that send several packets or switch the connection to raw bytes need a stream connection
(a LAN socket or a cloud byte tunnel). The single-reply cloud command channel refuses `capture`,
`capture_dual`, `capture_read`, `measure`, `test`, `load`, `load_bin`, `replay`,
`sensor_la`, `la_capture`, `dap_start`, `uart_proxy_start` and `speedtest` with
`command not supported over cloud channel`. From firmware 4.0.11 it runs `dap_start` with
`"op":"id"` (the [target ID read](dap-over-tunnel.md#target-id-read)), which answers one reply. The USB console does not run JSON commands at all.

| `cmd` | Tier | Purpose | `data` returned | Multi-packet |
|---|---|---|---|---|
| `ping` | T0 | Connectivity check | `"pong"` (string) | no |
| `status` | T0 | Firmware, network, board and capability info | object | no |
| `diag` | T0 | Heap, stack, network-stack and console diagnostics (firmware 3.10.9+) | object | no |
| `generate` | T1 | Start a DAC waveform | `null` or object | no |
| `capture` | T0 | ADC snapshot, up to 32768 samples | array of uint16 | yes |
| `measure` | T1 | DAC waveform + ADC capture in one command | array of uint16 | yes |
| `capture_dual` | T0 | Deep ADC + LA capture off one trigger | array of uint16, LA as edges | yes |
| `capture_read` | T0 | Resume the read-back of the last `capture_dual` | array of uint16 | yes |
| `la_capture` | T0 | Deep raw capture of all 14 LA channels | LA words as edges | yes |
| `test` | T0 | Synthetic sample pattern (no FPGA) | array of uint16 | yes |
| `load` | T1 | Upload a waveform for replay (base64url chunks) | object | no |
| `load_bin` | T1 | Upload a waveform as raw bytes (RAM or PSRAM) | object | no |
| `replay` | T1 | Play the recorded or uploaded trace out the DAC | object | no |
| `dac_stop` | T1 | Stop any running DAC output (parks it when DAC limits are set) | `null` or object | no |
| `dac_set` | T1 | Hold the DAC at a raw 8-bit level | `null` | no |
| `dac_limits` | T0/T2 | Read, set or clear the DAC output limits for an external output stage | object | no |
| `analog_path` | T1 | Apply a named analog path (flips mux + relays) | object | no |
| `dac_out` | T1 | Route a DAC output path + set a calibrated voltage | object | no |
| `current_out` | T1 | Hold a current on the 4-20 mA output (J9), in µA | object | no |
| `adc_read` | T1 | Route an ADC source + return a calibrated reading (mV) | object | no |
| `adc_range` | T1 | Read or switch the ADC input range (normal ±32.8 V / low ±5.46 V, analog module v3r4+), or run its self-test | object | no |
| `calibrate` | T0/T2 | Run, read or clear this pod's own calibration: the ADC offset (measured on the `current_in` input, J8; applies to every ADC source from 3.9.3) and, from 3.9.3, the DMM-guided DAC lines and ADC gains | object | no |
| `dac_mux` | T1 | Low-level DAC output mux (U55); prefer `dac_out` | object | no |
| `cal_switch` | T1 | Low-level calibration relays (U58); prefer `analog_path` | object | no |
| `dac_control_loop` | T1 | Arm (or disarm) the in-fabric closed-loop DAC | object | no |
| `dac_loop_input` | T1 | Retarget a running control loop's input | object | no |
| `dac_loop_probe` | T0 | One live operating point of the control loop | object | no |
| `fpga_image` | T1 | Switch the running iCE40 image (0 = loop, 1 = deep replay, 2 = sensor emulation) | object | no |
| `psram_ping` | T0 | iCE40 to PSRAM write-path check | object | no |
| `reboot` | T1 | Restart the pod (`mode` `soft` or `hard`) | object | no |
| `la_step` | T1 | Start a step pulse train on an LA pin (`la` with `steps` up to 3.10.13) | object | no |
| `la_pull` | T1 | Switch or read the LA pull resistors (up/down/off) (`la` up to 3.10.13) | object | no |
| `la_pins` | T0 | Report all 14 LA pins: function, gpio mode/level, pull, live levels | object | no |
| `gpio` | T1 | Configure / release / drive / read LA pins as GPIO | object | no |
| `la_dir` | T1 | Tell the pod which LA pins are DUT outputs, inputs or bidirectional | object | no |
| `lease_acquire` | T1 | Take the [pod lease](#pod-lease), or join the one held with the same id | object | no |
| `lease_renew` | T1 | Push the deadline of the [pod lease](#pod-lease) | object | no |
| `lease_release` | T1 | Free the [pod lease](#pod-lease) | object | no |
| `la_voltage` | T1 | Select the LA I/O-bank voltage (1.8/3.3 V); required before any LA op | object | no |
| `nrst` | T1 | Drive the dedicated target-reset line (v3 pods) | object | no |
| `usb_cc` | T0 | Read the USB-C CC lines: orientation + source current advertisement (v3 pods) | object | no |
| `usb_host` | T0/T2 | USB host mode: the pod hosts a board's USB port for a while and reads what enumerates (read: T0; `enabled`: T2) | object | no |
| `target_power` | T1 | Switch a target-power supply on or off | object | no |
| `target_status` | T0 | Read target-power supply state (enabled/fault/valid) | object | no |
| `power_status` | T0 | One-shot current reading of the 5v and external supplies | object | no |
| `power_profile` | T1 | Record a current/voltage profile of one supply | object | on `stop` |
| `module` | T0/T2 | Digital v3r3: the analog module's state, and its ID and calibration EEPROM | object | no |
| `module_power` | T1 | Digital v3r3: switch the analog module's 5 V and the USB-A bridge port | object | no |
| `dap_start` | T1 | Turn the connection into a CMSIS-DAP probe; `"op":"id"` reads the chip's IDs instead (see [dap-over-tunnel.md](dap-over-tunnel.md#target-id-read)) | `"dap ready"` (string), object for `op` `id` | no |
| `uart_proxy_start` | T1 | Enter transparent UART bridge mode | `"uart ready"` (string) | no |
| `spi_start` | T1 | Claim four LA pins as an SPI master | object | no |
| `spi_stop` | T1 | End the SPI session | `"spi stopped"` | no |
| `spi_status` | T0 | The SPI session's pins, rate and mode | object | no |
| `spi_xfer` | T1 | Raw full-duplex SPI transfer | object | no |
| `spi_stream` | T1 | Send a staged PSRAM upload in one CS frame | object | no |
| `esp_flash` | T1 | Flash an ESP32-family target over its UART ROM bootloader | object | no |
| `prog_flash` | T1 | Flash a chip over its programming pins: AVR UPDI, PIC ICSP, Silicon Labs C2, AVR TPI, XMEGA PDI, MSP430 Spy-Bi-Wire | object | no |
| `i2c_start` | T1 | Claim two LA pins as an I2C master | object | no |
| `i2c_stop` | T1 | End the I2C session | `"i2c stopped"` | no |
| `i2c_status` | T0 | The I2C session's pins, rate and pull-ups | object | no |
| `i2c_xfer` | T1 | Write, read, or write then read an I2C device | object | no |
| `i2c_scan` | T1 | List the addresses that answer on the bus | object | no |
| `spi_flash` | T1 | SPI NOR flash operations (id, read, erase, program) | object | no |
| `sensor_define` | T1 | Upload and compile a sensor definition (chunked) | object | no |
| `sequence` | T1 | Compile, run and read a timed sequence ([Timed sequences](#timed-sequences)) | object | no |
| `sensor_start` | T1 | Start an emulated sensor instance (I2C, SPI, UART or analog) | object | no |
| `sensor_set` | T1 | Set an instance's readings | object | no |
| `sensor_stimulus` | T1 | Upload a stimulus (chunked) | object | no |
| `sensor_stimulus_start` | T1 | Play the stimulus | object | no |
| `sensor_stimulus_stop` | T1 | Stop the stimulus | object | no |
| `sensor_fault` | T1 | Inject a fault into an instance | object | no |
| `sensor_fault_clear` | T1 | Clear an instance's faults | object | no |
| `sensor_stop` | T1 | Stop an instance (or all) and forget its definition | object | no |
| `sensor_status` | T0 | Instances, their values, faults and bus counters (paged) | object | no |
| `sensor_regs` | T0 | Read an I2C/SPI instance's register image (base64) | object | no |
| `sensor_la` | T0 | Raw I2C-bus logic capture of an I2C instance | array of uint8 | yes |
| `can_start` | T1 | Bring up classic CAN or CAN FD (`can_config` up to 3.10.13) | object | no |
| `can_write` | T1 | Send one CAN frame | object | no |
| `can_read` | T0 | Drain up to 8 received CAN frames | object | no |
| `can_status` | T0 | CAN state and error counters | object | no |
| `can_term` | T1 | Switch the 120 Ω CAN termination | object | no |
| `can_respond` | T1 | Add or clear an automatic CAN reply rule | object | no |
| `can_fault` | T1 | Skip or corrupt frames the pod sends (fault injection), or clear the rules | object | no |
| `can_stop` | T1 | Turn CAN off and its termination (`can_disable` up to 3.10.13) | object | no |
| `identity_public` | T0 | Get the device Ed25519 public key | object | no |
| `identity_pop` | T0 | Sign a nonce (proof of possession) | object | no |
| `identity_wipe` | T2 | Erase the device key and make a new one, over the USB link only (the console's `identity-wipe` up to 3.10.13) | object | no |
| `cloud_status` | T0 | The cloud link's state and stored settings | object | no |
| `cloud_set` | T2 | Store the cloud server and device id, then connect | object | no |
| `cloud_clear` | T2 | Forget the cloud settings and disconnect | `"cleared"` | no |
| `cloud_ca` | T0/T2 | Read or clear the company CA for the cloud link | object | no |
| `cloud_proxy` | T0/T2 | Read, set or clear the HTTP proxy for the cloud link | object | no |
| `wifi_status` | T0 | Wi-Fi state and transport counters | object | no |
| `wifi_scan` | T0 | Start a Wi-Fi scan, or read its networks | object | no |
| `wifi_set` | T2 | Store Wi-Fi credentials and connect | object | no |
| `wifi_clear` | T2 | Forget the Wi-Fi credentials (pod and ESP32-C3) | `"cleared"` | no |
| `wifi_bridge` | T2 | The Wi-Fi bridge on the Ethernet port: update, reboot, factory reset, mode, identity certificate (the console's `bridge` up to 3.10.13) | object | no |
| `usb_reattach` | T1 | Drop off the USB bus and enumerate again (the console's `usb-reattach` up to 3.10.13) | object | no |
| `eth` | T0/T2 | Wired link control and diagnostics | string or object | no |
| `speedtest` | T1 | Cloud throughput probe over a tunnel | none (raw bytes) | no |
| `sig_policy` | T0/T2 | Read or set which signed updates the pod accepts; clear the rollback floor over the USB link | object | no |
| `sig_lock` | T3 | Read, or lock for good, the signature policy: require format 2 (post-quantum) manifests, revoke a signing key | object | no |
| `loader_update` | T3 | Check, or write, the boot loader of the running release over the running loader (new keys, fixes) | object | no |
| `lan_policy` | T0/T2 | Read or set what the LAN API may do | object | no |
| `usb_network` | T0/T2 | Read, or over the USB link set, the USB network adapter setting | object | no |
| `log` | T0 | The pod's recent log, a page at a time | object | no |
| `log_level` | T0 | Read or set the console log level | object | no |
| `lan_tls` | T0/T2 | The LAN API's TLS certificate (port 8443) and the HTTPS-only setting | object | no |
| `lan_clients` | T0/T2 | List, pair or remove the computers paired for the LAN API (changes over the USB link or the cloud) | object | no |
| `ota_begin` | T3 | Start a firmware or blob update | object | no |
| `ota_data` | T3 | Send one base64url chunk of the image | object | no |
| `ota_end` | T3 | Verify the staged image's SHA-256 (and signature) | object | no |
| `ota_status` | T0 | The update session's state | object | no |
| `ota_abort` | T3 | Drop the staged image | object | no |
| `ota_selftest` | T3 | Check the firmware install path (loader, boot log, W25Q slots) | object | no |
| `ota_commit` | T3 | Write the verified image and reset (or write a blob) | object | no |
| `blob_status` | T0 | What each W25Q blob slot holds | object | no |
| `usb_hid` | T0 | The HID interfaces of the board on the USB host port: report descriptors, and its input reports (keyboard, mouse, gamepad) | object | no |
| `usb_flash` | T1 | Flash a board over USB: UF2 and drag-and-drop drives (DAPLink), USB DFU / STM32 DfuSe, Teensy, Arduino AVR and SAMD bootloaders, ESP32, RP2040 and RP2350 PICOBOOT | object | no |
| `usb_serial` | T0 | The state of the board's USB serial port (open through `uart_proxy_start` with `"port":"usb"`) | object | no |
| `usb_check` | T1 | Check the board's own USB firmware: enumeration time after power-on, current against bMaxPower and in suspend, bus resets, short VBUS dropouts | object | no |
| `xip` | T0/T2 | Code that runs from the W25Q: whether this pod can run it, and a self-test (`selftest`: T2) | object | no |
| `wiring_list` | T0 | The wiring profiles stored on the pod, and the default | object | no |
| `wiring_get` | T0 | One stored wiring profile, up to 600 bytes a call | object | no |
| `wiring_put` | T1 | Store a wiring profile, up to 600 bytes a call | object | no |
| `wiring_delete` | T1 | Delete a stored wiring profile | object | no |
| `wiring_default` | T1 | Read or set the default wiring profile | object | no |
| `emi_log` | T0 | EMI test build only: read the run log out of the W25Q | object | no |

Commands not in this table answer `"unknown cmd"`.

**Names and units (firmware 4.0.0).** A rate or frequency is in Hz and its name ends in `_hz`:
`sample_rate_hz` for a sample rate (`adc_sample_rate_hz` and `la_sample_rate_hz` where a capture
has both), `freq_hz` for a waveform, `clock_hz` for a bus clock. A voltage given in volts ends in
`_v` (`dac_out` `v`, `generate` `amplitude_v`); integer millivolt settings and readings end in
`mv` or `_mv` and microvolts in `uv`. A DAC code is `code16`. Durations end in their unit (`_ms`,
`_us`, `_s`). Firmware up to 3.10.13 used `freq`, `hz`, `rate_hz` and `*_rate_mhz` (in MHz) in
places; the [features table](#features-table) entry `json_names_4` marks the change.

<a id="gates-that-apply-to-every-command"></a>
### Gates that apply to every command

Before a command runs, the firmware checks these, in this order (`src/cmd_gate.c`). The first one
that applies answers with its code (or, for safe mode, its message) and the command does not run.

| Gate | Applies to | Refusal |
|---|---|---|
| [Client API level](#client-compatibility) | every command except `status`, `diag`, `ping`, `lease_release` and the update commands, from a client whose `client_api` (none = 0) is below the firmware's `min_client_api` | `BP0030` (`client_too_old`, with a `message` for old clients; firmware 4.0.0) |
| LAN policy `locked` | a T2 or T3 command on a LAN connection | `BP0040` (`lan_locked`, args `cmd`) |
| A cloud job holds the pod (lease) | anything but a light read, a `lease_*` command or [pod administration](#pod-administration-passes-a-lease) on a LAN connection | `BP0025` (`lease_busy`, holder `a cloud job`, purpose the cloud holder) |
| Cloud tunnel tier | a command above the tier the server allowed the tunnel's user (its `tunnel.open` `max_tier`; a tunnel opened without one gets T1 from firmware 4.0.0, everything up to 3.10.13) | `BP0045` (`role_required`, args `cmd`) |
| [Heat shutdown](#heat-shutdown) | what drives or heats anything, from 95 C until the pod has cooled down to 70 C | `BP0128` (`pod_too_hot`, args `temp`, `resume`) |
| Safe mode | everything except network, status, identity, target power, `dac_limits` and CAN, while the iCE40/PSRAM are off | `safe mode: iCE40/PSRAM are off. Unplug and replug the pod` |
| Digital-only board | the analog commands (`generate`, `capture`, `measure`, `load`, RAM-only `load_bin`, `replay`, `dac_limits`, `dac_set`, `dac_mux`, `cal_switch`, `analog_path`, `dac_out`, `current_out`, `adc_read`, `calibrate`, `dac_control_loop`, `dac_loop_probe`, `dac_loop_input`) and a `capture_dual` with ADC samples | `BP0046` (`no_analog_front_end`, args `cmd`; SCPI shows the text `this BenchPod has no analog front end (digital board): ...`) |
| [Pod lease](#pod-lease) held by someone else | anything but a light read, a `lease_*` command or [pod administration](#pod-administration-passes-a-lease), on any connection that does not own the lease (LAN, USB, the cloud) and without the held id in its `lease` field | `BP0025` (`lease_busy`, args `holder`, `purpose`, `left_s`) |
| [Pod lease](#pod-lease) stopped | the next command of each connection that owned it (once), and for 30 minutes any command whose `lease` field is the stopped id | `BP0026` (`lease_lost`, args `by`) |
| [DAC pinout](#dac-pinout-on-the-flat-cable) mismatch | the commands that drive the DAC (`generate`, `measure`, `replay`, `dac_set`, `dac_out`, `dac_control_loop`, `current_out` with `ua`, `calibrate` with `dac` or `adc`, `adc_range` with `test`) on a digital board and an analog module with different flat-cable pinouts | `BP0080` (`dac_pinout_mismatch`, args `cmd`, `digital`, `module`) |
| DAC output limits | commands that would move the DAC outside the limits | see [`dac_limits`](#dac_limits--dac-output-limits-for-an-external-output-stage) |

Light reads are the T0 commands that do not use the capture hardware: everything at T0 except
`capture`, `capture_dual`, `capture_read`, `la_capture`, `sensor_regs`, `sensor_la`,
`can_read`, `psram_ping` and `test`. Commands that use the capture hardware (PSRAM, ADC, LA) also
take turns with each other: a second one gets `BP0047` (`pod_busy`) until the first is done.

---

### `ping` — connectivity check

Verify the TCP connection and command path are working. No parameters. No side effects.

#### Request

```json
{"cmd":"ping"}
```

#### Response

```json
{"status":"ok","data":"pong"}
```

Use this as a lightweight keepalive or to confirm the firmware is reachable before issuing signal commands.

---

### `generate` — DAC waveform output

Start continuous waveform generation on the DAC (16 bits, clocked by the FPGA). Give the waveform in volts on a DAC output (`path`, `amplitude_v`, `offset_v`), or in microamps on the 4-20 mA output (`amplitude_ua`, `offset_ua`). The pod routes the output, turns the values into DAC codes with the same per-path calibration as [`dac_out`](#dac_out--route-an-output-path-and-set-a-calibrated-voltage) and [`current_out`](#current_out--hold-a-current-on-the-4-20-ma-output-j9), and builds the waveform at the DAC's full 16 bits. One step is about 50 µV on the 3v3 output.

Firmware up to 3.10.13 also took 8-bit levels (`amplitude` 0-127, `offset` 0-255, no calibration). Firmware 4.0.0 takes only this form: a request without `amplitude_v` or `amplitude_ua` is refused.

#### Request

```json
{"cmd":"generate","waveform":"sine","freq_hz":1000,"path":"3v3","amplitude_v":1.48,"offset_v":1.65}
{"cmd":"generate","waveform":"square","freq_hz":10,"amplitude_ua":4000,"offset_ua":12000}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `waveform` | string | yes | — | `"sine"`, `"square"` or `"sawtooth"` |
| `path` | string | with `amplitude_v` | — | The DAC output: `"3v3"`, `"5v"`, `"12v"` or `"cal1"`. The pod switches to it before the waveform starts. `"cal1"` plays the waveform on the 5 V stage routed into the ADC loopback (with the 5 V calibration); the 5 V output is disconnected meanwhile. |
| `amplitude_v`, `offset_v` | number (V) | together | — | Peak and center in volts. A peak up to 5% of the output's range past what it can reach is clamped to that end (so 0 to 3.3 V works on 3v3, whose calibrated range starts a few mV above 0); further out is refused. |
| `amplitude_ua`, `offset_ua` | number (µA) | together, instead of `_v` | — | Peak and center on the 4-20 mA output (J9), which is routed instead. The trough may go down to 4000 µA (played as the live zero, like `current_out`); the top is the output's maximum. |
| `freq_hz` | number (Hz) | no | `1000` | Output frequency |
| `duration_ms` | integer (ms) | no | `0` | How long to generate. `0` = run until the next command |
| `sample_rate_hz` | number (Hz) | no | auto | DAC sample-clock rate. Omit it to auto-pick the highest rate that fits one period in the waveform buffer. A **lower** rate reduces high-frequency clock feedthrough on the analog output (cleaner scope trace) at the cost of fewer samples per period. One DAC sample takes divider + 75 cycles of the 48 MHz engine clock (divider ≥ 4; + 63 on gateware 66, + 51 on gateware 65 and older), so the Auto maximum is 48 MHz ÷ 79 ≈ 608 kS/s. On gateware 68 and later an explicit faster rate, up to 48 MHz ÷ 55 ≈ 873 kS/s, switches the DAC's serial clock from 16 to 24 MHz for that waveform (51 cycles per sample); 24 MHz runs the DAC at the limit of its serial timing, so Auto never picks it (716 kS/s at most on gateware 66, 873 kS/s on 65 and older); the firmware snaps to the nearest achievable rate, clamps faster requests to the maximum and logs the actual rate. |
| `route` | boolean | no | `true` | `false` keeps the current analog switching (for example `cal1`, a DAC to ADC loopback, which routing the output would undo); the volts still use `path`'s calibration. |
| `on_capture` | boolean | no | `false` | Gateware v27+: wait and start the waveform at the next capture's t0 (the DAC co-trigger). The reply is then `{"cotrig":true}`, or `{"cotrig":false}` when the gateware cannot co-trigger and the waveform started right away. |

```
sine:     value = offset + amplitude × sin(2π × t/T)
square:   value = offset ± amplitude  (high for the first half-period, low for the second)
sawtooth: value = offset - amplitude … offset + amplitude  (linear ramp per period)
```

**Frequency resolution**

The firmware precomputes one full period in a sample buffer and the FPGA loops it. Period length in samples is:

```
period_samples = floor(sample_rate / freq_hz)
```

where `sample_rate = 48 MHz / (divider + 75)`: the DAC engine runs on the 48 MHz `clk48` domain and spends 75 clocks per sample on top of the divider (3 to fetch the sample, 72 to shift the 24-bit SPI frame at a 16 MHz serial clock). The divider is at least 4 (the DAC's minimum gap between frames), so the maximum is about 608 kS/s. On gateware 68 and later a `sample_rate_hz` above that (up to about 873 kS/s) runs the serial clock at 24 MHz instead: 51 clocks per sample, `sample_rate = 48 MHz / (divider + 51)`. Gateware 66 shifts the frame at 19.2 MHz (63 clocks, 716 kS/s at most), 65 and older at 24 MHz (51 clocks, 873 kS/s).

The waveform buffer holds 2048 16-bit samples. Lower frequencies need a lower sample rate: leave `sample_rate_hz` out and the firmware picks one that fits the period.

#### Response

```json
{"status":"ok","data":null}
```

With `on_capture` the reply is `{"status":"ok","data":{"cotrig":true}}`. Firmware up to 3.10.13 replied `{"bits":16}` to the calibrated form.

#### Examples

```json
{"cmd":"generate","waveform":"sine","freq_hz":100000,"path":"3v3","amplitude_v":1.2,"offset_v":1.65}
```
→ 100 kHz sine, 0.45 to 2.85 V on the 3v3 output, runs until the next command.

```json
{"cmd":"generate","waveform":"square","freq_hz":50000,"path":"5v","amplitude_v":2.5,"offset_v":2.5,"duration_ms":2000}
```
→ 50 kHz square wave, 0 to 5 V, for 2 seconds, then the DAC stops.

```json
{"cmd":"generate","waveform":"sine","freq_hz":100000,"path":"3v3","amplitude_v":1,"offset_v":1.65,"sample_rate_hz":1000000}
```
→ 100 kHz sine clocked at 1 MHz (10 samples/period). Coarser waveform but much lower clock feedthrough, useful for a cleaner scope trace on breadboard wiring.

#### Error cases

| Condition | Message |
|---|---|
| Unknown or missing `waveform` | `"unknown waveform"` |
| Neither `amplitude_v` nor `amplitude_ua` (for example the old 8-bit form) | `amplitude_v (with path and offset_v) or amplitude_ua (with offset_ua) is required` |
| `amplitude_v` without a 3v3/5v/12v/cal1 `path` | `path must be 3v3\|5v\|12v\|cal1 with amplitude_v` |
| `amplitude_v` without `offset_v` (or `_ua`) | `offset_v is required with amplitude_v` |
| `amplitude_v` not above 0 | `amplitude_v must be above 0 V` |
| A peak more than 5% of the range past the output's range | `the peaks <lo> to <hi> mV are outside the 3v3 output's <min> to <max> mV` (µA on the 4-20 mA output) |
| `freq_hz` ≤ 0 | `"generate failed"` |
| DAC limits are set | the [`dac_limits`](#dac_limits--dac-output-limits-for-an-external-output-stage) refusal |

---

### `capture` — ADC snapshot

Capture a fixed number of ADC samples (16-bit MCP33131, through the iCE40 into PSRAM) and return them. The reply arrives once the capture is done; meanwhile other connections keep working, but a second capture waits its turn (`BP0047`). A capture also fills the RAM replay buffer, so `replay` can play it straight back.

#### Request

```json
{"cmd":"capture","samples":<count>,"sample_rate_hz":<Hz>}
```

| Field | Type | Required | Default | Max |
|---|---|---|---|---|
| `samples` | integer | no | `256` | `32768` |
| `sample_rate_hz` | number (Hz) | no | max (~400000) | — |
| `trigger`, `trigger_timeout_ms` | object, integer | no | none | see [Capture triggers](#capture-triggers) |
| `enc` | string | no | `"b64"` | `"dec"` for decimal `data`, see [Base64 samples](#base64-samples-the-default) |

For more than 32768 samples use `capture_dual` with `la_samples` 0 (millions of samples, read back from PSRAM).

`sample_rate_hz` requests an ADC sample rate. The default remains 400 kS/s. Gateware v75 or later supports an explicit request of `444444` S/s (24 MHz divided by 54). Earlier images support up to 400 kS/s. Use the returned rate for the time axis because the divider is an integer. Lower rates extend the capture window. For example, 32,768 samples span about 82 ms at 400 kS/s and 410 ms at 80 kS/s.

#### Response

Chunked JSON array (see [Chunked data](#chunked-data-multi-packet-responses)):

```json
{"status":"ok",    "bits":16, "adc_sample_rate_hz":80000, "data":[32768,33012,...], "more":true}\n
{"status":"chunk", "data":[33270,33501,...], "more":false}\n
```

Each sample is an unsigned 16-bit ADC count (see [ADC sample values](#adc-sample-values)). `adc_sample_rate_hz` is the rate the capture ran at, in whole Hz (firmware 4.2.7+).

#### Examples

```json
{"cmd":"capture","samples":1024}
```

```json
{"cmd":"capture"}
```
→ 256 samples (default).

#### Error cases

| Condition | Message |
|---|---|
| `samples` = 0 or > 32768 | `BP0067` (`samples_out_of_range`, `max` 32768; `capture_dual` takes deep captures) |
| Another capture or upload is running | `BP0047` (`pod_busy`) |
| The capture did not arm or did not finish, or its samples could not be read back | `BP0126` (`capture_failed`) |
| The samples read back are not the ones the FPGA stored (every capture command; from gateware 80) | `BP0129` (`capture_corrupted`). In a chunked reply it replaces the last chunk: drop the samples that came before it. The checksum starts where the FPGA writes the samples to the capture memory: it does not see an error in the ADC or before that write |

#### Loopback test

To verify the signal path, start a waveform then capture:

```json
{"cmd":"generate","waveform":"sine","freq_hz":1000,"path":"3v3","amplitude_v":1.2,"offset_v":1.65}
{"cmd":"capture","samples":4096}
```

The captured array should show a sinusoidal pattern at the expected period.

---

### `stream` (removed)

Firmware up to 3.10.13 had `stream`, an alias of [`capture`](#capture--adc-snapshot) without the
trigger option, kept for older clients. Firmware 4.0.0 removed it (`BP0002`): send `capture`.

---

### `measure` — simultaneous DAC generate + ADC capture (loopback)

Generates a waveform on the DAC and captures ADC samples in one command. The iCE40 starts both together and plays exactly one waveform period across the capture window (the period is `samples` long), so the capture is phase-locked to the stimulus. Designed for loopback / round-trip measurements where the DAC output is wired (directly or through a DUT) to the ADC input.

When the capture finishes the firmware stops the DAC before it returns the data.

#### Request

```json
{"cmd":"measure","waveform":"<type>","freq_hz":<Hz>,"amplitude":<0-127>,"offset":<0-255>,"samples":<count>,"sample_rate_hz":<Hz>}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `waveform` | string | yes | — | `"sine"`, `"square"`, or `"sawtooth"` |
| `freq_hz` | number (Hz) | no | `1000` | DAC output frequency |
| `amplitude` | integer 0–127 | no | `127` | DAC half-scale amplitude |
| `offset` | integer 0–255 | no | `128` | DAC DC offset |
| `samples` | integer | no | `256` | Number of ADC samples to capture, and the waveform period (max `2048`) |
| `sample_rate_hz` | number (Hz) | no | auto | Sample-clock rate. Omit it and the rate is `freq_hz × samples`, so one period spans the capture. |
| `enc` | string | no | `"b64"` | `"dec"` for decimal `data` |

#### Response

Same chunked format as `capture`. The first packet uses `"status":"ok"` and any subsequent packets use `"status":"chunk"`; the last packet has `"more":false`.

```json
{"status":"ok",    "bits":16, "data":[33012,37950,42800,...], "more":true}\n
{"status":"chunk", "data":[50511,52633,53518,...], "more":false}\n
```

#### Examples

```json
{"cmd":"measure","waveform":"sine","freq_hz":100000,"amplitude":100,"offset":128,"samples":512}
```
→ Output a 100 kHz sine and return 512 ADC samples taken during the same window.

```json
{"cmd":"measure","waveform":"square","freq_hz":50000,"samples":1024}
```
→ Output a 50 kHz square wave (defaults: amplitude 127, offset 128) and capture 1024 samples.

```json
{"cmd":"measure","waveform":"sine"}
```
→ Minimal form: 1 kHz sine, 256 samples (all defaults).

#### Error cases

| Condition | Message |
|---|---|
| `waveform` field missing | `"missing waveform"` |
| Unknown waveform | `"unknown waveform (use sine, square or sawtooth)"` |
| `samples` = 0 or > 2048 | `"samples out of range"` |
| Invalid params (for example `freq_hz` ≤ 0) | `"measure start failed"` |
| Another capture or upload is running | `BP0047` (`pod_busy`) |
| The capture did not complete | `"capture failed"` |
| DAC limits are set | the [`dac_limits`](#dac_limits--dac-output-limits-for-an-external-output-stage) refusal |

#### `measure` vs `generate` + `capture`

| | `generate` + `capture` (separate) | `measure` (combined) |
|---|---|---|
| DAC start time | First | Synchronised with ADC |
| ADC start time | Second (after `generate` response round-trip) | Synchronised with DAC |
| Skew between DAC and ADC start | Tens of ms (TCP round-trip), or none with `generate` `on_capture` | None (one gateware command) |
| DAC keeps running after | Yes (until next `generate` or duration expires) | No (stopped automatically after capture) |
| Use case | Independent generation and capture, long-running signals | Loopback / round-trip measurements, paired waveform/capture |

---

### `capture_dual` — simultaneous ADC + LA capture (one trigger)

Arm the ADC and the raw 14-channel logic analyzer off a **single** trigger and stream both regions back. The ADC samples come first, then the LA region. Either count may be `0` to capture just the other, so this one verb also serves deep ADC-only and LA-only captures. Both regions live in the 8 MB PSRAM and are read back in chunks, so each is bounded by the PSRAM, not by a RAM buffer. This is the unified capture (gateware opcode `OP_CAPTURE` = `0x31`).

The capture stays in PSRAM after the reply: if the read-back stalls, resume it with [`capture_read`](#capture_read--resume-a-capture-read-back) instead of capturing again.

#### Request

```json
{"cmd":"capture_dual","adc_samples":<N>,"adc_sample_rate_hz":<Hz>,"la_samples":<M>,"la_sample_rate_hz":<Hz>}
```

| Field | Type | Required | Default | Notes |
|---|---|---|---|---|
| `adc_samples` | integer | no | `0` | ADC 16-bit samples. |
| `adc_sample_rate_hz` | number (Hz) | no | max | ADC sample clock (24 MHz domain, divider ≥ 60 → max ~0.4 MHz). |
| `la_samples` | integer | no | `0` | Raw LA words, 2 bytes each (bit `n-1` = LA`n`). |
| `la_sample_rate_hz` | number (Hz) | no | max | LA sample clock. |
| `stop_dac_after_us` | integer | no | `0` | Gateware v21+: stop a running DAC output this many µs after t0, so the window shows it switch off. `0` leaves it running. |
| `trigger`, `trigger_timeout_ms` | object, integer | no | none | see [Capture triggers](#capture-triggers) |
| `enc` | string | no | `"b64"` | `"dec"` for the ADC region as decimal `data` |

`adc_samples` and `la_samples` must not both be `0`. On gateware v22 and newer the firmware packs
the LA region, the ADC region and any resident deep-replay waveform into the 8 MB and refuses up
front when they do not fit or when the combined sample rate would overrun the PSRAM bus (see
[tri-capture-unified-psram.md](tri-capture-unified-psram.md)).

The raw LA (12 MS/s and below) follows the same rules as [`la_capture`](#la_capture--deep-raw-logic-analyzer-capture):
without `la_sample_rate_hz` it runs at the fastest rate that fits (3 MS/s at 1 000 000 samples), and an
explicit rate that does not fit is refused with both ways out. On gateware before v53, with ADC
samples in the same capture the raw LA runs at most 8 MS/s (the PSRAM writer starved the ADC at
12 MS/s, at any depth and ADC rate): a higher raw rate is refused there. Gateware v53 and later run
the full 12 MS/s with the ADC. Above 12 MS/s the LA records changes instead. `la_sample_rate_hz`
in the reply is the rate it ran at. Each stream takes at most 2 097 152 samples (4 MB); `la_capture` takes up to 4 194 304 LA
samples. (Before firmware 3.10.0 a deep `capture_dual` ran at the requested or the full 12 MS/s
and overflowed.)

#### Response

Chunked reply: the ADC region as unsigned 16-bit counts in `data`, then the LA region as **edges**. The **first** packet also carries the **achieved** rates so the client can build an aligned time-base (the gateware floors the ADC to a divider ≥ 60, so the actual rate can differ from the request):

```json
{"status":"ok","bits":16,"adc_sample_rate_hz":399361,"la_sample_rate_hz":6000000,"data":[...],"more":true}
{"status":"chunk","data":[...],"more":true}
{"status":"chunk","la":true,"la_edges":[[0,5],[812,7],[1630,5]],"la_upto":2048,"more":true}
{"status":"chunk","la":true,"la_edges":[[4100,1]],"la_upto":4096,"more":false}
```

Digital lines are mostly static, so the LA region is sent run-length coded: each `[index, word]`
pair in `la_edges` is an LA sample index and the 16-bit word that starts there, and the word holds
until the next pair. `la_upto` is the LA index the packets so far cover. An LA-only capture's first
packet carries `"la":true,"la_edges"` directly.

| Field | Meaning |
|---|---|
| `adc_sample_rate_hz` | Achieved ADC sample rate in Hz (`24 MHz ÷ divider`); omitted when `adc_samples` = 0. |
| `la_sample_rate_hz` | Achieved LA sample rate in Hz; omitted when `la_samples` = 0. |

#### Error cases

| Condition | Message |
|---|---|
| `adc_samples` and `la_samples` both 0 | `"adc_samples and la_samples are both 0"` |
| An explicit LA rate above 8 MS/s with the ADC on gateware before v53 | `BP0068` (`la_rate_above_ceiling`, args `rate_mhz`, `max_mhz`, `fit_mhz` (the fastest rate for this depth), `samples`) |
| An explicit LA rate too fast for the depth | `BP0069` (`la_rate_too_deep`, args `rate_mhz`, `samples`, `max_samples` (the most at this rate), `fit_mhz` (the fastest rate for this depth)) |
| More than 2 097 152 samples in a stream | `BP0070` (`capture_dual_too_deep`, args `la_max`, `adc_max`, `la_capture_max`) |
| LA + ADC + a resident deep-replay waveform exceed the PSRAM (gateware v22+) | `BP0072` (`psram_too_small`) |
| The combined rate overruns the PSRAM bus (gateware v22+) | `BP0073` (`psram_bandwidth`) |
| The PSRAM could not keep up during the capture (STATUS overflow bit) | `BP0071` (`capture_overflowed`, args `la_ksps`, `adc_ksps`) |
| A count exceeds its fixed region (gateware before v22) | `"samples out of range (per-stream PSRAM region limit)"` |
| Another capture or upload is running | `BP0047` (`pod_busy`) |
| ADC samples on the digital-only board | the [digital-board refusal](#gates-that-apply-to-every-command) |
| Capture did not arm | `"capture failed"` |

---

<a id="capture_read--resume-a-capture-read-back"></a>
### `capture_read` — resume a capture read-back

The samples of the last `capture_dual` (or `la_capture`, or a sequence run's [capture](#capture-during-a-run)) stay in PSRAM after the reply. If the
read-back stalls (a slow cloud link), `capture_read` streams the rest from a sample index instead
of capturing again. The reply has the same chunked format as `capture_dual`, starting at `offset`
(ADC indices first, then LA indices continuing after them).

```json
{"cmd":"capture_read","offset":131072}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `offset` | integer | no | `0` | Global sample index to resume from (`0` .. `adc_samples + la_samples`). |
| `crc` | integer | no | none | Firmware 4.3.1. CRC-16 of the samples you kept of the region `offset` is in, from that region's first sample up to `offset`. Polynomial 0x1021, start value 0xFFFF, no reflection, no final XOR, over the samples as little-endian 16-bit words. |

An `offset` equal to the total sends one empty final packet (`{"status":"ok","data":[],"more":false}`).

The pod checks a resumed read-back like a full one (`BP0129`). The FPGA's checksum covers a whole region (the ADC
samples, or the LA samples), so the pod first reads the part of the region before `offset` once more. For the largest
captures the first packet can take a second or more. Firmware 4.3.0 did not check a read-back resumed in the middle of a region.

That covers what the pod sends from `offset` on. It cannot know what you received **before** the interruption: a sample can go out
wrong once and be right in the memory. Send `crc` to have the pod compare it. When they differ it answers `BP0129`. The
capture itself is still good then: read it again from offset 0. At the total nothing is compared: the pod sends the last
samples of a region only after the whole region passed. Without `crc`, start again from 0 after an interruption when a
wrong sample matters.

| Condition | Message |
|---|---|
| No `capture_dual` / `la_capture` since boot, or a newer capture started | `"no capture to resume (run capture_dual first)"` |
| Something wrote over the capture's PSRAM regions since (an OTA staging, a `load_bin` with `"psram"`, a gateware reload, a SCPI or console capture) | `"capture data was overwritten by <what>; run the capture again"` |
| `offset` past the end | `"offset out of range"` |
| Another capture or upload is running | `BP0047` (`pod_busy`) |

---

<a id="capture-triggers"></a>
### Capture triggers

**Gateware v35 or newer.** A capture can be armed and then *wait in the fabric* for a
condition on one LA pin. The producers are loaded on the arm but do not sample until the
condition is seen; that cycle becomes **t0**, so the DAC co-trigger (`generate` with
`on_capture`) and `stop_dac_after_us` count from the trigger, not from the arm.

Accepted by `capture`, `capture_dual` and `la_capture`:

```json
{"cmd":"la_capture","samples":65536,"trigger":{"la":9,"edge":"rising"},"trigger_timeout_ms":5000}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `trigger.la` | integer | yes | — | LA channel 1..14 to watch. **Any** pin, whatever its function — triggers observe, they do not claim. |
| `trigger.edge` | string | no | `"rising"` | `rising`, `falling`, `high` or `low`. |
| `trigger.pre_samples` | integer | no | `0` | `la_capture` only, gateware v50+: also return up to this many samples from before the trigger (see [`la_capture`](#la_capture--deep-raw-logic-analyzer-capture)). |
| `trigger_timeout_ms` | integer | no | `10000` | 1..600000. How long to wait before giving up. |

Omitting `trigger` (or passing `null`) captures immediately, exactly as before.

#### Reply

The final chunk of the capture reply carries the outcome:

```json
{"status":"chunk","data":[…],"trigger":{"la":9,"edge":"rising","fired":true},"more":false}
```

The firmware turns the trigger **off** in the fabric after every capture, so a following
untriggered capture is unaffected.

#### Timeout

If the condition never arrives the capture is aborted and the command is refused with
`BP0038` (`trigger_timeout`; the `edge` arg matches the request):

```json
{"status":"error","code":"BP0038","args":{"la":9,"edge":"rising","timeout_ms":10000}}
```

A co-triggered DAC start staged for that capture is cancelled with it — the abort is an
untriggered t0 and would otherwise fire the waveform.

#### Error cases

| Condition | Message |
|---|---|
| the running gateware is older than v35 | `BP0017` (`gateware_too_old`, feature `capture triggers`, min 35) |
| `trigger` is not an object | `"trigger must be an object like {\"la\":1,\"edge\":\"rising\"}"` |
| `trigger.la` outside 1..14 | `"trigger la must be 1..14"` |
| `trigger.edge` not recognised | `"trigger edge must be rising, falling, high or low"` |
| `trigger_timeout_ms` outside 1..600000 | `"trigger_timeout_ms must be 1..600000"` |
| the condition never arrived | `BP0038` (`trigger_timeout`, args `la`, `edge`, `timeout_ms`) |

The [features table](#features-table) has `capture_trigger` (and `gpio_read`) for the running
gateware that supports this.

---

### Capabilities frame — ADC calibration fields

From firmware 3.10.11 the frame also carries `features_rev`, `gateware_version` (the
running gateware) and `fpga_image` (as in `status`), so the server takes the features from the
[features table](#features-table). Firmware 4.0.0+ adds `api` and `min_client_api`, the
[client API level](#client-compatibility). Firmware 4.0.0 sends no per-feature flags in it
(`ota`, `scope`, `dac`, `dac_control_loop`, `capture_b64`, `sensors`, `lan_tls` and the rest): the
server takes the features from the table. The frame keeps the values (versions, policies,
`ws_auth_v2`, the ADC and DAC scaling and ranges, `la_max_rate_hz`, `current_out_min_ua` /
`current_out_max_ua`, `board`, the uplink, the boot health) and the facts the table names with a
`frame` key: `analog`, `nrst_pin`, `sensors_digital`, `wifi_scan`, `pod_current`, `adc_low_range`.

When the pod connects to the cloud it advertises a `capabilities` frame. Alongside `adc_bits` / `adc_fullscale_mv` / `adc_channels` it ships the affine ADC front-end calibration as **integers** (newlib-nano's `printf` has no `%f`), which the server uses to scale raw capture counts to the true probe voltage instead of the naive count ÷ full-scale:

| Field | Meaning |
|---|---|
| `adc_cal_a_uv` | Affine intercept *a* in microvolts (`V = a + b·count`). From firmware 3.9.3 it includes this pod's own offset when the pod is calibrated, and from 3.9.4 the `ext` gain when one was measured with a DMM (see [`calibrate`](#calibrate--calibrate-the-adc-offset-on-the-current_in-input-j8)), and the frame is sent again after a `calibrate`, so the server picks the new fit up without a reconnect. |
| `adc_cal_b_nv` | Affine slope *b* in nanovolts per count. |
| `adc_cal_unwrap` | `true`: the front end is bipolar, so a 16-bit count `< 32768` is unwrapped (`count += 65536`) before scaling. |
| `adc_low_range` | `true` when the board has the ADC [low range](#adc_range--the-adc-input-range-analog-module-v3r4) (analog module v3r4 and later, firmware 3.9.5+). Analog boards only. |
| `adc_range` | `"normal"` or `"low"`: the range the pod is in, the one `adc_cal_a_uv` / `adc_cal_b_nv` are for (firmware 3.9.5+). The frame is sent again on every range change, so the server scales a capture with the range it was taken in. |
| `adc_range_fs_mv` | That range's input full scale in mV (±): about 32800 normal, 5460 low (firmware 3.9.5+). |

From firmware 3.9.3 the same three fields are also in the [`status`](#status) reply on an analog
board (from 3.9.5 with `adc_range` and `adc_range_fs_mv`) (on the LAN and through cloud tunnels, not on the cloud command channel), so a LAN client
scales captures like the server does.

The frame also says which interface carries the cloud link, read from the local address of its
TCP connection (so it is the interface in use, not only the preferred one):

| Field | Meaning |
|---|---|
| `uplink` | `"eth"`, `"wifi"`, `"usb"` (through `benchpod usb-bridge`, firmware 3.9.0+), `"wifi-bridge"` (the Ethernet port goes into a connected [Wi-Fi bridge](#wifi_set--wifi_clear) box), or `"unknown"`. Older firmware leaves the field out. The server stores it with each connection-history entry. |
| `uplink_rssi_dbm` | With `"wifi-bridge"` only: the bridge's Wi-Fi signal (dBm) when the link came up. |

The frame also carries the pod's MACs (firmware 3.10.8+), `eth_mac` and `wifi_mac`, each only when
known (as in [`status`](#status)), and not in the shortened form a frame takes when its boot-health texts
are cut. The server stores them for the web's Settings tab and keeps the last ones it saw.

---

### `la_capture` — deep raw logic-analyzer capture

Capture all 14 LA channels into PSRAM and stream them back. The reply uses the LA edge format of
[`capture_dual`](#capture_dual--simultaneous-adc--la-capture-one-trigger) (`"la":true`,
`la_edges`, `la_upto`); each word holds LA1 in bit 0 up to LA14 in bit 13. Needs `la_voltage`.

```json
{"cmd":"la_capture","samples":65536,"sample_rate_hz":2000000}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `samples` | integer | no | `256` | LA samples. The limit is the PSRAM left above a resident deep-replay waveform (up to the whole 8 MB, 2 bytes per sample). |
| `sample_rate_hz` | number (Hz) | no | max (12000000) | LA sample clock, up to 48000000 on gateware v50 and later. The pod runs the closest rate at or below it that it can reach (see below); above 12 MS/s, the nearest of 48, 24 and 16. |
| `stop_dac_after_us` | integer | no | `0` | Gateware v21+: stop a running DAC output this many µs after t0. |
| `trigger`, `trigger_timeout_ms` | object, integer | no | none | see [Capture triggers](#capture-triggers) |

The first reply packet carries `la_sample_rate_hz`, the **achieved** sample rate in Hz. Use it, not the
requested rate, as the time base:

```json
{"status":"ok","bits":16,"la_sample_rate_hz":2181818,"la":true,"la_edges":[[0,256],[11,0]],"la_upto":256,"more":true}
```

The achieved rate can be lower than the request for two reasons:

- The sample period is a whole number of 24 MHz clocks, so the rate is 24 MHz ÷ *n* (*n* ≥ 2,
  so at most 12 MS/s), rounded down from the request: 2.304 MHz runs at 24/11 = 2.18 MHz.
  Request a rate of that form (12, 8, 6, 4.8, 4, 3, 2.4, 2, … MHz) to get it exactly.
- Without `sample_rate_hz` a capture larger than the 96 KB burst buffer (about 49 000 samples)
  runs at the fastest rate that fits it, so no sample is dropped: 4.8 MS/s at 100 000 samples,
  3.4 MS/s at 300 000 and 3 MS/s from about 1 000 000. An explicit rate that does not fit the
  depth is refused (firmware 3.10.0 and later; it used to be slowed down) with both ways out in
  its args: `BP0069` with `"args":{"rate_mhz":"12.0","samples":1000000,"max_samples":65536,"fit_mhz":"3.0"}`
  (firmware up to 3.10.13 sent them as text: `"LA at 12.0 MS/s does not fit 1000000 samples: at
  most 65536 samples at 12.0 MS/s, or at most 3.0 MS/s for 1000000 samples ..."`).

Older firmware omitted `la_sample_rate_hz` from this reply, so hosts labeled the trace with the
requested rate.

#### Above 12 MS/s (gateware v50 and later)

A request above 12 MS/s runs at 48, 24 or 16 MS/s, the one nearest the request (`la_sample_rate_hz`
says which). The pod records only the moments a channel changes, at 48 MS/s, and sends them as
the same `la_edges` reply, so nothing changes for the host. The capabilities report the top rate
as `la_max_rate_hz` (48000000; 12000000 on older gateware, which runs such a request at 12 MS/s).

Its limit is how often the signals change, not the number of samples: about 6 million changes per
second, all channels together, plus a buffer of about 32 000 changes for bursts. UART, I2C, CAN
and SPI with gaps between transfers stay well below it. A signal that changes faster for longer
than the buffer lasts, such as continuous SPI at 10 MHz or more for over about 1.5 ms, ends the
capture early: the reply then holds the samples up to that point, and its first packet carries
`"truncated":"busy"` (or `"memory"` when the changes filled the free capture memory). Capture at
12 MS/s or lower for such signals. `capture_dual` takes the same rates for its LA part
(`la_sample_rate_hz` above 12000000); there, a capture that stops early fails with `"capture failed"`.

#### Pre-trigger (gateware v50 and later)

With `trigger.pre_samples`, the reply also holds up to that many samples from before the trigger,
at any rate up to 48 MS/s (the pod records the changes from the arm, so this always uses the same
method as above):

```json
{"cmd":"la_capture","samples":10000,"sample_rate_hz":24000000,"trigger":{"la":3,"edge":"falling","pre_samples":2000}}
```

The first reply packet carries `"pre_samples":N`, the samples actually returned before the
trigger: fewer than asked when the capture was armed only shortly before the trigger, or when the
signals changed often before it (the pod keeps about the last 16 000 changes before the trigger).
The trigger is at sample index N; `samples` more follow it.

#### Send and capture

`send` runs one transaction right after the capture is armed, in the same command, so a trigger on
the bus line catches it (this also works over the cloud, which runs one command at a time):

```json
{"cmd":"la_capture","samples":4096,"sample_rate_hz":12000000,"trigger":{"la":1,"edge":"falling"},
 "send":{"bus":"i2c","addr":72,"write":"Dw","read":2}}
```

| `send` | Needs | Result in the last reply packet |
|---|---|---|
| `{"bus":"i2c","addr":A,"write":"<b64url>","read":N}` | an [`i2c_start`](#i2c_start--claim-two-pins-as-an-i2c-master) session; write and read up to 32 bytes | `"send":{"bus":"i2c","ack":true,"rx":"ARc"}` as `i2c_xfer` reports it (`nack_at` on a NACK) |
| `{"bus":"spi","tx":"<b64url>"}` | an [`spi_start`](#spi_start--claim-four-pins-for-spi) session, CS not held; 1..32 bytes in one CS frame | `"send":{"bus":"spi","rx":"..."}` |
| `{"bus":"gpio","la":N,"level":0\|1}` | LA N already a gpio `output` or `open_drain` | `"send":{"bus":"gpio","la":5,"level":0}` |

Trigger on the line the transaction starts with: SDA falling (I2C START), CS falling (SPI), or the
gpio pin's edge. A transfer that fails reports `"send":{"bus":"i2c","error":"SCL held low"}`, and the
capture still returns. A `send` that does not validate (no session, bad fields) is refused before
anything is armed.

| Condition | Message |
|---|---|
| LA voltage not set | `BP0001` (`la_voltage_not_set`) |
| `samples` = 0 or too deep | `BP0067` (`samples_out_of_range`, args `max`); a resident deep-DAC waveform can be what limits it (`dac_stop` frees it) |
| An explicit `sample_rate_hz` (12 MS/s and below) too fast for the depth | `BP0069` (`la_rate_too_deep`, args `rate_mhz`, `samples`, `max_samples`, `fit_mhz`) |
| Another capture or upload is running | `BP0047` (`pod_busy`) |
| The capture did not arm | `"la capture failed"` |
| A pre-trigger capture changed faster than the pod can store | `"la capture failed: the signals changed faster than the pod can store at 48.0 MS/s (about 6 million changes per second, all channels together); capture at 12 MS/s or lower"` |
| `trigger.pre_samples` on gateware older than v50 | `BP0017` (feature `trigger pre_samples`, min 50) |

---

### `load` — upload a waveform for replay

Upload a host-supplied sample buffer into the device's shared waveform buffer so it can later be played out the DAC with `replay`. This is how you replay a **previously saved** trace: capture a run, save the returned array on the host, and when you want to play it back, upload it with `load` then `replay`.

Samples are 16-bit little-endian (2 bytes each). A RAM trace plays at most 2048 samples (4096 bytes, the DAC's BRAM); for longer traces use [`load_bin`](#load_bin--raw-binary-waveform-upload) with `"psram":true`. The trace is uploaded in chunks: each chunk's `data` is the raw sample bytes encoded as **base64url** (RFC 4648 §5, no padding), at most 239 characters (about 179 bytes) per chunk. Send the first chunk with `offset:0` (this claims the shared buffer), then successive chunks at increasing byte offsets; 150 bytes per chunk is a safe size.

The buffer is held (gated, like `capture`) from the first `offset:0` chunk until a `replay` ships it to the FPGA, the connection closes, or two minutes pass without a chunk or `replay`.

#### Request

```json
{"cmd":"load","offset":<byte offset>,"data":"<base64url>"}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `offset` | integer | no | `0` | Byte offset into the buffer. `0` starts a fresh upload and claims the buffer. |
| `data` | string (base64url) | yes | — | Raw sample bytes for this chunk. |

#### Response

```json
{"status":"ok","data":{"offset":0,"len":150,"total":150}}
```

`len` is the number of bytes decoded from this chunk; `total` is the trace length so far in 16-bit samples (the value to pass as `replay`'s `samples`, or just omit it to replay everything).

#### Error cases

| Condition | Message |
|---|---|
| `data` field missing | `"missing data"` |
| Chunk at `offset > 0` sent without a preceding `offset:0` on this connection | `"load not started"` |
| Another connection holds the buffer | `BP0047` (`pod_busy`) |
| `offset` past 4096 bytes | `"offset out of range"` |
| The chunk would take the trace past 4096 bytes (2048 samples, what a RAM `replay` plays) | `"load: the trace would be longer than 4096 bytes (2048 samples, the DAC's RAM replay limit); use load_bin with \"psram\":true for longer traces"` |
| Malformed base64url | `"invalid data"` |

---

<a id="load_bin--raw-binary-waveform-upload"></a>
### `load_bin` — raw binary waveform upload

The PSRAM destination also stages binary images for programmers such as `usb_flash`.
With this fix a digital-only pod or a pod with its analog module powered off accepts
`"psram":true` or `"psram":1` at the top level. Firmware 4.2.1 refuses both with BP0046 on
a digital-only board. RAM uploads and DAC replay still require a powered analog front end.

Arms a raw upload: after the reply the connection's next `total` bytes are the waveform (16-bit
little-endian samples), with no JSON or base64 around them. Then the connection returns to JSON and
`replay` plays the upload. Needs a stream connection (LAN socket or cloud byte tunnel).

```json
{"cmd":"load_bin","total":8192}
{"cmd":"load_bin","total":4000000,"psram":true}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `total` | integer | yes | — | Bytes that follow. RAM: at most 4096 (2048 samples). PSRAM: at most 8 MB. |
| `psram` | boolean | no | `false` | Stage into PSRAM for a deep replay (needs the deep-replay gateware image, feature `dac_deep_replay`). |

Replies: `{"status":"ok","data":{"ready":8192}}` right away, then `{"status":"ok","data":{"total":4096}}`
(in samples) once the bytes are in. An upload that gets no bytes for 30 s is dropped.

| Condition | Message |
|---|---|
| Sent on the cloud command channel | `"load_bin needs a stream connection"` |
| `total` missing | `"missing total"` |
| `total` 0 or too large | `"total out of range"` |
| Another capture or upload is running | `BP0047` (`pod_busy`) |

---

### `replay` — play a recorded trace out the DAC

Play the trace back out the DAC. The trace is whichever was most recently put there: the last `capture` or `measure` (so you can capture a signal and immediately play it back), a host-uploaded trace from `load` or `load_bin` (so you can replay a previously saved run), or a deep PSRAM upload from `load_bin` with `"psram":true`. The waveform loops continuously until `dac_stop` (or the next `generate`/`measure`/`replay`).

#### Request

```json
{"cmd":"replay","samples":<count>,"sample_rate_hz":<Hz>}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `samples` | integer | no | full recorded length | Number of samples to play, ≤ the recorded length. |
| `sample_rate_hz` | number (Hz) | no | max | DAC sample rate. Set this to the **same** rate the trace was captured at so the playback time base matches the recording. The firmware plays the nearest achievable rate (one sample takes divider + 75 cycles of the 48 MHz DAC clock from RAM, divider + 76 from PSRAM, divider ≥ 4; + 63 / + 64 on gateware 66, + 51 / + 52 on 65 and older). The default is the maximum at the DAC's 16 MHz serial clock, about 608 kS/s from RAM and 600 kS/s for a deep (PSRAM) replay. On gateware 68 and later a faster request, up to about 873 kS/s from RAM and 857 kS/s from PSRAM, plays at a 24 MHz serial clock (divider + 51 / + 52 cycles), which runs the DAC at the limit of its serial timing; a request above that is clamped to it. (716 / 706 kS/s at most on gateware 66, 873 / 857 kS/s on 65 and older.) The reply's `sample_rate_hz` is the rate it plays at. |
| `on_capture` | boolean | no | `false` | Gateware v27+: start at the next capture's t0 (the DAC co-trigger). |

#### Response

```json
{"status":"ok","data":{"samples":2048,"cotrig":false,"sample_rate_hz":80000}}
```

`cotrig` is `true` when the start waits for the next capture. `sample_rate_hz` is the sample rate the DAC plays at (S/s, rounded): the request snapped to the nearest achievable rate, or clamped to the maximum. Older firmware leaves it out and played a replay slower than requested (it left the 51-cycle frame overhead out of the rate: 80 kS/s played at 73.7 kS/s, 400 kS/s at 281 kS/s).

#### Error cases

| Condition | Message |
|---|---|
| Nothing has been captured or uploaded yet | `"nothing to replay"` |
| `samples` = 0 or greater than the recorded length | `"samples out of range"` |
| Another connection holds the buffer | `BP0047` (`pod_busy`) |
| FPGA load/start error, or a RAM trace longer than 2048 samples | `"replay failed"` |
| DAC limits are set | the [`dac_limits`](#dac_limits--dac-output-limits-for-an-external-output-stage) refusal |

#### Record → save → replay workflow

```json
{"cmd":"capture","samples":4096,"sample_rate_hz":80000}   // record a run; host saves the returned array
{"cmd":"replay","sample_rate_hz":80000}                   // play that same run straight back out the DAC
```

To replay a run saved earlier (e.g. a "normal" trace after a "fault" trace overwrote the live buffer), upload it first:

```json
{"cmd":"load","offset":0,"data":"<base64url chunk 0>"}
{"cmd":"load","offset":150,"data":"<base64url chunk 1>"}
...
{"cmd":"replay","sample_rate_hz":80000}
```

Note that the DAC outputs the recorded samples as a **voltage** waveform — replaying a current trace reproduces its shape (e.g. for a scope or downstream stage), not the original current.

---

### `dac_stop` — stop DAC output

Halt any running DAC output: a looped `replay`, a continuous `generate` (`duration_ms` 0), or a held constant. No parameters.

#### Request

```json
{"cmd":"dac_stop"}
```

#### Response

```json
{"status":"ok","data":null}
```

With DAC limits set (below), `dac_stop` also holds the DAC at the low-output end of the limits
with the path routed, and replies `{"parked_mv":3600}`.

---

### `dac_set` — hold a raw DAC level

Holds the DAC at a fixed 16-bit code, with no routing and no calibration. For a calibrated
voltage use [`dac_out`](#analog-paths--analog_path--dac_out--adc_read).

```json
{"cmd":"dac_set","code16":32768,"value":128,"divider":240}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `code16` | integer 0..65535 | one of the two | — | The 16-bit DAC code. |
| `value` | integer 0..255 | one of the two | — | The older 8-bit level, held as `value × 256`. |
| `divider` | integer | no | `2` | DAC engine clock = 48 MHz ÷ divider. |

With both, `code16` wins. Send `value` too (`code16 >> 8`) to stay compatible: firmware up to
4.0.4 has no `code16` and holds `value`.

Reply `null`. Errors: `"missing code16 (or value)"`, `"code16 out of range (0..65535)"`,
`"value out of range"`, `"dac set failed"`, and the `dac_limits` refusal when limits are set.

---

### `dac_limits` — DAC output limits for an external output stage

For a bench with a power module between a DAC output and the DUT, such as a solar simulator.
Some of those modules are **inverted**: 0 V on the DAC is their FULL output. The limits are
stored in flash, survive reboots, and are checked on every command that can move the DAC,
whichever way it arrives (LAN, cloud, USB console). The embeddedci.com server sets them from the
device wiring (output stage) when the pod connects and when the wiring changes.

#### Request

```json
{"cmd":"dac_limits"}
{"cmd":"dac_limits","path":"5v","inverted":true,"min_mv":1850,"max_mv":3600}
{"cmd":"dac_limits","enabled":false}
```

| Field | Type | Description |
|---|---|---|
| `path` | string | DAC output the module is on: `3v3`, `5v` or `12v`. Without it the request only reads. |
| `inverted` | bool | `true` = 0 V on the DAC is the module's full output. |
| `min_mv`, `max_mv` | integer | The DAC voltages the module may be given, in mV. |
| `enabled` | bool | `false` clears the limits. |

Setting does not move the DAC; the next `dac_stop`, and every boot, parks it at the
low-output end (`max_mv` when inverted, `min_mv` otherwise).

#### Response

```json
{"status":"ok","data":{"enabled":true,"path":"5v","inverted":true,"min_mv":1850,"max_mv":3600,"park_mv":3600}}
```

#### What is refused while limits are set

| Command | Refused when |
|---|---|
| `dac_out` | `v` on the limited path is outside `min_mv`..`max_mv` (path `cal1` is checked against the `5v` window) |
| `dac_control_loop` | `vmin`/`vmax` (16-bit codes) fall outside the limits; `in_trip` on an inverted stage (it trips to `vmin`, the highest output there) |
| `analog_path`, `dac_out`, `adc_read` | inverted stage only: the route disconnects the limited path (`off`, another DAC path, `cal2`, `cal1`), which leaves the module input near 0 V. `cal1` counts even on the `5v` path: it energizes K1, which disconnects the 5 V output and leaves the module input floating |
| `generate`, `dac_set`, `load`, `load_bin`, `replay`, `measure`, `dac_mux`, `cal_switch` | always: they write raw DAC codes the limits can't be checked against |
| `current_out` | always, when it has `ua`: the 4-20 mA output shares the DAC, so setting a current moves the limited path. Without `ua` it only reads the range and is allowed |

Firmware before 3.9.0 applied the same rules to the USB console's analog commands and had
`dac-limits` there; from 3.9.0 the console has no analog commands.

Between reset and the moment boot parks the DAC (after the iCE40 is up), the DAC reads 0 V.
Hold the module off with its own enable pin for that window.

---

### Analog paths — `analog_path` / `dac_out` / `adc_read`

The v2 analog front end has a DAC that can drive one of several output SMAs and an
ADC that can read one of several sources, selected by an I²C mux (U55) and four
relays (U58). Rather than flipping those by hand, address the front end by
**named path**. Each name maps to one fully-specified switch state, defined once
in firmware (`analog_path_set`), so the host never has to know the mux/relay
encoding and can't wire a path two different ways.

| Path | Meaning | ADC sees |
|---|---|---|
| `off` | Everything parked | — |
| `dac_3v3` (`3v3`) | DAC → 3.3 V output SMA | — |
| `dac_5v` (`5v`) | DAC → 5 V output SMA | — |
| `dac_12v` (`12v`) | DAC → ±12 V **bipolar** differential output SMA | — |
| `adc_ext` (`ext`, `sma`) | ADC ← front-panel input SMA | ~1 MΩ high-Z, ÷12 (low range: 1.82 MΩ, ÷2) |
| `cal1` | Internal 5 V DAC → ADC loopback | 5 V path |
| `cal2` | Internal ±12 V differential DAC → ADC loopback | ±12 V path |
| `current_in` | ADC ← 4-20 mA measurement terminal (249 Ω to ground; 100 Ω behind a 30 mA limiter from analog module v4, which also takes the low range by default, see [`adc_read`](#adc_read--route-a-source-and-return-a-calibrated-reading)) | J8 |
| `current_out` | DAC → 4-20 mA output terminal (J9) only: the DAC voltage outputs are switched off, the ADC relays stay as they are | unchanged |

The DAC output paths also open all ADC relays (the ADC returns to the external
SMA), so driving `dac_12v` and reading the ADC is a self-contained loopback of
the front end.

#### `analog_path` — apply a path (routing only)

```json
{"cmd":"analog_path","path":"cal1"}
→ {"status":"ok","data":{"path":"cal1","u55":3,"u58":9,"range":"normal"}}

{"cmd":"analog_path","path":"ext","range":"low"}      // analog module v3r4+
→ {"status":"ok","data":{"path":"adc_ext","u55":0,"u58":32,"range":"low"}}
```

`range` (firmware 3.9.5+, optional) also sets the [ADC input range](#adc_range--the-adc-input-range-analog-module-v3r4)
after routing; without it the range stays as it is. `off` and `cal2` put the range back to
`normal`. The reply's `range` is the range in use.

#### `dac_out` — route an output path **and** set a calibrated voltage

`v` (volts; `volts` up to firmware 3.10.13) is optional (omit to only route). The firmware converts volts to the DAC8551's full
16-bit code using the baked-in per-path calibration, so one step is about 50 µV on `3v3`,
76 µV on `5v` and 0.37 mV on `12v`.

```json
{"cmd":"dac_out","path":"5v","v":2.5}
→ {"status":"ok","data":{"path":"dac_5v","mv":2500,"uv":2499985,"code16":32723}}
```

| Field | Meaning |
|---|---|
| `mv`, `uv` | The voltage the chosen code gives, in millivolts and in microvolts |
| `code16` | The 16-bit DAC code now held |

`path` is `3v3`, `5v`, `12v`, `cal1` or `off` (anything else: `path must be 3v3|5v|12v|cal1|off`).
`cal1` sets the level on the 5 V stage and routes it into the ADC loopback (K1 and K4), with the
5 V calibration. K1 is a changeover relay: the 5 V output (J11) is disconnected while `cal1` is
selected, so an [`adc_read`](#analog-paths--analog_path--dac_out--adc_read) with `source` `cal1`
needs no relay switching in between. The reply's `path` is `cal1`. While
[DAC limits](#dac_limits--dac-output-limits-for-an-external-output-stage) are set on an inverted
stage, `cal1` is refused (the stage's input would float near 0 V, which is full output); on a
normal stage its level is checked against the `5v` window.

When only routing, the reply is `{"path":…,"mv":0}` with no `uv` or `code16`. Firmware up to
3.10.13 also replied `code`, the nearest 8-bit code (`-1` when only routing).

#### `current_out` — hold a current on the 4-20 mA output (J9)

J9 is an XTR116 two-wire transmitter. It is **loop powered**: an external floating supply drives the
loop and the pod only sets how much current flows. The request and the reply are in microamps.

```json
{"cmd":"current_out","ua":12000}
→ {"status":"ok","data":{"ua":12000,"code":32576,"min_ua":4016,"max_ua":20078}}

{"cmd":"current_out"}                 // the range only, nothing moves
→ {"status":"ok","data":{"min_ua":4016,"max_ua":20078}}
```

| Field | Meaning |
|---|---|
| `ua` | Request: the current to hold. Reply: the current the nearest DAC code gives |
| `code` | The 16-bit DAC code now held (0.245 µA per code) |
| `min_ua`, `max_ua` | What the output can do: the current at code 0 and at code 65535 |

The output has a fixed 4 mA live zero, so it cannot go below `min_ua` or above `max_ua`. There is no 0 mA and no 21 mA level. A request from 4000 µA up to `min_ua`
gives `min_ua`, so "4 mA" works. Anything else outside the range is refused, not clamped:

```json
{"cmd":"current_out","ua":2000}
→ {"status":"error","message":"current_out: 2000 uA is out of range. The output can do 4016 to
   20078 uA: it cannot go below the 4 mA live zero or above the top of the DAC"}
```

Nominally the current is `100 × (4.096 V / 102 kΩ + Vdac / 25.5 kΩ)` with
`Vdac = code / 65536 × 4.096 V`: 4016 to 20078 µA, the numbers in the examples here. A real
board is off by tens of µA, so the pod converts with a fit for its board revision, like the DAC
and ADC fits:

| Revision | `min_ua` | `max_ua` | From |
|---|---|---|---|
| v2 | 4016 | 20078 | the nominal values (not measured) |
| rev3 | 4055 | 20094 | one rev3 pod against a 6½-digit DMM: a line through 25 currents from 4.1 to 20 mA (within 1 µA), and 4.055 mA at the bottom, where the DAC cannot go lower |

Always take the range from the reply (or the capabilities frame), never from this table. The
fit is per revision, not per pod: the output has no per-pod calibration.

**The DAC is shared.** The transmitter follows the DAC on every analog path, and the 3.3 V, 5 V
and ±12 V outputs use the same DAC:

- `current_out` with `ua` switches the DAC voltage outputs off first (path `current_out`), so
  they do not follow the current. The ADC relays are not touched: a `current_in` or `ext`
  reading keeps working.
- A voltage output (`dac_out`, `generate`, `replay`, the control loop) also moves the loop
  current: about `4.02 mA + 0.0627 mA × code` for the 8-bit `code` that `dac_out` returns.
  Path `off` does not park the loop: DAC code 0 is `min_ua`.
- `dac_stop` stops a waveform but leaves the DAC where it was. Send `{"cmd":"current_out","ua":4000}`
  to go back to 4 mA.
- To play a waveform as a current, set a current first (that switches the voltage outputs off),
  then use `generate` or `load_bin` + `replay` with codes computed from `min_ua` / `max_ua`:
  `ua = min_ua + code16 × (max_ua − min_ua) / 65535`, or `generate` with `amplitude_ua` and
  `offset_ua`.
- While [DAC limits](#dac_limits--dac-output-limits-for-an-external-output-stage) are set,
  `current_out` with `ua` is refused.

**Wiring.** The transmitter does not source current. An external supply powers the loop:

```
supply +  →  J9 pin 1 (plus)
J9 pin 2 (minus)  →  receiver  →  supply −
```

The supply needs at least 8 V plus 20 mA times the receiver resistance (13 V for 249 Ω), and
at most 30 V. Pin 1 has a series diode, so a reversed supply gives no current and no damage.

**The loop supply must float.** J9 pin 2 is not ground: it sits up to 0.5 V below pod ground,
across the transmitter's internal sense resistor. That resistor is how the current is
regulated, so nothing else in the loop may connect to pod ground.

- Use a supply whose output is isolated from pod ground and from earth. The pod's own 5 V and
  0-20 V outputs cannot power the loop.
- Do not connect supply minus, or the low side of the receiver, to pod ground.
- J9 cannot be wired to the pod's own measurement terminal J8, because J8 is a resistor to pod ground (249 Ω, or 100 Ω from analog module v4).
- A target whose loop input is referenced to a ground it shares with the pod (through SWD or
  UART wiring) cannot be driven either. Use an isolated loop input on the target.
- If the loop does touch pod ground, the current bypasses the sense resistor, is no longer
  regulated, and sits near the transmitter's 32 mA limit regardless of the DAC.

To measure the loop current with the pod, put a resistor between J9 pin 2 and supply minus and
connect the ADC input SMA center to supply minus, with the SMA shell left open. `adc_read ext`
then reads a negative voltage, `-(R + 25 Ω) × I`. `hwe2e/benchpod_current_loop_hw_test.go` in
embeddedci-server does this.

The pod cannot see the loop: with no supply or an open loop, `current_out` still replies ok.

The [features table](#features-table) has `current_out` when the firmware supports it. The cloud
capabilities frame has the range as `current_out_min_ua` / `current_out_max_ua`.

#### `adc_read` — route a source **and** return a calibrated reading

`source` is `ext` (default) / `cal1` / `cal2` / `current_in`. The firmware routes the
source, waits for the relays to settle (what is left of 20 ms since the route last changed: no
wait when the source was already routed that long, also after a `dac_out` level change on it),
averages a short 16-sample burst,
applies that source's ADC calibration, and returns millivolts plus the raw 16-bit
count and the burst's peak-to-peak spread in counts (`span`). The front-SMA input
is high-impedance (~1 MΩ); its ÷12 divider is in the shared analog front end and
already baked into the calibration, so `mv` is the true voltage at the input SMA
with no further scaling.

The shared front end is **inverting**, which puts 0 V at count ≈ 65538 — just past
the 16-bit top. A near-zero or negative input therefore wraps to a small count and
is **unwrapped** (`count += 65536`) before the fit is applied. That unwrap belongs
to the front end, so it happens for **every** source, and the burst is averaged on
the 16-bit circle *before* the unwrap — every source's quiet operating point sits
within a few counts of the wrap, so averaging raw counts first turns a burst that
straddles it into a plausible-looking reading wrong by tens of volts.

If the burst is wider than ~1024 counts the input is still **moving** (a DAC left
driving the node by a preceding `measure`/`generate`, say) and has no single
voltage, so `adc_read` returns an **error** naming the span rather than averaging
it. Stop the DAC (`dac_stop`) or let the node settle and read again.

`range` (firmware 3.9.5+, optional): `normal` or `low` switches the
[ADC input range](#adc_range--the-adc-input-range-analog-module-v3r4) before the reading
(`low` needs analog module v3r4+ and is refused for `cal2`). Without it the reading is taken in the
range the pod is in. From 3.9.5 the reply also says which:

| Field | Meaning |
|---|---|
| `range` | `normal` or `low`: the range the reading was taken in, and scaled with |
| `fullscale_mv` | That range's input full scale (±), from this pod's fit: about 32800 normal, 5460 low |
| `overrange` | `true` when a sample of the burst sat on one of the ADC's rails (code 0x7FFF or 0x8000): the input is past `fullscale_mv` and `mv` is only a bound. Use the normal range |

From firmware 3.10.7 the reply also has `uv`: the same reading in microvolts. `mv` is rounded to
a whole millivolt, which hides most of what the low range resolves (about 167 µV per count, and the
16-sample average goes below one count); use `uv` when you need it.

```json
{"cmd":"adc_read","source":"ext"}
→ {"status":"ok","data":{"source":"adc_ext","mv":11980,"uv":11980214,"count":63037,"span":4,"range":"normal",
   "fullscale_mv":32856,"overrange":false}}

{"cmd":"adc_read","source":"ext","range":"low"}       // ~167 uV per count instead of ~1 mV
→ {"status":"ok","data":{"source":"adc_ext","mv":1203,"uv":1202736,"count":58322,"span":9,"range":"low",
   "fullscale_mv":5462,"overrange":false}}

{"cmd":"adc_read","source":"cal1"}   // DAC still playing a waveform into the loopback
→ {"status":"error","message":"adc_read: input not settled on cal1 (51811 counts pk-pk
   over the 16-sample burst, limit 1024). Stop the DAC (dac_stop) or let the node settle"}
```

`current_in` is the 4-20 mA measurement terminal (J8). Its reply has two more fields:

- `ua`: the loop current in µA. The pod reads the voltage across its sense resistor, so
  `ua = uv × 1000 / sense_mohm`. On analog modules up to v3r4 that is 249 Ω: 4 mA is 996 mV
  and 20 mA is 4980 mV. From analog module v4 it is 100 Ω: 4 mA is 400 mV and 20 mA is 2 V.
- `sense_mohm` (firmware 3.10.13+): the resistance `ua` was computed with, in milliohms.
  249000 up to module v3r4. From v4 it is 100 Ω in parallel with the ADC input divider, whose
  current also comes from the loop: 99990 in the normal range, 99995 in the low range.
- `offset_mv`: this pod's calibration offset, which is already taken out of `mv` and `ua`
  (see [`calibrate`](#calibrate--calibrate-the-adc-offset-on-the-current_in-input-j8)). It is 0 on a pod that was
  never calibrated.

`count` is always raw.

**From analog module v4** (firmware 3.10.13+) the 4-20 mA input changes. No v4 module is built yet: the v4 values in this table and the next paragraph are calculated from the design and the part datasheets, not measured.

| | Module up to v3r4 | Module v4 and later |
|---|---|---|
| Sense resistor | 249 Ω | 100 Ω, 0.1 % |
| Protection | none in series | series diode and a 30 mA current limiter |
| Voltage the pod takes from the loop at 20 mA | about 5 V | about 4.3 V |
| Sense voltage at 4 / 20 mA | 0.996 / 4.98 V | 0.4 / 2.0 V |
| Range `current_in` reads in by default | the range in use (`normal` unless set) | `low` |
| Resolution | about 4 µA per count (`normal`) | about 1.7 µA per count (`low`), about 10 µA (`normal`) |
| Measurable current | 0 to about 21 mA (`low`), more in `normal` | 0 to the limiter's 28.5 to 31.5 mA |

The limiter's datasheet range is 28.5 to 31.5 mA (30 mA nominal, it differs per part), so by
design a supply wired straight to J8 cannot overload the resistor. A reading near 30 mA that does
not follow the loop is the limiter, not the transmitter. The diode blocks a reversed loop, so it
should read 0. The ADC reads at the resistor, after the diode and the limiter, so their drop does not enter
the reading.

On a v4 module, routing `current_in` without a `range` (here, in `analog_path` and in a
capture) switches the ADC to the [low range](#adc_range--the-adc-input-range-analog-module-v3r4)
by itself: 31.5 mA is 3.15 V, well inside its ±5.46 V. The next path that moves the relays (any
source or output but `current_out`) puts the range back to normal, so the ±12 V output is not
held to ±5 V afterwards. Ask for `"range":"normal"` to read `current_in` in the normal range, or
`"range":"low"` to keep the low range after it. The module revision comes from the module's
ID EEPROM (see [`module`](#module--the-analog-module-and-its-eeprom)), read at boot.

```json
{"cmd":"adc_read","source":"current_in"}
→ {"status":"ok","data":{"source":"current_in","mv":3985,"uv":3985402,"count":61562,"span":6,"range":"normal",
   "fullscale_mv":32856,"overrange":false,"offset_mv":10,"ua":16004,"sense_mohm":249000}}

{"cmd":"adc_read","source":"current_in"}   // analog module v4: the low range by default
→ {"status":"ok","data":{"source":"current_in","mv":1600,"uv":1600212,"count":55938,"span":5,"range":"low",
   "fullscale_mv":5462,"overrange":false,"offset_mv":10,"ua":16003,"sense_mohm":99995}}
```

Firmware up to 3.3.0 used a different name for this source. That name is no longer accepted.

#### `adc_range` — the ADC input range (analog module v3r4)

Analog module v3r4 adds a relay (K5) that swaps the bottom leg of the ADC input divider:

| Range | Divider | Full scale | Resolution | Input impedance |
|---|---|---|---|---|
| `normal` (default) | 910k / 82.5k, about ÷12 | ±32.8 V | ~1 mV per count | ~1 MΩ |
| `low` | 910k / 910k, ÷2 | ±5.46 V | ~167 µV per count | 1.82 MΩ |

The ADC has a gap of about 3 counts at its zero crossing: a signal crossing 0 V jumps by that much, and one resting at 0 V can flip across it, which looks like extra noise. Readings away from 0 V are not affected, and calibration does not remove it.

The low range gives about 6x the resolution on signals up to ±5 V. **Use 1x leads**: its
1.82 MΩ input does not match a 10x scope probe, which expects 1 MΩ.

The divider is in front of every ADC source, so the range applies to `ext`, `cal1` and
`current_in` (4-20 mA is 0.996 to 4.98 V, inside the low range; 0.4 to 2 V from module v4, which
reads `current_in` in the low range by default). `cal2` (±12 V) has no low range.
The range stays until it is changed, `analog_path` `off` or `cal2` is routed, or the pod restarts;
each of those puts it back to `normal`. Older boards (and modules before v3r4, whose EEPROM says a
revision below 3.4) have no K5: the range is always `normal` there and `low` is refused. The pod
reads the module revision at boot, so restart it after programming a module's EEPROM.

```json
{"cmd":"adc_range"}
→ {"status":"ok","data":{"range":"normal","supported":true,"fullscale_mv":32856,
   "normal_fullscale_mv":32856,"low_fullscale_mv":5462,"adc_cal_a_uv":65708158,"adc_cal_b_nv":-1002644}}

{"cmd":"adc_range","range":"low"}
→ {"status":"ok","data":{"range":"low","supported":true,"fullscale_mv":5462,
   "normal_fullscale_mv":32856,"low_fullscale_mv":5462,"adc_cal_a_uv":10923784,"adc_cal_b_nv":-166687}}

{"cmd":"adc_range","range":"low"}          // a board without K5
→ {"status":"error","message":"range: the low range needs analog module v3r4 or later"}
```

| Field | Meaning |
|---|---|
| `range` | The range in use |
| `supported` | The board has the low range |
| `fullscale_mv` | The full scale (±) of the range in use, from this pod's `ext` fit |
| `normal_fullscale_mv`, `low_fullscale_mv` | Both ranges' full scale (`low_fullscale_mv` only when supported) |
| `adc_cal_a_uv`, `adc_cal_b_nv` | The `ext` fit of the range in use, as in the [capabilities frame](#capabilities-frame--adc-calibration-fields): scale captures with it from now on |

Switching waits 10 ms for the relay (1.4 ms operate, 1.3 ms release) and the divider to settle
before it replies, so a capture sent next sees the new range. Captures are raw counts: the
capabilities frame and `status` carry the fit of the range in use (`adc_cal_a_uv`,
`adc_cal_b_nv`, `adc_range`), and the frame is sent again on every change. A sample on an ADC rail
(code 0x7FFF or 0x8000) is past the range's full scale. Set the range before starting the control
loop: its input map uses the fit of the range in use when it starts.

**Calibration.** The low range is the normal fit times the divider ratio
(82.5k/992.5k ÷ 0.5 ≈ 0.1662), offset included: the offset arises after the divider, so the
`calibrate` zero (J8 open) serves both ranges. The resistors' tolerance (1 %) leaves the
uncalibrated low range within a few percent. `{"cmd":"calibrate","adc":"cal1","range":"low"}`
measures this pod's low-range gain through the `cal1` loopback (the 5 V output at 1 V and 4 V, inside
the ±5.46 V range) and stores it; one gain serves every source, since K5 changes the same divider
for all of them. It needs what `adc` `cal1` needs (the offset and the 5 V output's DMM line), and
refuses a gain more than 5 % off. See [`calibrate`](#calibrate--calibrate-the-adc-offset-on-the-current_in-input-j8).

**Self-test.** `{"cmd":"adc_range","test":true}` drives the 5 V output into the `cal1` loopback at
1 V and 3.5 V (under 4 V, inside the low range) and reads each point in both ranges, each with its
own fit. A point passes when both readings agree with the set point and each other within 5 % +
30 mV: an uncalibrated low range passes, a relay that does not switch (6x off) does not. Takes
about 0.5 s, leaves the outputs off and the range `normal`, and is refused while
[DAC output limits](#dac_limits--dac-output-limits-for-an-external-output-stage) are set.

```json
{"cmd":"adc_range","test":true}
→ {"status":"ok","data":{"points":[{"set_mv":1000,"normal_mv":1001,"low_mv":999,"ok":true},
   {"set_mv":3500,"normal_mv":3502,"low_mv":3497,"ok":true}],"pass":true,"range":"normal"}}
```

**The ±12 V output in the low range** (firmware 3.10.7+). The ±12 V output reaches the ADC
through the front SMA when the two are cabled together (the `calibrate` `adc` `ext` setup), and
the low range reads only ±5.46 V. So while the ADC is in the low range, the ±12 V output stays
within ±5 V:

- `dac_out` on `12v` with more than 5 V either way is refused, as is any held level past it
  (an analog sensor's value, SCPI). ±5 V itself is allowed.
- A waveform, replay, raw code or control loop on the ±12 V output (`generate` on `12v` or with
  `"route":false` while it is routed, `dac_set`, `load`, `load_bin`, `replay`, `measure`,
  `dac_control_loop`) is refused: its samples are not checked one by one.
- Switching to the low range (`adc_range`, or `range` on `analog_path` and `adc_read`) is refused
  while the ±12 V output holds more than ±5 V, or after a waveform or loop played on it. Route
  `off` or hold a level within ±5 V first.

The other outputs are not affected (the 5 V output tops out at about 4.98 V), and neither is the
normal range: there the ±12 V output keeps its full range. Calibration is not affected: the low
range is calibrated through `cal1` (the 5 V output), and the `cal2` and `ext` steps run in the
normal range.

```json
{"cmd":"adc_range","range":"low"}
{"cmd":"dac_out","path":"12v","v":6}
→ {"status":"error","message":"refused: the ADC is in the low range (+-5.46 V full scale), and 6000 mV on the 12v output is past +-5000 mV. Switch the ADC to the normal range first: {\"cmd\":\"adc_range\",\"range\":\"normal\"}"}
```

The `adc_low_range` fact is in `hw` on a board with the low range, and `status` (LAN and
tunnels) has `adc_range` and `adc_range_fs_mv`. `cal_switch` reports K5 as `low_range`.

#### `calibrate` — calibrate the ADC offset on the `current_in` input (J8)

Reading existing calibration works without code blobs. On RAM builds, measuring, saving or clearing calibration requires the matching [xip blob](#xip--code-that-runs-from-the-w25q) and an idle sample buffer.

`current_in` is the 4-20 mA terminal J8: pin 1 goes through a 249 Ω resistor to pod ground and
pin 2 is ground. The pod reads the voltage across that resistor, so 4 mA is 996 mV and
20 mA is 4980 mV. From analog module v4 the resistor is 100 Ω behind a series diode and a
30 mA current limiter: 4 mA is 400 mV and 20 mA is 2 V (see [`adc_read`](#adc_read--route-a-source-and-return-a-calibrated-reading)). The
calibration is the same on both: the offset is measured with J8 open, at 0 V.

Every ADC source is scaled with a fit, `volts = a + b × count`. The fits are built into
the firmware and are the same on every pod. Each pod still has its own offset, from part
tolerances in the ADC front end: measured from +13 mV to -50 mV at the input on pods of one
batch. `calibrate` measures that offset on `current_in` and stores it on the pod.

All four ADC sources (`ext`, `current_in`, `cal1`, `cal2`) share the same front end after the
input relays, so the offset is the same for all of them. From firmware 3.9.3 the pod takes it
out of every source's fit: `adc_read`, captures (through `adc_cal_a_uv` in `status` and the
capabilities frame) and the control loop's input map. Older firmware applies it to
`current_in` only.

Disconnect J8 first. With nothing connected the terminal is at 0 V, so the pod needs no
reference.

| Request | What it does |
|---|---|
| `{"cmd":"calibrate","source":"current_in"}` | Calibrate `current_in` with J8 disconnected, store the result, return it |
| `{"cmd":"calibrate"}` | Return the stored calibration |
| `{"cmd":"calibrate","clear":true}` | Remove it and go back to the built-in fits (from 3.9.4 also the DMM parts below) |
| `{"cmd":"calibrate","clear":"offset"}` | Remove one part only: `offset`, `dac` or `adc` (firmware 3.9.4+; from 3.9.5 `adc` also clears the low-range gain) |
| `{"cmd":"calibrate","adc":"cal1","range":"low"}` | The [low range](#adc_range--the-adc-input-range-analog-module-v3r4)'s gain through the `cal1` loopback (analog module v3r4+, firmware 3.9.5+) |

```json
{"cmd":"calibrate","source":"current_in"}
→ {"status":"ok","data":{"source":"current_in","calibrated":true,"offset_mv":4,"offset_uv":4356,
   "a_uv":65828041,"b_nv":-1004471,"count":65535,"span":6,"samples":512}}

{"cmd":"calibrate"}
→ {"status":"ok","data":{"source":"current_in","calibrated":true,"offset_mv":4,"offset_uv":4356,
   "a_uv":65828041,"b_nv":-1004471}}

{"cmd":"calibrate","clear":true}
→ {"status":"ok","data":{"source":"current_in","calibrated":false,"offset_mv":0,"offset_uv":0,
   "a_uv":65832397,"b_nv":-1004471}}
```

| Field | Meaning |
|---|---|
| `calibrated` | `true` when this pod has its own calibration stored |
| `offset_mv` | The offset in mV, rounded. `adc_read` reports the same value |
| `offset_uv` | The offset in µV, as stored |
| `a_uv`, `b_nv` | The fit the pod now uses for `current_in`: `a` in µV and `b` in nV per count, the same units as `adc_cal_a_uv` / `adc_cal_b_nv` in the [capabilities frame](#capabilities-frame--adc-calibration-fields). Unwrap the count first, as for every source |
| `sense_mohm` | The resistance a `current_in` voltage is turned into the loop current with, in milliohms, for the range in use: 249000 up to analog module v3r4, from v4 99990 (normal) or 99995 (low). Loop current = volts × 1000 / `sense_mohm` (firmware 3.10.13+) |
| `count`, `span` | Raw mean count and peak-to-peak spread of the measurement (calibrate only) |
| `samples` | Samples averaged (calibrate only) |
| `dac`, `adc_gain_ppm`, `dmm` | The DMM-guided parts (firmware 3.9.4+), see [below](#dmm-guided-calibration-firmware-394) |
| `adc_comp` | The recorded frequency response of the ADC input (firmware 3.9.5+), `hf_dc_e4` and `c_top_ff`, or `null`. See [below](#adc-frequency-response-record-firmware-395) |
| `stored` | Where the calibration in use is kept (firmware 3.10.1+): `"module"` (also in the analog module's EEPROM, digital v3r3, see [`module`](#module--the-analog-module-and-its-eeprom)), `"pod"` (only the pod's flash) or `"none"` |

The measurement averages 32 bursts of 16 samples, the same burst `adc_read` takes. It
takes about 0.3 s and leaves the `current_in` path routed.

A reading outside ±150 mV is refused, because it means something is driving J8 (older
firmware: ±50 mV). The old calibration stays in place.

```json
{"cmd":"calibrate","source":"current_in"}   // a 4 mA loop is still connected
→ {"status":"error","message":"calibrate: current_in reads 996 mV, it must be within +/-150 mV of zero.
   Something is driving J8. Disconnect it and try again"}
```

The calibration is stored in flash. It survives a reboot and a firmware update. Only the
offset is calibrated: the gain uses the built-in fits (within 0.3 % on measured pods), because
calibrating it needs a reference voltage (see the DMM-guided calibration below). On `cal1` and
`cal2` the DAC output stages add a few mV of their own on top. The [features table](#features-table) has `calibrate`
when the firmware supports it.

##### DMM-guided calibration (firmware 3.9.4)

With a bench DMM the pod can also take out what is left after the offset: its own DAC offset and
gain per output path, and then the ADC gain per source. Every step is optional and saved on its
own; a path or source without one keeps the built-in fit. The [features table](#features-table) has `cal_dmm` when
the firmware takes these forms.

| Request | What it does |
|---|---|
| `{"cmd":"calibrate","dac":"5v","code1":13069,"uv1":995900,"code2":52374,"uv2":3992900}` | Store this pod's line for a DAC output path (`3v3`, `5v`, `12v`) from two points: the 16-bit code the pod drove and what the DMM read on that output's SMA, in µV |
| `{"cmd":"calibrate","adc":"cal1"}` | Measure and store an ADC source's gain (`cal1`, `cal2`, `ext`) through a loopback |

**Five-point bipolar calibration.** When a calibration read returns `bipolar5:true`, disconnect
the DUT and measure the `12v` output at −11.5, −5, 0, +5 and +11.5 V in order. Send
`{"cmd":"calibrate","dac":"12v5", …}` with integer fields `code1`, `uv1` through `code5`,
`uv5` from the actual 16-bit codes and DMM readings in microvolts. Each segment must
increase and be within 2% of nominal gain. The pod interpolates between measured pairs,
extends the outer segments to the DAC endpoints and rounds to the nearest available code.
This applies to voltage commands and every calibrated waveform sample. Limits use the same map.
`dac.12v.points` is 5 when active. The line fields summarize the two outer anchors only.
A two-point `12v` write replaces the curve. Other paths and ADC gains are independent.
Five-point records use version 3 in flash and module EEPROM. Firmware supporting only
version 2 cannot read them. Restore a two-point line before downgrading.

**DAC lines.** Drive each set point with [`dac_out`](#dac_out--route-an-output-path-and-set-a-calibrated-voltage)
and keep the `code16` of its reply, read the DMM, then send both points. Use points well inside
the range and away from the output floor near 0 V: 0.5 and 3.0 V on `3v3`, 1.0 and 4.0 V on `5v`,
-5 and +5 V on `12v`. Disconnect the DUT from the output first. From then on every DAC user
converts with this pod's line: `dac_out`, the calibrated `generate`, the DAC output limits. The
4-20 mA output keeps its own fit, and commands that take raw codes are not converted.

The pod refuses (and keeps the old line) when the codes are less than 16384 apart, when a reading
is more than 100 mV + 2 % from what the built-in line gives at that code (the DMM is on another
output or not on DC volts), or when the two readings give a gain more than 2 % off the built-in one.

```json
{"cmd":"calibrate","dac":"5v","code1":13069,"uv1":995900,"code2":52374,"uv2":12000}
→ {"status":"error","message":"calibrate: the DMM reads 12 mV where the 5v output gives about 4000 mV
   at code 52374. Is the DMM on the 5v SMA, set to DC volts? Nothing was stored"}
```

**ADC gains.** Once an output path has its DMM line it is a known source. The pod drives two set
points through a loopback and compares what the ADC reads (offset removed) with what the output
now puts out: `cal1` through the 5 V output (1 and 4 V), `cal2` through the ±12 V output (-5 and
+5 V), and `ext`, the front SMA, through an SMA cable from the ±12 V output to the ADC input (-5
and +5 V). `current_in` is scaled like `cal1` and follows its gain. A source then reads
`volts = g × (a + b × count - offset)`: 0 V stays 0 V, and the gain does not depend on the
offset, so either can be redone alone. The measurement takes about 0.7 s and switches the outputs
off afterwards. It needs the ADC offset calibrated and the driving path's DMM line, and refuses a
gain more than 2 % off (for `ext`: is the cable connected?). The capabilities frame is sent again
after an `ext` gain, so captures scale with it.

Both forms are refused while [DAC output limits](#dac_limits--dac-output-limits-for-an-external-output-stage)
are set: clear them, calibrate, set them again. The J8 offset does not move the DAC and stays allowed.

```json
{"cmd":"calibrate","adc":"cal1"}
→ {"status":"ok","data":{"source":"current_in","calibrated":true,"offset_mv":-50,"offset_uv":-50210,
   "a_uv":65758368,"b_nv":-1002716,
   "dac":{"3v3":null,"5v":{"a_uv":-609,"b_pv":76249841,"offset_uv":-3127,"gain_ppm":-996},"12v":null},
   "adc_gain_ppm":{"cal1":1850,"cal2":null,"ext":null},"dmm":true,
   "measured":{"v1_uv":995900,"v2_uv":3992900,"r1_uv":994100,"r2_uv":3985500,"residual_uv":1200}}}
```

| Field | Meaning |
|---|---|
| `dac.<path>` | This pod's line, `volts = a + b × code16` with `a_uv` in µV and `b_pv` in pV per 16-bit code; against the built-in line its `offset_uv` (at 0 V on `12v`, at code 0 on the others) and `gain_ppm`. `null`: the built-in line |
| `adc_gain_ppm.<source>` | The gain correction in ppm. `null`: the built-in gain |
| `range` | On a board with the [low range](#adc_range--the-adc-input-range-analog-module-v3r4) (firmware 3.9.5+): the range `a_uv` / `b_nv` are for, the range in use |
| `adc_low_gain_ppm` | The [low range](#adc_range--the-adc-input-range-analog-module-v3r4)'s gain correction in ppm, against the divider's nominal ratio; `null`: not measured. Only on a board with the low range (firmware 3.9.5+) |
| `dmm` | `true` when any DMM part is stored |
| `zero_count_mc` | The raw zero the offset is derived from: the mean count `current_in` read with J8 open, unwrapped, in thousandths of a count (firmware 3.9.4+, only when calibrated) |
| `measured` | After an `adc` run: what the output put out (`v1_uv`, `v2_uv`), what the ADC read before the gain (`r1_uv`, `r2_uv`) and the mean offset left after it (`residual_uv`) |

##### ADC frequency response record (firmware 3.9.5+)

```json
{"cmd":"calibrate","comp_hf_dc_e4":9678,"comp_c_top_ff":9360}
```

Records what a frequency sweep through the `cal1` loopback measured on this pod: the high-frequency
gain of the ADC input divider against its DC gain, times 10000 (`comp_hf_dc_e4`, 5000 to 15000), and
the fitted capacitance of the divider's top leg in femtofarads (`comp_c_top_ff`, 1000 to 65000).
Both go together. It is a record only: **no reading is scaled with it**, and DC accuracy does not
depend on it. Out of range is refused. `{"cmd":"calibrate","clear":"adc"}` and `"clear":true` remove it.

**What the pod stores** (firmware 3.9.4+): raw measurements, never a fit. The mean count with J8
open (the zero), the two codes and DMM readings per DAC output, and the two counts and input
voltages per ADC source. Every fit is derived from them at boot, with the general fits built into
that firmware: the offset is the general `cal1` fit at the zero count, a DAC line goes through its
two points, and a gain is the slope of its two points over the general fit's slope. So a general
fit measured again in a later firmware never changes what a stored value means, and J8 open keeps
reading 0 V.

A pod updated from firmware 3.4.0 to 3.9.3 keeps its offset: that firmware stored it in µV on the
general fit of its day, which the pod converts to the zero count once, exactly. Every save also
writes a copy in the old format (the offset in µV) that older firmware reads, so going back to
firmware 3.4.0 to 3.9.3 keeps the offset (the DMM parts are not used there). What the older
firmware then calibrates or clears is what a later update finds.


#### Loopback / self-cal examples

```json
// Self-cal the 5 V path (no external wiring): drive 2.5 V, read it back.
{"cmd":"dac_out","path":"5v","v":2.5}
{"cmd":"adc_read","source":"cal1"}          // → ~2500 mV

// Measure an external signal on the ADC input SMA (high-Z ÷12 front end):
{"cmd":"adc_read","source":"ext"}
```

The low-level `dac_mux` (U55 mux: `ctrl1_sel` 0=3V3/1=5V/2=12V/3=12V_ADC,
`ctrl2_sel` 0=12V_VMID/1=ADC_VMID/2=GND) and `cal_switch` (U58 relays: `cal1`,
`cal2`, `current_in`, `cal_path`; `cal1`+`cal2` are mutually exclusive) commands
remain available for diagnostics, but prefer the named paths above.

---

### `test` — synthetic diagnostic pattern

Builds a known 16-bit pattern in the STM32 (the FPGA, ADC and analog front end are not touched) and returns it in the same chunked format as `capture`. Useful for verifying TCP, JSON, chunking and base64 decoding on their own.

#### Request

```json
{"cmd":"test","pattern":"<sine|counter|ramp|const>","value":<0-65535>,"samples":<count>}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `pattern` | string | no | `sine` (or `const` if `value` is given) | `"sine"`, `"counter"`, `"ramp"`, or `"const"` |
| `value` | integer 0-65535 | no | `65535` (used only for `const`) | Constant sample value |
| `samples` | integer | no | `256` | 1 to `4096` |
| `enc` | string | no | `"b64"` | `"dec"` for decimal `data` |

#### Patterns

| `pattern` | Output | Visual character |
|---|---|---|
| `sine` | One full sine period across `samples`, centred at 32768, amplitude 25000 | Smooth curve, easy to spot in a plot |
| `counter` | `0,1,2,…` (the sample index) | Each sample is unique, so dropped or reordered samples are easy to spot |
| `ramp` | Linear `0 → 65535` across all samples | Monotonic linear ramp |
| `const` | Every sample = `value` | Constant: verifies chunking and value flow |

#### Response

Same chunked format as `capture`: the first packet uses `"status":"ok"` (with `"bits":16`), the ones after it `"status":"chunk"`, and the last has `"more":false`.

#### Examples

```json
{"cmd":"test"}
```
→ 256-sample sine wave (default).

```json
{"cmd":"test","pattern":"counter","samples":1024}
```
→ 1024 samples `0,1,2,…,1023`.

```json
{"cmd":"test","value":65535}
```
→ 256 samples of `65535`.

#### Error cases

| Condition | Message |
|---|---|
| `samples` = 0 or > 4096 | `"samples out of range"` |
| Unknown `pattern` | `"unknown pattern (use sine\|counter\|ramp\|const)"` |
| Another capture or upload is running | `BP0047` (`pod_busy`) |

---

### `status` — firmware and connection info

Returns the firmware version, network and cloud state, board and gateware details, health
counters, and what a client needs to look the pod's features up in the
[features table](#features-table): `features_rev`, `fpga_image` and the hardware facts `hw`.

#### Request

```json
{"cmd":"status"}
```

No parameters. Firmware 3.10.11 to 3.10.13 took `"caps":false` to leave out the `caps` list
older clients read; firmware 4.0.0 has no such list and ignores `caps`, so a client may keep
sending it.

#### Response (abridged)

```json
{"status":"ok","data":{"device":"benchpod","version":"3.7.0","board":"stm32h563","net":"ready",
 "ip":"192.168.1.220","rssi_dbm":null,"wifi":"connected","cloud":"connected",
 "usb":{"net":true,"enabled":true,"link":true,"ip":"10.237.8.85","host_ip":"10.237.8.86","source":"default","source_ma":500},
 "adc_bits":16,"adc_fullscale_mv":4096,"adc_channels":1,"la_vccio_mv":3300,
 "adc_cal_a_uv":65758736,"adc_cal_b_nv":-1002644,"adc_cal_unwrap":true,
 "board_rev":"v3","nrst_pin":true,"flash_kb":2048,
 "sig_policy":"required","sig_keys":3,"lan_policy":"open",
 "lease":{"held":false,"holder":"","left_s":0},"gateware":47,"gateware_embedded":47,
 "psram":"ok","psram_ok":true,"reset":"power-on","last_crash":"","analog":true,
 "safe_mode":false,"safe_reason":"","features_rev":8,"api":2,"min_client_api":2,
 "fpga_image":"loop","hw":["wifi","usb_cc"]}}
```

#### Short form

The cloud command channel caps a reply's size (1791 bytes). From firmware 3.10.5 `status` sent
there is the short form, marked `"short_form":true`. It leaves out what a cloud client reads
elsewhere:

| Left out | Where to read it |
|---|---|
| `lan_tls` | the [`lan_tls`](#lan_tls--the-lan-api-over-tls) command |
| `lease` | the server, which owns the cloud lease |
| `local_lease` | the server, from the pod's `lease.local` frames (see [Pod lease](#pod-lease)) |
| `module` | the [`module`](#module--the-analog-module-and-its-eeprom) command |
| `adc_cal_a_uv`, `adc_cal_b_nv`, `adc_cal_unwrap`, `adc_range`, `adc_range_fs_mv` | the [capabilities frame](#capabilities-frame--adc-calibration-fields) |
| `stacks`, `lwip_mem_max`, `lwip_mem_size`, `pbuf_pool_max`, `pbuf_pool_size`, `malloc_failures`, `rx_dropped`, `tx_dropped`, `board_rev_mv` | [`diag`](#diag--heap-stack-and-network-diagnostics) (firmware 3.10.9+; earlier, the full form) |

It also cuts `last_crash` and `safe_reason` to 48 characters, writing any character JSON would
escape as `?`, and adds `"boot_health_cut":true` when it cut one; the capabilities frame has both
in full. Everything else, the facts and `usb` included, is the same as the full form.

LAN, USB and the cloud byte tunnels get the full form. A full form larger than the connection
takes in one piece (2047 bytes, for example with a long crash report) comes as the short form
too, so a LAN client that reads the calibration from `status` checks
`short_form` and reads them again (or warns) when it is set. Firmware 3.10.9 moved the
diagnostics to [`diag`](#diag--heap-stack-and-network-diagnostics) so a running pod's full form
stays a few hundred bytes under that limit; instead of the error `status too large for this connection` that firmware up to 3.10.4 sent.
Firmware 3.10.4's full `status` could be larger than the cloud channel takes (with the USB network
adapter up and a lease held), so connecting to it over the cloud failed with
`BP0054` (`cloud_reply_too_large`).

#### Response fields

| Field | Type | Description |
|---|---|---|
| `device` | string | Always `"benchpod"`. |
| `version` | string | Firmware version. |
| `board` | string | Board name this firmware was built for. |
| `net` | string | `"ready"` when the Ethernet or Wi-Fi interface has an address, else `"disconnected"`. |
| `ip` | string | The pod's IP (Ethernet preferred over Wi-Fi), or `"0.0.0.0"`. |
| `rssi_dbm` | number or `null` | The Wi-Fi bridge's signal (dBm) while `wifi` is `"bridge connected"`, else `null`; the built-in Wi-Fi's signal is `wifi_status` `rssi_dbm` (firmware 4.0.0). |
| `wifi` | string | Wi-Fi (ESP32-C3) state: `disabled`, `starting`, `waiting-slave`, `flashing-c3`, `connecting`, `connected` or `backoff`; `absent` on digital v3r3, which has no ESP32-C3 (firmware 3.9.5+). With a [Wi-Fi bridge](#wifi_set--wifi_clear) on the Ethernet port and no built-in Wi-Fi configured (`disabled` or `absent`), it reports the bridge instead: `"bridge "` and its state (`bridge connected`, `bridge joining`, `bridge unconfigured`, `bridge wait-pod`, `bridge auth-failed`, `bridge no-ap`). |
| `cloud` | string | Cloud link state: `disabled`, `waiting-wifi`, `connecting`, `connected` or `backoff`. |
| `short_form` | boolean | Present (`true`) only in the [short form](#short-form) (firmware 3.10.5+). |
| `eth_mac` | string | The Ethernet port's MAC, `"aa:bb:cc:dd:ee:ff"`: fixed per pod (made from the MCU's unique ID), the same after every update. For a network that hands out addresses only to registered devices. Full form only (the server has it from the capabilities frame). Firmware 3.10.8+. |
| `wifi_mac` | string or `null` | Pods with Wi-Fi only: the MAC the pod uses on Wi-Fi. With the built-in Wi-Fi, the ESP32-C3's station MAC, `null` until the C3 told it since power-on: a join or a [`wifi_scan`](#wifi_scan--the-networks-the-pods-wi-fi-sees) tells it, so a pod that never joined can report it. Through a [Wi-Fi bridge](#wifi_set--wifi_clear), the same as `eth_mac`: the bridge joins Wi-Fi with the pod's MAC. Full form only. Firmware 3.10.8+. |
| `c3_restarts` | number | Boards with the built-in Wi-Fi (ESP32-C3) only: how many times the pod restarted the C3 since power-on (firmware 3.10.1+). The count survives software and watchdog resets and OTA updates; a power-on or the reset pin sets it to 0. The causes are in [`wifi_status`](#wifi_status). |
| `usb` | object | The [USB network adapter](usb-serial-interface.md#usb-network-adapter) (firmware 3.9.0+): `net` is `true`, or `false` with `off_reason` `"setting"` (the [`usb_network`](#usb_network--the-usb-network-adapter-on-or-off) setting is off; the pod then enumerates as its console only) or `"wifi"` (Wi-Fi credentials are stored); `enabled` is the stored `usb_network` setting (up to firmware 3.10.13 `net` and `setting` were `"on"`/`"off"`); `link` is `true` when a computer has the adapter up; `ip` is the pod's address on it and `host_ip` the one its DHCP server gives the computer. Not counted in `net` or `ip`. `source` and `source_ma` are what the USB-C port powering the pod advertises (as [`usb_cc`](#usb_cc--usb-c-cc-line-state) `advertised`, `null` on a v2 pod): `"default"` (500 mA, a typical computer port) can be too little for the pod plus a DUT on the internal 5 V rail, so clients warn about it. |
| `adc_bits`, `adc_fullscale_mv`, `adc_channels` | integer | ADC format. |
| `la_vccio_mv` | integer | LA I/O voltage, `0` while unset: the bank (1800 or 3300), or `5000` in the 5 V mode of digital v4 (the bank is then at 3.3 V). |
| `adc_cal_a_uv`, `adc_cal_b_nv`, `adc_cal_unwrap` | integer, integer, bool | The front-SMA ADC fit captures are scaled with, this pod's calibrated offset included (analog board, firmware 3.9.3+). Same fields as the [capabilities frame](#capabilities-frame--adc-calibration-fields). Full form only: cloud clients read the fit from the capabilities. |
| `board_rev` | string | PCB revision, detected at boot from the revision straps: `"v2"`, `"v3"`, `"v3r2"` (analog v3r2), `"v4"` (digital v4, firmware 4.0.7+; firmware 3.10.13 to 4.0.6 reported it as `"v3r4"`), or `"unknown"`. Gates the LA-bank 1.8 V setting, the dedicated NRST pin, and USB-C CC monitoring. Digital v3r3 carries the v3 strap and reports `"v3"`; the `module` field tells it apart. Digital v4 is reported only when both straps agree; otherwise the board runs as `"v3"`, exactly as older firmware runs it. |
| `nrst_pin` | boolean | `true` when the pod has the dedicated target-reset pin (v3+). When `false`, `nrst` and CMSIS-DAP `SWJ_PINS` reset requests are no-ops. |
| `flash_kb` | integer | The MCU's internal flash: `2048` or `1024`. Updaters check it before sending an image. |
| `sig_policy`, `sig_keys` | string, integer | The [signature policy](#sig_policy--which-firmware-and-blob-updates-the-pod-accepts) and how many release keys the firmware trusts. |
| `lan_policy` | string | The [LAN policy](#lan_policy--what-the-external-lan-may-do), for the external LAN (Ethernet and Wi-Fi); the USB network adapter stays on under every value. |
| `lan_pairing`, `lan_paired` | bool, bool or null | Firmware 4.0.1+: whether computers on Ethernet/Wi-Fi must be [paired](#lan_clients--paired-computers), and whether the asking connection is (`null`: it needs no pairing, as on USB, the USB link and the cloud). Both forms. |
| `lan_tls` | object | The [LAN API over TLS](#lan_tls--the-lan-api-over-tls) (firmware 3.9.3+): `port` (8443), `https_only` (default `true` from 4.0.0), `scpi` (4.0.0, default `false`), `sha256` of the certificate in use (`""` when there is none), and `refused` (4.0.8): TLS clients refused since boot (all 3 TLS connections busy, or low memory). Full form only. From 4.0.10, `rx_record_max` (bytes of plaintext one received TLS record can hold, 16384: the receive buffer of each TLS connection), `rx_record_peak` (the largest record a LAN client has sent since boot) and `rx_records_over_4k` (how many records had more than 4096 bytes). They count what LAN clients send on 8443, not the pod's own cloud link, and restart at 0 on every boot. |
| `lease` | object | Whether a cloud job holds the pod: `held`, `holder`, `left_s`. Full form only. |
| `local_lease` | object | The [pod lease](#pod-lease): `{"held":false}`, or `held`, `holder`, `purpose`, `left_s` and `mine` (this connection owns it). Never the lease id. Full form only. |
| `gateware`, `gateware_embedded` | integer | The gateware running in the iCE40 and the one this firmware embeds (`0` = unknown). They differ after a firmware update until the boot-time gateware update has run. `gateware` `0` with `psram_ok` `false` on a new board means a blank iCE40 config flash: from firmware 3.9.2 the pod loads image 0 from its `gw0` blob at boot or as soon as that blob is installed. |
| `loop_tripped` | boolean | The control loop's over-range trip is latched. |
| `uart_rx_overflow` | boolean | The UART proxy's receive FIFO overflowed. |
| `uart_rx_parity_error` | boolean | A frame of the current (or last) UART proxy session arrived with a wrong parity bit (gateware v56+). Full form only. |
| `fpga_switch` | object | Gateware image switches since the pod started (firmware 4.0.6+), full form only; [`fpga_image`](#fpga_image--switch-the-running-gateware-image) replies carry it too. `switches`: images loaded, `skipped`: requests for the image already running (nothing done), `failed`: loads that did not end on the requested image, `slave_loads` / `slave_fails`: loads straight from a slot that worked / did not (each failure retries, then falls back to a flash write), `reflashes`: writes of the image the iCE40 boots from (gateware updates and fallbacks), `erases`: 4 KB sector erases of the config flash those writes cost, `last_ms`: how long the last load took in the pod. |
| `psram`, `psram_ok` | string, boolean | The boot PSRAM self-test: `"ok"`, `"inoperable (...)"` or `"not run"`. When `psram_ok` is `false`, run [`reboot`](#reboot--restart-the-pod). |
| `heap_free`, `heap_min`, `stack_min` | integer | Heap and the lowest task's stack headroom in bytes. Per-task stacks and the other diagnostics are in [`diag`](#diag--heap-stack-and-network-diagnostics) (firmware 3.10.9+; up to 3.10.8 the full form had `stacks`, `lwip_mem_max`, `lwip_mem_size`, `pbuf_pool_max`, `pbuf_pool_size`, `malloc_failures`, `rx_dropped`, `tx_dropped` and `board_rev_mv`). |
| `reset`, `last_crash` | string | Why the pod last reset (`"power-on"`, `"brown-out"`, `"pin"`, `"software"`, `"iwdg"`, `"wwdg"`, `"low-power"` or `"unknown"`; the cloud gets it as `reset_cause`), and the last crash report (`""` when none). The short form cuts `last_crash` to 48 characters. `"brown-out"` is new in firmware 4.0.11 (`"power-on"` before): what it can and cannot tell is under [Supply sags](#supply-sags-vdd). |
| `analog` | boolean | `false` on the digital-only board (no DAC or ADC). `true` on digital v3r3 when the analog module was found at boot. |
| `module` | object | Digital v3r3 only (firmware 3.9.5+; left out on every other board): the [analog module](#analog-module-digital-v3r3) in short form, `present`, `analog`, `power`, `bridge_power`, `dac_pinout_ok`, `ana_5v5` (firmware 4.0.10+) and `eeprom`. Full form only; on the cloud send [`module`](#module--the-analog-module-and-its-eeprom). |
| `safe_mode`, `safe_reason` | boolean, string | Safe mode after repeated crashes at boot, and what it turned off. See [Gates](#gates-that-apply-to-every-command). The short form cuts `safe_reason` to 48 characters. |
| `boot_health_cut` | boolean | Present (`true`) only when the short form cut `last_crash` or `safe_reason`. |
| `features_rev` | integer | The revision of the [features table](#features-table) this firmware is built from. |
| `api` | integer | Firmware 4.0.0+: the [client API level](#client-compatibility) this firmware speaks. |
| `min_client_api` | integer | Firmware 4.0.0+: the lowest `client_api` this firmware takes; a command from a client below it gets `BP0030`. |
| `fpga_image` | string | The running gateware image, `"loop"`, `"deep"`, `"emu"` or `"unknown"`. |
| `hw` | array of string | The hardware facts the features table needs: `wifi` (a built-in Wi-Fi or a Wi-Fi bridge), `usb_cc`, `pod_current`, `adc_low_range`, `vref_out` (digital v4: pin 21 switched and measured, 5 V I/O; firmware 3.10.13+), `supply_3v3_1v8` (BenchPod v4: the 3.3 V and 1.8 V supplies on J1 pins 17 and 18 switched; firmware 4.0.7+), `power_cycle` (the pod can switch its own power off and on, so `reboot` accepts `mode` `hard`; digital v4, firmware 4.0.8+). |

#### Removed in firmware 4.0.0

Firmware up to 3.10.13 also sent, for clients without the features table, a `caps` list (when the
request did not say `"caps":false`) and flags that were always `true`: `sensors_format`,
`ota_sig`, `sig_policy_cmd`, `lan_policy_cmd`, `tunnel_max_tier`, `lease_state`, `cloud_ca` and
`cloud_proxy`. Firmware 4.0.0 sends neither: every feature is in the table. A `caps` name maps to
a table entry by its `legacy_caps` (`features/features.toml`), for clients that still talk to
older firmware.

#### Features table

[`features/features.json`](../features/features.json) (generated from
[`features/features.toml`](../features/features.toml)) says which firmware and gateware have which
feature. A client keeps a copy, so a pod works without a network connection, and decides like this:

1. The pod sends `features_rev` (`status` with `"caps":false`, or the cloud capabilities frame): a
   feature is there when its `rev` is at most `features_rev`, the running `gateware` is at least
   the entry's `gateware`, the board matches (`board`: `any`, `analog` or `digital`, from `analog`)
   and every fact in `requires` holds (`hw`, `nrst_pin`, `sensors_digital`, or `fpga_image:<name>`).
2. No `features_rev` but a `caps` list (firmware up to 3.10.10): the list.
3. Neither: compare the firmware version with the entry's `firmware`.

A pod with a higher `features_rev` than the client's table has features the client does not
know yet: update the client.

#### Client compatibility

Firmware 4.0.0+. `features_rev` only adds: a client older than the pod misses the new
features and can warn. The client API level is for the other kind of change, one a client built
for an older level would misread: a reply that changes shape, a field that changes meaning or
units, or a refusal text replaced so clients that match on it break.

| Field | Where | Meaning |
|---|---|---|
| `api` | `status` with `"caps":false`, the cloud capabilities frame | The client API level of this firmware, from [`features/features.toml`](../features/features.toml). It goes up by one only for a change an older client would misread. |
| `min_client_api` | the same | The lowest level the firmware takes. It is raised only on purpose, in a release, and never above `api`. |
| `client_api` | every JSON command (request) | The level the client was built for. A command without it counts as 0. |
| `client` | every JSON command (request), optional | The client's name and version (`"sdk 4.0.0"`); the pod ignores it, and logs show it. |

The levels:

| `api` | Firmware | `min_client_api` | What changed |
|---|---|---|---|
| 1 | none released (development builds after 3.10.13) | 0 | The first level clients send. Firmware up to 3.10.13 announces no `api`: treat it as level 1. |
| 2 | 4.0.0 | 2 | Clients classify refusals by [error code](#error) only, never by their text. Every refusal a client acts on has a code, and a coded refusal carries no message: the client renders the catalog's. Firmware 4.0.0 refuses every client that does not send `"client_api":2` or higher. |

A command whose `client_api` is below `min_client_api` is refused before every other
[gate](#gates-that-apply-to-every-command), on the LAN, USB and both cloud paths:

```json
{"status":"error","code":"BP0030","args":{"client_api":1,"min_client_api":2,"api":2},"message":"Update the BenchPod SDK, MCP or CLI: this firmware needs client API 2 or newer (this client sent 1)"}
```

`status`, `diag`, `ping` and `lease_release` always run, so a client can see the levels, report
them and let go of the pod. So do the update commands (`ota_status`, `ota_begin`, `ota_data`,
`ota_end`, `ota_commit`, `ota_abort`, `ota_selftest`, `blob_status` and `identity_public`), so
an old client can still update the pod's firmware or blobs, or roll it back. These are the
commands every older update path sends (CLI `flash-self --network` and `install-blobs`, the desktop
app through its CLI, the server's cloud update): none takes a lease first. The CLI's
`install-blobs` from 0.9.0 on also sends `fpga_image` after a gateware blob, to load the new
gateware without a restart; firmware 4.0.0 refuses that (`BP0030`), and the CLI then says to
restart the pod, which loads it. SCPI and the USB
console have no check: people read them.

A client:

1. Sends `"client_api":<its level>` on every command. It is stateless, so this works the same on
   every transport, the cloud command channel included (the server passes the command on as it
   is). Older firmware ignores it. It counts toward the line limit (1279 bytes).
2. Reads `api` and `min_client_api` from `status` (`"caps":false`) or the capabilities frame.
   No `api` (firmware up to 3.10.13): treat it as level 1.
3. Stops, and says to update the client, when `api` is above its own level (the firmware has a
   change this client would misread) or `min_client_api` is above it (the pod refuses it).
4. Shows a `BP0030` refusal from its `message`: a client from before the codes shows that text,
   which says what to do.

Firmware 4.0.0 also changes defaults a client has to follow, though they do not change a reply's
shape (so they are not an `api` level):

- **The LAN is TLS only.** The JSON API answers on Ethernet and Wi-Fi on `8443` only; plaintext
  `8080` answers on the USB network adapter. A client connects to a LAN pod on `8443` and pins its
  certificate on first use (see [`lan_tls`](#lan_tls--the-lan-api-over-tls)); a plaintext-only
  client fails to connect there (the connection is reset), or gets `BP0075` when SCPI is on.
- **SCPI is off** until switched on (`lan_tls` `"scpi":true`, over USB or from the cloud).
- **Signatures are always required** for every update ([`sig_policy`](#sig_policy--which-firmware-and-blob-updates-the-pod-accepts)):
  install signed releases; self-built firmware goes in over USB DFU. `BP0074` for an attempt to
  loosen it.

---

### `diag` — heap, stack and network diagnostics

Firmware 3.10.9+. The pod's health counters, which `status` carried in its full form up to 3.10.8.
Older firmware answers `BP0002` (unknown command): read them from its `status` then.

```json
{"cmd":"diag"}
```

```json
{"status":"ok","data":{"heap_free":128120,"heap_min":126280,"heap_largest":98304,"stack_min":400,
 "lwip_mem_max":12288,"lwip_mem_size":32768,"lwip_mem_err":0,"pbuf_pool_max":1,"pbuf_pool_size":12,"pbuf_pool_err":0,
 "malloc_failures":0,"rx_dropped":0,"tx_dropped":0,"board_rev_mv":2728,
 "sleep_pct":93,"temp_c":41,"heat_off":false,"heat_trips":0,"vdda_mv":3298,"pvd":false,"pvd_trips":0,"uart_rx_frame_error":false,"uart_tx_dropped":0,
 "vdd":{"min_mv":3287,"low":false,"sags":0,"brownout":true,"brownouts":1,
  "prev":{"min_mv":2912,"low":true,"sags":1,"sag_mv":2912,"sag_vin_mv":4385,"sag_pvd":true,"sag_uptime_s":5120}},
 "failures":{"fpga_spi":0,"i2c_bus":0,"i2c_no_answer":0,"dac_stop_retries":0,"supply_off_retries":0},
 "stacks":{"usb":2792,"console":3680,"net":12048,"hw":6992,"IDLE":400}}}
```

| Field | Type | Description |
|---|---|---|
| `heap_free`, `heap_min` | integer | Free heap bytes now, and the lowest since boot. |
| `heap_largest` | integer | The largest free heap block now, in bytes. A big gap to `heap_free` means a fragmented heap; a new LAN TLS client is refused when it is under 18 KB, because the cloud link needs one 16 KB block to reconnect. |
| `stack_min` | integer | The lowest free stack bytes of any task since boot; `stacks` says which. |
| `stacks` | object | Per task (every task, `IDLE` and the timer task included): the lowest free stack bytes since boot. |
| `lwip_mem_max`, `lwip_mem_size`, `lwip_mem_err` | integer | The network stack's heap: the most used since boot, its size, and allocations that failed since boot (firmware 4.0.10+; 0 is healthy, more means a connection's send was held back). |
| `pbuf_pool_max`, `pbuf_pool_size`, `pbuf_pool_err` | integer | The packet buffer pool (Wi-Fi and USB network receive): the most used since boot, its size, and frames dropped because it was empty (firmware 4.0.10+). |
| `malloc_failures` | integer | Allocations that failed since boot. |
| `rx_dropped`, `tx_dropped` | integer | Console bytes dropped because a ring was full. |
| `board_rev_mv` | integer | Raw revision-strap voltage in millivolts (`-1` if not measured). |
| `uart_rx_frame_error` | boolean | A frame of the current (or last) UART proxy session had a low stop bit (a break, the wrong baud rate, or a byte whose start was missed): its byte was dropped. A device that powers up during the session can set it too. Firmware 4.2.5 or later. |
| `uart_tx_dropped` | integer | Bytes of the current (or last) UART proxy session that the pod dropped because its 4096-byte send queue was full: the client wrote faster than the baud rate and `tx_gap_us` let them out. Also the bytes of a write to the FPGA that failed (firmware 4.2.7 or later). Firmware 4.2.5 or later. |
| `failures` | object | Failures inside the pod since it started (firmware 4.2.7 or later): `fpga_spi`, transfers to the FPGA that failed or timed out; `i2c_bus`, transfers on the pod's own I2C buses that ended in a bus error or a timeout; `i2c_no_answer`, transfers no chip answered, which also counts chips that are not there or have no supply; `dac_stop_retries` and `supply_off_retries`, DAC stops and delayed supply switch-offs that had to be sent again. |
| `sleep_pct` | integer | How much of the time since the last `diag` the processor slept, in percent. It sleeps between interrupts while the pod is idle: no capture, waveform, control loop, sequence, power profile, CAN, emulated sensor or open bus session in the last second. Firmware 4.2.7 or later. |
| `temp_c` | integer | The MCU die temperature in degrees Celsius, read every 2 s from the internal sensor (about 3 C accuracy). Absent until the first reading. At 95 the pod [shuts down](#heat-shutdown). |
| `heat_off`, `heat_trips` | boolean, integer | `heat_off` is `true` while the pod is [shut down for heat](#heat-shutdown); `heat_trips` counts how often since boot. Firmware 4.3.0 or later. |
| `vdda_mv` | integer | The MCU analog supply in millivolts, measured against the internal reference every 2 s. Absent until the first reading. |
| `pvd`, `pvd_trips` | boolean, integer | The MCU's VDD detector (PVD level 6): `pvd` is `true` while VDD is under its threshold, `pvd_trips` counts the trips since boot. It trips when VDD falls under 2.76 V (2.69 to 2.83 V) and clears at 2.86 V (2.78 to 2.94 V); firmware up to 4.0.10 called this 2.85 V. From firmware 4.0.11 an interrupt counts the trips, so short dips count too; before, only a dip that lasted until the next poll did. The console `status` shows temperature, `vdda_mv` and the detector on its `power` line. |
| `vdd` | object | Sags of the pod's 3.3 V supply (firmware 4.0.11+), see [Supply sags](#supply-sags-vdd). |
| `crash_log` | string | Only after a crash or watchdog reset: the last log lines the pod wrote before it (up to 256 bytes, whole lines, newest last). The pod keeps about 3 KB of log text (1 KB up to 4.2.9) in RAM across a reset (not in flash; a power cut loses it), and only that boot's lines; a clean reboot drops it. The console `status` prints all of it under `log`, and [`log`](#log--the-recent-log) with `"boot":"prev"` returns it. |
| `board_rev2_mv` | integer | The second revision strap in millivolts. Only on boards whose first strap reads the digital v4 band (firmware 3.10.13+); absent on every older board. |

#### Supply sags (`vdd`)

Firmware 4.0.11+, on every board revision: it uses only the MCU. The current supply is `vdda_mv`.
A sag starts when the VDD detector trips (an interrupt) or a reading is under 3000 mV, and ends
once the detector is clear and a reading is at least 3050 mV. One sag counts once, however often
the detector trips during it. The pod reads the supply every 2 s, and every 10 ms (at most) during
a sag; a long command can delay a reading. The readings come from the MCU's internal reference and its factory calibration.

| Field | Type | Description |
|---|---|---|
| `min_mv` | integer or `null` | The lowest reading since boot (`null`: none yet). A short dip between readings is not in it. |
| `low` | boolean | A sag is going on. |
| `sags` | integer | Sags since boot. |
| `sag_mv` | integer or `null` | Only with a sag: the lowest reading during the last one. `null`: it was over before a reading was taken. |
| `sag_vin_mv` | integer or `null` | Only with a sag: the 5 V input (`+5V_IN`) at the last one, on boards with the pod's own current monitor. `null`: no monitor, or not read within about 20 ms of the start. The monitor averages over a few milliseconds, so a shorter input dip can be missing. After frequent sags (more than one a second) only some have it. |
| `sag_pvd` | boolean | Only with a sag: the detector tripped during the last one, so VDD was under 2.83 V, whatever `sag_mv` says. |
| `sag_s_ago` | integer | Only with a sag: seconds since the last one started. |
| `brownout` | boolean | The last reset was a brown-out (`status` `reset` is `"brown-out"`). |
| `brownouts` | integer | Brown-outs since the last power-on, this one included. Other resets keep the count. |
| `prev` | object or `null` | The same record from before the last reset, whatever its cause: `min_mv`, `low` (a sag was going on at the end), `sags` and the `sag_` fields, with `sag_uptime_s` (that boot's uptime when its last sag started) instead of `sag_s_ago`. `null` when it did not survive the reset. |

**What `brown-out` means.** The MCU sets the same flag for a power-on and a brown-out. The pod says
`"brown-out"` when that flag is set and the record in its RAM is intact: the supply fell under the
reset threshold and came back before the RAM lost its contents. The RAM is not guaranteed to keep
them, so:

- A longer or deeper dip reads as `"power-on"`, with `prev` `null`.
- A quick unplug and replug can read as `"brown-out"`.

`"brown-out"` points at a short power interruption; `"power-on"` does not rule one out. `prev.min_mv`
and `prev.sag_mv` are the lowest readings, not the lowest voltage the supply reached.

A sag logs a line starting with `[power] 3.3 V sag` (at most one a second; the number in it is the
count), and the next boot logs `[power] before this reset`. The console `status` has a `3.3 V` line.

---

### Logic Analyzer (LA) GPIO channels

Every LA command (`la`, `gpio`, `la_capture`, `dap_start`, `uart_proxy_start`, `sensor_start`, `spi_start`, capture triggers) addresses the FPGA's **Logic Analyzer bank** by a **1-based LA channel index** (`LA1`..`LA14`). LA channel `N` is J1 pin `N` (see below).

These pins live on the **iCE40 FPGA**. The stepper pulse generator, the SWD engine, the UART, the I2C target and the SPI master run inside the gateware; the STM32 only sends high-level commands over SPI.

| LA channel | iCE40 SG48 pin | | LA channel | iCE40 SG48 pin |
|---|---|---|---|---|
| `1` | 42 | | `8`  | 32 |
| `2` | 43 | | `9`  | 31 |
| `3` | 37 | | `10` | 28 |
| `4` | 38 | | `11` | 26 |
| `5` | 36 | | `12` | 27 |
| `6` | 35 | | `13` | 25 |
| `7` | 34 | | `14` | 23 |

(See `ice40/vbench_pod.pcf`. The channel→pin map is fixed per gateware build.)

---

<a id="dut-header"></a>
### DUT pin header — J1 pinout

Everything the pod exposes to the device under test lands on the 2×11 header
**J1**. LA channel `N` is simply **J1 pin N**, so the channel numbers used by
`la`, `la_capture` and `dap_start` are the header's own numbering.

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | `LA1` | 12 | `LA12` |
| 2 | `LA2` | 13 | `LA13` |
| 3 | `LA3` | 14 | `LA14` |
| 4 | `LA4` | 15 | `GND` |
| 5 | `LA5` | 16 | `GND` |
| 6 | `LA6` | 17 | `+3V3` |
| 7 | `LA7` | 18 | `+1V8` |
| 8 | `LA8` | 19 | `CAN+` |
| 9 | `LA9` | 20 | `CAN−` |
| 10 | `LA10` | 21 | `LA_VCCIO` **(v3)** — the LA bank rail, at whatever `la_voltage` selected |
| 11 | `LA11` | 22 | `NRST` **(v3)** — target reset, open-drain, pulled up to `LA_VCCIO` |

Every LA line has a 330 Ω series resistor and an ESD clamp between the header and
the FPGA. Pins **21 and 22 are new in v3**: earlier boards had no reset pin (the
reset line had to borrow an LA channel) and did not bring the bank rail out.

- **Reset (pin 22):** see [`nrst`](#nrst--drive-the-targets-reset-line). Used
  automatically by `dap_start` for connect-under-reset — nothing to configure.
- **`LA_VCCIO` (pin 21):** the same rail that feeds the LA bank buffers, so a DUT
  can be referenced to it. Select it with
  [`la_voltage`](#la_voltage--select-the-la-io-bank-voltage) *before* connecting a
  DUT — on a v3 pod it comes up at 3.3 V. On digital v4 pin 21 is also the pull-up rail, the
  pod measures it, and it goes to 5 V in [5 V I/O](https://embeddedci.com/docs/benchpod-targets/5v-rs485#5v-io).

---

### `la_step` — step a pulse train

Firmware up to 3.10.13 had one `la` command for the step train and the pull resistors, told apart
by their fields. Firmware 4.0.0 splits it: `la_step` runs a step train, and
[`la_pull`](#la_pull--la-pin-pull-resistors) switches and reads the pull resistors. `la` is gone
(`unknown cmd`). There is no active-drive action here (that is
[`gpio`](#gpio--drive-and-read-la-pins-as-gpio)).

#### Step a pulse train

Starts a **non-blocking** train of `steps` pulses on an LA channel: each pulse is high for `delay_us` microseconds then low for `delay_us` (one full step period is `2 × delay_us`). The FPGA runs the train autonomously; the command returns immediately. Poll completion via SCPI `DIGital:STEP:BUSY?`.

```json
{"cmd":"la_step","la":<1-14>,"steps":<n>,"delay_us":<us>,"dir_la":<1-14>,"direction":<0|1>}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `la` | integer | yes | — | LA channel to pulse (1..14). |
| `steps` | integer | yes | — | Number of pulses. Range 1..65535. |
| `delay_us` | integer | yes | — | Microseconds per half-phase. Range 4..65535. |
| `dir_la` | integer | no | — | Optional direction channel driven (high/low) **before** stepping. |
| `direction` | integer | no | 0 | Level for `dir_la`: `1` = high, `0` = low. |

Response:

```json
{"status":"ok","data":{"la":1,"steps":200,"delay_us":500,"status":"started"}}
```

<a id="la_pull--la-pin-pull-resistors"></a>
### `la_pull` — LA pin pull resistors

`{"cmd":"la_pull","la":N,"pull":"up"|"down"|"off"}` switches a pull, `{"cmd":"la_pull","la":N}`
reads one, and `{"cmd":"la_pull"}` reads all of them as a bitmask. Firmware up to 3.10.13 did this
with the `la` command.

#### Switch (or query) an LA pin pull resistor

Engages or releases the pull resistor on an LA channel, in a direction: `up`, `down` or
`off`. The host names the direction only. The resistor value is reported, never chosen:
on boards with more than one value per channel the firmware picks it from the pin's
function. Which channels have a resistor, and which way each one can pull, depends on
the board. The reply and [`la_pins`](#la_pins--report-every-la-pin) say it per channel
(`dirs`). On boards before digital v4 each resistor pulls one way only (digital v4 pulls
both ways on every channel, see [below](#pull-resistors-on-digital-v4)):

| LA pin | Resistor | | LA pin | Resistor |
|---|---|---|---|---|
| 1 | 4.7k pull-**up** | | 5 | 10k pull-**up** |
| 2 | 4.7k pull-**up** | | 6 | 10k pull-**up** |
| 3 | 2.2k pull-**up** | | 7 | 10k pull-**down** |
| 4 | 2.2k pull-**up** | | 8 | 10k pull-**down** |

LA9-LA14 have none. Asking for a direction a channel can't pull is refused with
[BP0024](../errors/ERRORS.md) ("LA7 supports pull-down only on this board"), and `up` or
`down` on a channel without a resistor with [BP0023](../errors/ERRORS.md) ("LA9 has no
pull resistor on this board"). `off` is always accepted, also on a channel without one.

All of them default to **off** at boot.

> **Works at 1.8 V and 3.3 V.** The pull-ups go to the LA bank rail and the pull-downs to
> ground, so a pull-up holds the line at the bank voltage (1.8 V or 3.3 V, see
> [`la_voltage`](#la_voltage--select-the-la-io-bank-voltage)) and engaged pulls stay on when
> the bank switches. A bank voltage must be set first. Firmware before the `la_pull_1v8`
> feature allowed pulls only at a 3.3 V bank and released them when the bank switched to
> 1.8 V. (Pre-production v2 boards had their pull-ups on 3.3 V; they still need a 3.3 V bank.)
> Turning one *off* is always allowed.

```json
{"cmd": "la_pull", "la": 3, "pull": "up"}
```

- `la` (required for a per-pin op): LA pin `1`-`14`.
- `pull` (optional, firmware with the `la_pull_dir` feature): `"up"`, `"down"` or `"off"`.
- **Omit it** (a bare `{"cmd":"la_pull","la":N}`) to **query** the current state without
  changing it.
- `pullup` (`"on"`/`"off"`, the older form of `pull`) is gone in firmware 4.0.0: the pod does not
  read it, so such a request is a query. Firmware up to 3.10.13 took it, `on` engaging the
  channel's own direction.

Response:

```json
{"status": "ok", "data": {"la": 3, "state": "up", "dirs": ["up"], "pullups_available": true}}
```

| Field | Meaning |
|---|---|
| `state` | What the channel does now: `"up"`, `"down"` or `"off"`. |
| `dirs` | Every direction the channel can pull: `["up"]`, `["down"]`, `["up","down"]`, or `[]` without a resistor. |
| `pullups_available` | `true` when a pull can be engaged now (a bank voltage is set): at `false` every `up`/`down` request is refused. Firmware up to 3.10.13 sent `1`/`0`. |

Firmware up to 3.10.13 also replied `pullup` (`1` when engaged), `ohms` (the resistor's value)
and `pull` (the channel's default direction); [`la_pins`](#la_pins--report-every-la-pin) has the
resistor's value and direction. Firmware before the `la_pull_dir` feature takes `pullup` only.

#### Pull resistors on digital v4

Digital v4 (feature `la_pull_strength`, hardware fact `vref_out`; firmware 3.10.13+;
designed, not built yet) has two resistors on **every** channel, LA1-LA14: a 10k and a 2.2k, each switched by an I2C
expander that can pull up or down. So every channel pulls `up` or `down`, with 10k, 2.2k
or both (about 1.8k). The pull-ups go to J1 pin 21, which follows the I/O voltage (1.8 V,
3.3 V, or 5 V in [5 V I/O](https://embeddedci.com/docs/benchpod-targets/5v-rs485#5v-io)), so they work at every
voltage.

For an explicit pull without a strength, the pod uses these defaults.

| Pin function | Strength |
|---|---|
| I2C (emulated sensor or I2C master), one-wire UART, gpio `open_drain` | 2.2k |
| SPI clock and data (MOSI) while the SPI clock is above 1 MHz | 2.2k |
| Everything else (pod outputs in 5 V mode, UART RX hold, straps, idle levels, RS-485 DE bias) | 10k |

**The automatic pull-up (feature `la_pull_auto`, firmware 4.0.12+).** The level shifters
only pull low, so in 5 V mode a pod output has no way to reach 5 V without a pull-up to pin 21.
When the I/O voltage is 5 V, the pod pulls up by itself every line it drives push-pull: UART TX,
SPI clock, data and chip select, a gpio `output`, step and direction, the SWD and JTAG clocks,
the other JTAG outputs, an emulated sensor's TX, MISO and data-ready, and the RS-485 DE line.
Automatic pulls use 10k except on SPI master SCK, MOSI and CS. On these outputs the pod
uses 2.2k through 4 MHz inclusive and both resistors in parallel above 4 MHz, based on the
actual clock returned by `spi_start`. These settings do not guarantee a usable clock rate.
The automatic pull goes on when the pin is claimed and off when it is released, and it is a real
pull: `la_pins` shows it (`"on": true`) and `la_pull` reports it, and it follows the rules
below (held with pin 21, suspended with the DUT's power). This automatic output rule does not pull up a line the DUT
drives (captured inputs, UART RX, MISO, `gpio` `input`), a line nothing uses, a line the wiring marks `bidir` or `dut_output`,
or SWDIO. I2C, one-wire UART and `open_drain` gpio lines keep their own rules (they are pulled up
by the host, 2.2k). **A pull you set always wins over this automatic output rule**, `"off"` too: after any `la_pull` with `up`,
`down` or `off` on a channel, the pod leaves that channel alone until you give it back with
`"pull":"auto"` (or the pod restarts). The setting persists after the pin is released, as
pulls always did.

```json
{"cmd": "la_pull", "la": 9, "pull": "down", "strength": "both"}
{"status": "ok", "data": {"la": 9, "state": "down",
  "dirs": ["up","down"], "strength": "both", "strengths": ["10k","2.2k","both"], "pullups_available": true}}
```

- `pull` also takes `"auto"` (firmware 4.0.12+): the channel goes back to the pod's own rule
  above, its pull off until a pod-driven line is claimed on it. Other boards accept it and do nothing.
- `strength` (optional, digital v4): `"10k"`, `"2.2k"` or `"both"`. Without it the pod picks
  from the table above. Other boards ignore it, as older firmware does.
- The reply adds `strength` (`"none"` when off) and `strengths`.
- [`la_pins`](#la_pins--report-every-la-pin) entries leave `dirs` out on this board (every
  channel pulls both ways; the reply says it once as `"pull_dirs":["up","down"]`), so the
  14-channel list fits the cloud reply.
- `pullups_available` is `true` once an I/O voltage is set and pin 21 is up.
- When pin 21 goes down (shorted, overloaded, or held down) the pod holds both expanders in
  reset (every pull off) and refuses `up`/`down` with `BP0029`. When pin 21 is back it
  writes every pull back as the host left it.
- Going back from 5 V to 3.3 or 1.8 V, the pod also holds both expanders in reset until pin 21
  has fallen to at most 0.2 V above its new setting. A 1 kΩ resistor to GND on the board brings
  it down. The `la_voltage` reply waits for this, up to 120 ms after the switch: by calculation
  (no v4 board is built yet), enough for 100 µF of DUT capacitance on pin 21 going to 1.8 V, or
  250 µF going to 3.3 V. After that, the reply comes with the pulls
  still off: `vref_out` has `"up": false` (and `"state": "high"` while pin 21 is above its
  setting), pull replies for a pull that was on say `"held": "pin21_down"`, and `up` / `down` are
  refused with `BP0029`, even though pin 21 reads high. The pod keeps checking and puts the pulls
  back once pin 21 is low enough.
- When the pod switches the DUT's power off (`target_power`), the pull-ups stay off until a
  rail is switched on again or the host sets a pull, so pin 21 does not feed an unpowered DUT.
  Pull-downs stay. A DUT that the pod never powers keeps its pulls.
- While the pod holds a pull off (the two cases above), the replies say what is on the wire
  (firmware 3.10.13+). `state` is what the channel does now, and the reply
  adds `"held"`: `"pin21_down"`, `"dut_off"` (pull-ups suspended) or `"fault"` (an expander
  write failed; the next pull the host turns on with `la_pull` tries again and puts them all back). `strength` stays
  the setting the pod puts back. In [`la_pins`](#la_pins--report-every-la-pin), `gpio` and
  `la_dir` entries, `on` is what is on the wire. Other boards never hold a pull, and their
  replies have no `held`.
- As on the other v3 boards, the pulls stay on when the bank switches; on v4 that includes
  switching to 5 V (pin 21 moves with it). Going back from 5 V they are off for a moment (above).

#### Read all pulls as a bitmask

Send `la_pull` with no channel:

```json
{"cmd": "la_pull"}
```

Response:

```json
{"status": "ok", "data": {"la_pullup_mask": 5, "pullups_available": true}}
```

`la_pullup_mask` bit `(la-1)` is set when LA`<la>`'s pull is engaged, whichever way it
pulls (here `0b00000101` = LA1 and LA3). `pullups_available` reports whether a pull can be engaged at
the current bank voltage (`true` = yes, at 1.8 V or 3.3 V; firmware before `la_pull_1v8`: 3.3 V only).

On digital v4 (firmware 3.10.13+), while the pod holds pulls off, the mask is what is on
the wire and the reply adds `held` (the reason, as in [the pull resistors on digital
v4](#pull-resistors-on-digital-v4)) and `asked_mask`, the pulls the host set, which the pod
puts back:

```json
{"status": "ok", "data": {"la_pullup_mask": 0, "pullups_available": false, "held": "pin21_down", "asked_mask": 5}}
```

#### Error cases

| Condition | Message |
|---|---|
| `la_step` without `steps` / `la` / `delay_us` | `"missing steps"` / `"missing la"` / `"missing delay_us"` |
| `la_step` when the FPGA did not answer | `"the FPGA did not take the command (SPI)"`; the pins stay taken until the pod can tell that no train runs |
| `steps` / `delay_us` not a plain non-negative integer | `"invalid steps"` / `"invalid delay_us"` |
| `steps` outside 1..65535 (the gateware step counter is 16-bit) | `"steps must be 1..65535 (the step counter is 16-bit): split a longer move into several trains"` |
| `delay_us` outside 4..65535 | `"delay_us must be 4..65535 (microseconds per half-phase: a step takes 2 x delay_us)"` |
| a step train is already running | `BP0066` (`step_busy`) |
| step `la` invalid or out of range | `"invalid args"` |
| `dir_la` invalid, or equal to `la` | `"invalid dir_la"` / `"dir_la must be a different pin than la"` |
| the step or direction pin belongs to another function | `BP0031` (`la_pin_in_use`, args `la`, `owner`, `function`, `instance`) |
| `la` outside 1-14 | `"LA<n> is not a pin (use 1..14)"` |
| `pull` not `up`, `down` or `off` | `"pull must be up, down or off"` |
| `up`/`down` on a channel without a resistor | BP0023 `"LA9 has no pull resistor on this board"` |
| a direction the channel's resistor can't pull | BP0024 `"LA7 supports pull-down only on this board"` (args `la`, `want`, `have`) |
| `up`/`down` with the LA bank at 1.8 V on a v2 board (pull-ups on 3.3 V) | `"this board's pull-ups go to 3.3 V; set the LA bank to 3.3 V first"` (firmware before `la_pull_1v8` refused this on every board) |
| pull-**down** enable on a pin whose function needs the line high | `BP0033` (`la_pull_down_conflict`; see [pin ownership](#la-pin-ownership-functions-and-conflicts)) |
| `strength` not `10k`, `2.2k` or `both` (digital v4) | `"strength must be 10k, 2.2k or both"` |
| `up`/`down` while J1 pin 21 is down (digital v4) | BP0029 `"pin 21 is down (120 mV): the pull resistors are off until it is back"` |
| `up`/`down` before an I/O voltage is set (digital v4) | `BP0001` (`la_voltage_not_set`) |
| the I2C write to a pull expander failed | `"pull expander write failed"` |

The step train also participates in **pin ownership**: a free step / `dir_la` pin is claimed
for the duration of the train (function `step` / `step_dir`) and released when the gateware
reports the train finished. A pin already configured as a **gpio output** is pulsed in place
without changing its ownership, and its commanded level returns afterwards.

---

<a id="la-pin-ownership"></a>
### LA pin ownership: functions and conflicts

Every one of LA1..LA14 has exactly **one function** at a time. Before this existed the
gateware's pin bank resolved overlaps *silently* by priority (SWD > stepper > I2C > UART >
static level), so a UART proxy and an emulated I2C sensor could be told to share a channel
and the loser simply did not work. The firmware now keeps a table and refuses the collision.

| Function | Set by | Released by |
|---|---|---|
| `none` | default — "LA mode": high-Z, observed by captures | — |
| `gpio` | [`gpio`](#gpio--use-la-pins-as-gpio) with mode `input` / `output` / `open_drain` | `gpio` mode `off` |
| `uart_rx`, `uart_tx`, `uart_hd`, `uart_de` | [`uart_proxy_start`](#uart_proxy_start--transparent-uart-bridge) | the proxy ending (`+++`, send failure, connection close, tunnel reset) |
| `swd_clk`, `swd_dio` | `dap_start` (see [dap-over-tunnel.md](dap-over-tunnel.md)) | SWD disarm, connection close, tunnel reset |
| `jtag_tck`, `jtag_tms`, `jtag_tdi`, `jtag_tdo`, `jtag_trst` | `dap_start` with JTAG pins (gateware v61+, see [dap-over-tunnel.md](dap-over-tunnel.md#jtag)) | the same as SWD |
| `i2c_sda`, `i2c_scl` | [`sensor_start`](#sensor_start--start-an-instance) of an I2C sensor (shared by the I2C sensors on the same pair) | `sensor_stop` of the last instance on it, a reconfiguration away from the emulation image |
| `sensor_tx`, `sensor_rx`, `sensor_drdy`, `sensor_sck`, `sensor_mosi`, `sensor_miso`, `sensor_cs` | `sensor_start` of a UART sensor, a data-ready pin, the SPI sensor | `sensor_stop`, a reconfiguration away from the emulation image |
| `step`, `step_dir` | the [`la_step` train](#step-a-pulse-train) on a free pin | the train finishing (the firmware polls the gateware) |
| `spi_sck`, `spi_mosi`, `spi_miso`, `spi_cs` | [`spi_start`](#spi_start--claim-four-pins-for-spi) | `spi_stop`, gateware reconfiguration |
| `i2cm_sda`, `i2cm_scl` | [`i2c_start`](#i2c_start--claim-two-pins-as-an-i2c-master) | `i2c_stop`, gateware reconfiguration |

**Captures never own pins.** `la_capture`, `capture_dual`, `sensor_la` and capture triggers
observe all 14 channels whatever their function.

Claims **persist across client disconnects** for `gpio` and the emulated sensor — they are pod
state, like the LA voltage — and are cleared by a pod reboot. A gateware reconfiguration (an
image swap or `flash-ice40`) resets every engine in the fabric: the firmware re-applies the
`gpio` pins' output state and releases the UART / SWD / I2C / step functions so the table and
the wire agree again.

#### Conflict errors

Claiming a pin another function owns is refused with `BP0031` (`la_pin_in_use`):

```json
{"status":"error","code":"BP0031","args":{"la":4,"owner":"gpio","function":"gpio","instance":""}}
```

`owner` is what `la_pins` shows: the function (`gpio`, `uart_tx`, `swd_dio`, `step`, `spi_cs`,
`i2cm_sda`, ...), or for an emulated sensor's pin `sensor:<instance> (<function>)` with
`instance` set. In `la_pins` such a pin carries `"owner":"sensor:<instance>"`; on an I2C line
several sensors share, the first one and how many others: `"sensor:env+1"`. What frees the pin
follows from the function: `gpio` with `mode` `off` for a GPIO, `uart_proxy_stop` for the UART,
the end of the SWD session or the step train, `sensor_stop` for a sensor, `spi_stop` or
`i2c_stop` for the masters. The catalog's fix says it in each client's terms. SCPI and the USB
console get the text `pin conflict: LA<n> is in use by <owner>`.

When a request names several pins, the **first** conflict is reported and **nothing changes**.

Setting a level on a pin that is not a gpio output is refused with `BP0036`
(`la_not_gpio_output`, args `la` and `function`, `gpio input` for a GPIO input).

#### Pull compatibility

Engaged pulls are checked against pin functions in **both** directions: when claiming a function
on a pin whose pull is engaged, and when engaging a pull on a pin that already has a function.
On boards before digital v4 the resistors are fixed (LA1/LA2 4.7k up, LA3/LA4 2.2k up,
LA5/LA6 10k up, **LA7/LA8 10k down**, LA9-LA14 none), so only LA7/LA8 can have a pull-down
engaged. On digital v4 every channel can pull down, and the table applies to any channel
with its pull-down engaged.

| Function | Pull-up engaged | Pull-down engaged |
|---|---|---|
| `none`, gpio `input`, gpio `output`, `swd_clk`, `step`, `step_dir`, `spi_*` | ok | ok |
| gpio `open_drain` | ok | **conflict** — a released line would read low |
| `uart_rx`, `uart_tx` | ok | **conflict** — the line idles high |
| `i2c_sda`, `i2c_scl` | ok | **conflict** — an open-drain bus needs pull-ups |
| `swd_dio` | ok | **conflict** — SWDIO is pulled up when released |

```json
{"status":"error","code":"BP0032","args":{"la":7,"ohms":"10k","function":"uart_rx","reason":"the line idles high"}}
{"status":"error","code":"BP0033","args":{"la":7,"ohms":"10k","function":"i2c_sda","reason":"an open-drain bus needs pull-ups"}}
```

`BP0032` (`la_pull_down_engaged`) comes from a claim (`uart_proxy_start`, `dap_start`,
`sensor_start`, `gpio`), `BP0033` (`la_pull_down_conflict`) from `{"cmd":"la_pull","la":7,"pull":"down"}`
on a pin that is already in use.

---

### `la_pins` — report every LA pin

Reports the function, gpio mode/level and pull state of all 14 channels, plus the live pin
levels when the gateware can read them back.

```json
{"cmd":"la_pins"}
{"cmd":"la_pins","la":[1,2,3,4,5,6,7]}
{"cmd":"la_pins","from":10}
```

`la` (optional, firmware 3.10.13+): a pin or a list of pins. The reply then lists only
those pins' entries, in pin order; everything else is the same. Without `la` (or with `"all"`)
the reply lists all 14, as before. Older firmware ignores `la` and lists all 14, so a host that
asks for a subset keeps only the entries it asked for.

`from` (optional, firmware 4.0.1+, feature `la_pins_paged`): the first pin to list, 1 to 14,
normally the `next` of the previous reply. It combines with `la` (the pins of `la` from `from`
on). Older firmware ignores it and starts at LA1.

Response:

```json
{"status":"ok","data":{"pins":[
  {"la":1,"function":"none","gpio":null,"level":null,"pull":{"dir":"up","ohms":"4.7k","on":false,"dirs":["up"]}},
  {"la":2,"function":"gpio","gpio":"output","level":1,"pull":{"dir":"up","ohms":"4.7k","on":false,"dirs":["up"]}},
  {"la":9,"function":"uart_rx","gpio":null,"level":null,"pull":null}
],"levels":1234}}
```

| Field | Meaning |
|---|---|
| `function` | one of `none`, `gpio`, `uart_rx`, `uart_tx`, `swd_clk`, `swd_dio`, `i2c_sda`, `i2c_scl`, `step`, `step_dir`, `spi_sck`, `spi_mosi`, `spi_miso`, `spi_cs`, the `sensor_*` functions, `i2cm_sda`, `i2cm_scl` |
| `gpio` | `null`, or the gpio mode (`input` / `output` / `open_drain`) |
| `level` | the **commanded** level of a gpio `output` / `open_drain` pin, else `null` |
| `pull` | `null` on a channel without a resistor (LA9-LA14 today); otherwise `dir` (the way it pulls when on), `ohms`, `on` (engaged) and `dirs` (every direction it can pull, firmware with `la_pull_dir`) |
| `dir` | only when set with [`la_dir`](#la_dir--which-way-each-pins-dut-signal-goes): `dut_input`, `dut_output` or `bidir` |
| `warn` | only when non-zero, bits: 1 = a pull is on under a push-pull output (it only costs current; use `open_drain` or switch the pull off), 2 = the pod's target power is off while the pin is driven high or pulled up (this powers an unpowered DUT through its I/O pins; ignore it when the DUT has its own supply) |
| `levels` | live pin levels, bit `la-1`, read back from the gateware; `null` when the running image is older than **v35** |
| `pull_dirs` | digital v4 only: `["up","down"]`, every channel's pull directions (the entries leave `dirs` out) |
| `next` | only when the reply could not carry every pin asked for (firmware 4.0.1+): the first pin it left out. Ask again with `"from":<next>` (and the same `la`, if any) for the rest |

The full reply is about 1.3 kB. With a `dir` and a `warn` on every pin it can reach about
1.8 kB, and with an emulated sensor instance with a long name on every pin about 2.4 kB: more
than one cloud command reply holds (1791 bytes). Firmware 4.0.1 and later never refuses the listing
for its size: each reply carries the pins that fit in 1727 bytes (one cloud reply less 64 bytes)
and says `next`. A host reads the whole list like this:

```json
{"cmd":"la_pins"}
{"status":"ok","data":{"pins":[{"la":1,...},...,{"la":9,...}],"next":10,"levels":1234}}
{"cmd":"la_pins","from":10}
{"status":"ok","data":{"pins":[{"la":10,...},...,{"la":14,...}],"levels":1234}}
```

A reply without `next` is the last one. `levels` is read again for every reply. A reply that fits
whole is the same as before (no `next`), so most listings stay one round trip. Older firmware
answers `BP0053` (`reply_too_large`; `BP0054` over the cloud) instead; read it in two parts
there: `"la":[1,2,3,4,5,6,7]` and `"la":[8,9,10,11,12,13,14]` each fit with room to spare.

`la_pins` does **not** require the LA voltage: it reports state and reads nothing that would
drive a DUT line.

---

### `la_dir` — which way each pin's DUT signal goes

```json
{"cmd":"la_dir","la":[9,10],"dir":"dut_output"}
```

`la` is a pin, a list of pins or `"all"`; `dir` is `dut_input`, `dut_output`, `bidir` or `unknown`
(the default after a reboot). Hosts send it from the wiring profile. On a pin wired to a DUT
output the pod refuses every push-pull driver (a gpio `output`, UART TX, SPI SCK / MOSI / CS, SWD,
the step train, an emulated sensor's TX / MISO / data-ready), because two push-pull outputs would
drive against each other: `BP0034` (`la_dut_output`, args `la` and `function`). Open drain
(`open_drain`, I2C) and inputs are allowed. A pin that is driven can't be marked `dut_output`
until it is released (`BP0035`, `la_driven_pin`). `{"cmd":"la_dir"}` lists every pin. The reply is the `la_pins` entries of
the pins it changed.

### `gpio` — use LA pins as GPIO

Four shapes, distinguished by which fields are present. All of them require the LA voltage to
have been set (see [`la_voltage`](#la_voltage--select-the-la-io-bank-voltage)).

**Modes:** `input` (high-Z, level readable), `output` (push-pull, drives `level`),
`open_drain` (`level` 0 drives low, `level` 1 releases the line to high-Z), `off` (release the
pin back to `none`).

#### 1. Configure (claim) or release

```json
{"cmd":"gpio","la":5,"mode":"output","level":1}
{"cmd":"gpio","la":[5,6,7],"mode":"input"}
{"cmd":"gpio","la":5,"mode":"off"}
{"cmd":"gpio","la":"all","mode":"off"}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `la` | integer, array of integers, or `"all"` | yes | — | Channel(s) 1..14. `"all"` is allowed **only** with `"mode":"off"`. |
| `mode` | string | yes (here) | — | `input`, `output`, `open_drain` or `off`. |
| `level` | `0` or `1` | no | `0` for `output`, `1` (released) for `open_drain` | Not accepted with `input`. |

Switching between gpio modes on a pin that is already `gpio` is allowed. `"la":"all"` with
`"mode":"off"` releases **every** gpio pin and leaves other functions untouched (no error).
The whole request is validated first: on any error **nothing changes**.

#### 2. Set the level of pins that are already gpio outputs

```json
{"cmd":"gpio","la":[5,6],"level":0}
```

#### 3. Read the live levels

```json
{"cmd":"gpio"}
```

```json
{"status":"ok","data":{"levels":1234,"pins":[ …12 entries… ]}}
```

`levels` bit `la-1` is the live level of LA`<la>`, sampled in the fabric through a two-flop
synchroniser. This needs gateware **v35** or newer; older images answer `BP0017`
(`gateware_too_old`, feature `reading pin levels`, min 35).

#### Response (1 and 2)

The affected pins, in the same entry shape `la_pins` uses:

```json
{"status":"ok","data":{"pins":[{"la":5,"function":"gpio","gpio":"output","level":1,"pull":{"dir":"up","ohms":"10k","on":false,"dirs":["up"]}}]}}
```

#### Error cases

| Condition | Message |
|---|---|
| the LA voltage has not been set | `BP0001` (`la_voltage_not_set`) |
| neither `mode` nor `level` given, with a `la` | `"gpio needs a mode or a level"` |
| `mode` not recognised | `"mode must be input, output, open_drain or off"` |
| `level` not 0/1 | `"level must be 0 or 1"` |
| `la` not a number, list or `"all"` | `"la must be a pin number, a list of pin numbers, or \"all\""` |
| `la` out of range | `"la must be 1..14 (or \"all\" with \"mode\":\"off\")"` |
| `"la":"all"` with anything but `"mode":"off"` | `"\"la\":\"all\" is only allowed with \"mode\":\"off\""` |
| `level` with `"mode":"input"` | `"level applies to output and open_drain pins, not input"` |
| the pin belongs to another function | `BP0031` (see [above](#la-pin-ownership)) |
| a pull-down would fight the mode | `BP0032` (see [above](#la-pin-ownership)) |
| level set on a pin that is not a gpio output | `BP0036` (`la_not_gpio_output`) |
| `{"cmd":"gpio"}` read on gateware < v35 | `BP0017` (feature `reading pin levels`, min 35) |

#### SCPI

`DIGital:OUTPut <la>,<0|1>` goes through the same table: the pin becomes a **gpio output** at
that level, shows up in `la_pins`, and is released with `{"cmd":"gpio","la":<n>,"mode":"off"}`.
It requires the LA voltage, and raises a settings-conflict error if another function owns the
pin. `DIGital:STEP` follows the step-train rules above.

---

### `la_voltage` — select the LA I/O-bank voltage

The LA bank I/O voltage (iCE40 `VCCIO_0` — the supply for **all** of LA1..LA14) is
switched between **3.3 V** and **1.8 V** by an on-board TPS2116 power-mux (U8),
driven by `PG3` (select) with status on `PG4`. At boot the selection is **unset**. From
firmware 3.10.10 the first LA-bank operation (`la`, `la_capture`, `dap_start`, `uart_proxy_start`,
`sensor_start`, SCPI `DIG:OUTP` / `DIG:STEP`) then takes it from the wiring profile:
the `la_mv` of the profile a powered rail was switched on with (`target_power`
`profile`), else of the pod's default (active) profile. So the DUT's logic level is
still an explicit choice, made once in the profile instead of after every boot.
Without a profile that sets `la_mv` (1800 or 3300) the operation is refused with
`BP0001` (`la voltage not set`) until the host sets one, here or in the profile.
Nothing is driven before an LA operation asks for it: the profile's voltage is not
applied at boot.

```json
{"cmd": "la_voltage", "mv": 3300}
{"status": "ok", "data": {"mv": 3300, "st": 1, "readback_mv": 3300}}
```

- `mv` (optional): `1800` or `3300`. **Omit `mv`** to query the current state
  without changing it.
- `st`: the raw TPS2116 status pin (`PG4`) level (0/1).
- `readback_mv`: `st` decoded to a rail voltage — `3300` or `1800` — i.e. what the
  mux says it is *actually* passing, independent of what was requested. `0` on a
  v2 pod, where `st` is ambiguous (see below).

A bare `{"cmd": "la_voltage"}` reports `{"mv": 0, …}` before any voltage is
set (it does not take the profile's). `status` also carries the current selection as `la_vccio_mv` (0 = unset).

#### 5 V and pin 21 (digital board v4)

On digital v4 (feature `la_5v`, hardware fact `vref_out`; firmware 3.10.13+) `mv` also
takes **`5000`**: 5 V I/O. In short, the bank stays at 3.3 V, J1 pin 21 (the pull-up rail) goes
to 5 V, and outputs reach 5 V through their pull-up. What it means for your wiring is on the
[5 V page](https://embeddedci.com/docs/benchpod-targets/5v-rs485#5v-io). This section is the protocol. No v4 board is built yet, so its numbers come
from the design and the datasheets.

The pod checks pin 21 after switching. Below 4.3 V it goes back to the previous voltage and
refuses with `BP0028`. `la_mv: 5000` in a wiring profile works the same way. Every other board
refuses `5000` as before (`"la voltage must be 1800 or 3300 (mv)"`).

```json
{"cmd": "la_voltage", "mv": 5000}
{"status": "ok", "data": {"mv": 5000, "st": 1, "readback_mv": 3300,
  "vref_out": {"source": "5v", "set_mv": 5000, "mv": 4920, "state": "ok", "up": true}}}
```

- `mv`: the DUT's I/O voltage (`5000` in 5 V mode); `readback_mv` stays the bank (3300).
  `status.la_vccio_mv` reports the same `mv`.
- `vref_out` (digital v4 only): pin 21. `source` `bank` (follows the bank, 1.8 or 3.3 V, also
  at power-up), or `5v`; `set_mv` what it should be; `mv` what the pod measures (`-1` without a
  reading); `up` pin 21 is ready for the pull resistors (high enough, and after 5 V no longer
  above its new setting). `state`:
  - `ok`: within the band of its setting (5 V mode: 4.3 to 5.3 V).
  - `high`: more than 0.2 V above its setting. A DUT signal above the I/O voltage lifts pin 21
    through the pull resistors (5 V signals with the pod set to 1.8 or 3.3 V). Select 5 V, or
    remove the signal.
  - `low`: more than 0.3 V below its setting: something on pin 21 draws too much current.
  - `short`: under half its setting: pin 21 is shorted or held down. The pull resistors are
    off until it comes back.
  - `unknown`: no reading yet.
- After any bank change the pod waits 30 ms before it drives: the LA clamps' reference follows
  the bank through a filter. The 30 ms is calculated from that filter, to be checked on a board.

#### J1 pin 21 (VREF OUT)

Treat pin 21 as an output only. Leave it disconnected from the DUT supply and
any external voltage source. The pod can drive this pin during startup and reset,
or after a failed reference selection on older firmware. Connecting two supplies
can back-power the target even when its own supply is off.

Select the appropriate I/O voltage for the target. The pod supplies the pull-up
reference internally. Remove legacy external reference settings from saved profiles
with the external rail physically disconnected.

> **1.8 V requires a v3 pod.** On v2 boards the TPS2116's `MODE` pin is tied to
> GND, which puts the part in a mode with no manual 1.8 V selection at all: with
> the select line low it passes the *higher* of its two inputs (always 3.3 V), and
> with the select line high it **shuts down** and leaves the bank rail
> unpowered. Firmware before this release called that shutdown state "1.8 V" — it
> never was one. v3 ties `MODE` to +3V3, which enables the real manual selection,
> and the pod now reports its revision in `status.board_rev`. On a v2 pod
> `{"mv": 1800}` returns an error instead of silently cutting the DUT's I/O rail;
> `3300` works on both. The boot default is also different: on v3 the mux comes up
> at **3.3 V**, on v2 it comes up **unpowered**.

> **Pulls at 1.8 V.** On v3 boards before digital v4 the LA1-LA6 pull-ups go to the bank rail
> and the LA7/LA8 pull-downs to ground; on digital v4 every channel pulls both ways and the
> pull-ups go to J1 pin 21, which follows the I/O voltage (see
> [Pull resistors on digital v4](#pull-resistors-on-digital-v4)). So pulls work at every
> I/O voltage and engaged pulls stay on when the bank switches (firmware with the `la_pull_1v8`
> feature; older firmware refused pulls at 1.8 V and released them on the switch to 1.8 V). The
> pre-production v2 boards had their pull-ups on 3.3 V and cannot run the bank at 1.8 V anyway.

#### Error cases

| Condition | Message |
|---|---|
| `mv` not 1800 or 3300 | `"la voltage must be 1800 or 3300 (mv)"` (digital v4: `"la voltage must be 1800, 3300 or 5000 (mv)"`) |
| `mv: 5000` and pin 21 stayed below 4.3 V (digital v4) | `BP0028`: `"5 V did not come up on pin 21 (4120 mV); check the USB supply"` |
| `mv: 1800` on a v2 pod | `"1.8 V needs a v3 pod; this board is v2 (its TPS2116 has no 1.8 V setting)"` |
| any LA op before a voltage is set | `BP0001` (`la_voltage_not_set`) |
| a **change** while any LA pin has a function | `BP0037` (`la_voltage_pins_in_use`, args `pins`: `"LA3 (uart_rx), LA4 (uart_tx)"`) |

> **Not while pins are in use.** Switching the bank glitches every LA line, so a change is refused while any pin is owned by a function other than
> `none` (see [pin ownership](#la-pin-ownership)); the message names each pin and its function.
> Re-setting the voltage that is already selected is always allowed. The console `la_voltage`
> command applies the same rule.

---

### `nrst` — drive the target's reset line

**v3 pods only.** rev3 gave the pod a dedicated reset output: `/NRST_CONTROL` on
**pin-header J1 pin 22**, driven from the MCU through a 330 Ω series resistor and
pulled up on the board by 10 kΩ to `LA_VCCIO` — i.e. to whatever the LA bank is
switched to (1.8 V or 3.3 V), so it matches the DUT's own logic level.

Before rev3 there was no such pin: nRESET had to borrow a logic-analyzer channel,
which cost a channel and had to be named on every `dap_start`. **That is gone** —
`dap_start` no longer takes an `nreset` field, and clients no longer choose a
channel. Wire the DUT's reset to J1 pin 22 and it works everywhere.

`nreset` survives one level up, in the tooling, as a **yes/no** — `benchpod flash
--nreset`, the SDK's `flash(..., nreset=True)`, the flash dialog's checkbox — where
it now means "the target's reset is wired to that pin", and turns on
connect-under-reset. The pod itself is never told: it drives the pin whenever
CMSIS-DAP asks.

The pin is driven **open-drain**: asserted it pulls the DUT's reset net low
(~105 mV), released it is genuinely high-impedance and the board's pull-up (or the
DUT's own reset circuit) sets the level. It never drives high, so a 1.8 V DUT is
never pushed above its own rail.

```json
{"cmd": "nrst", "assert": true}   // hold the target in reset
{"cmd": "nrst", "assert": false}  // release
{"cmd": "nrst", "pulse_ms": 50}   // assert, wait 50 ms, release
{"cmd": "nrst"}                   // query
{"status": "ok", "data": {"supported": true, "asserted": false}}
```

| Field | Type | Required | Description |
|---|---|---|---|
| `assert` | integer | no | `1` holds reset asserted (low), `0` releases it. |
| `pulse_ms` | integer | no | Assert, hold for this many milliseconds, then release. Clamped to 1–1000. Takes precedence over `assert`. |

**You do not need this to flash.** `dap_start`'s CMSIS-DAP `SWJ_PINS` command
drives the same pin, so an OpenOCD/pyOCD *connect-under-reset* works with no extra
call. `nrst` is for test steps that reset the DUT outside a debug session — e.g.
power-on-reset behaviour, or recovering a target that wedged itself.

#### Error cases

| Condition | Message |
|---|---|
| pod is a v2 board | `"nrst pin needs a v3 pod"` |
| `pulse_ms` ≤ 0 | `"pulse_ms must be > 0"` |

---

### `usb_host` — USB host mode

Firmware 4.0.3 and later (feature `usb_host_mode`; older firmware answers `usb_host` as an
unknown command, except development builds made with `USB_HOST=1`). The pod's USB port becomes a
full-speed USB host for the board under test, for a limited time, and reports the device that
enumerates on it: IDs, strings, speed, how long enumeration took, the configuration and its
interfaces. [`usb_flash`](#usb_flash--flash-a-board-over-usb) flashes the board over it.

Which port:

| Pod | Port | How the board connects |
|---|---|---|
| digital v4 and later | `usb_a` (the default) | its normal USB cable in the pod's USB-A host port |
| older pods only (no USB-A host port) | `usb_c` | the pod's own USB-C connector, through a breakout: D+, D- and GND to the board, 5 V from a supply into the pod's VBUS (the pod gives the board no VBUS: a board powered from USB gets the same 5 V) |

`status` `board_rev` tells them apart (`"v4"` has the USB-A host port).

```json
{"cmd": "usb_host", "enabled": true, "port": "usb_c", "timeout_s": 120}
{"cmd": "usb_host"}
{"status": "ok", "data": {
  "mode": "host", "port": "usb_c", "remaining_s": 112, "host_ms": 8011,
  "enumerations": 1, "attached": true, "enumeration": "done", "connected": true, "line_speed": "full",
  "device": {
    "vid": 11914, "pid": 3, "speed": "full", "usb": "2.10", "release": "1.00",
    "class": 239, "subclass": 2, "protocol": 1, "ep0_size": 64, "configurations": 1,
    "manufacturer": "Raspberry Pi", "product": "Pico", "serial": "E6614C311B7A8B22",
    "descriptor_ms": 182, "mounted_ms": 231,
    "config": {
      "value": 1, "max_power_ma": 100, "self_powered": false, "remote_wakeup": false,
      "interface_count": 2, "truncated": false, "malformed": false,
      "interfaces": [
        {"number": 0, "alt": 0, "class": 2, "class_name": "cdc", "subclass": 2, "protocol": 0, "endpoints": 1},
        {"number": 1, "alt": 0, "class": 10, "class_name": "cdc_data", "subclass": 0, "protocol": 0, "endpoints": 2}
      ]
    }
  }
}}
{"cmd": "usb_host", "enabled": false}
```

| Argument | Description |
|---|---|
| `enabled` | `true` starts host mode (or renews its timeout when it already runs on that port), `false` stops it. Without it the command only reads the state. |
| `port` | `"usb_a"`: the USB-A host port, on pods that have one (the default there). `"usb_c"`: the pod's own USB-C connector, on any pod, for a bench rig whose adapter cable powers the pod and carries D+/D- to the board. Required on a pod without a USB-A host port. |
| `timeout_s` | 1 to 3600, default 60. When it runs out the pod goes back to being a USB device by itself, so a client that disappears never leaves it off USB. |

| Field | Description |
|---|---|
| `mode` | `"device"` (normal), `"starting"`, `"host"` or `"stopping"`. The switch happens right after the reply: poll until `"host"`. |
| `port` | The port host mode runs on, `"none"` in device mode. |
| `remaining_s` | Seconds until the timeout. |
| `host_ms` | Time in host mode so far. |
| `enumerations` | Devices that enumerated since host mode started (a replug counts again). |
| `attached` | A device is enumerated now. |
| `enumeration` | How far the current device got: `none` (nothing since host start or the last detach), `running` (its device descriptor arrived), `done` (enumerated), `stuck` (no enumeration 2 s after its device descriptor; the pod reads configuration descriptors of up to 1024 bytes, and a longer one stops here). A stuck device is reported until the next device sends its descriptor. |
| `connected` | Host mode: a device's pull-up is on the port, before any enumeration. `false` while a board draws power but never shows up means its USB lines do not reach the pod. |
| `line_speed` | `"full"` or `"low"`: the line the device pulls up (D+ or D-); `"none"` when nothing is connected. `"low"` from a full-speed board means D+ and D- are swapped. |
| `device` | The device that enumerated last; kept after it detaches (`attached` false) until the next one. |
| `device.vid`, `device.pid` | Vendor and product ID. |
| `device.speed` | `"full"` or `"low"`. |
| `device.usb`, `device.release` | `bcdUSB` and `bcdDevice` as `"major.minor"`. |
| `device.class`, `subclass`, `protocol` | From the device descriptor (0 when the interfaces say it). |
| `device.manufacturer`, `product`, `serial` | String descriptors in ASCII (other characters read `?`), up to 47 characters; `""` when the device has none. |
| `device.descriptor_ms`, `mounted_ms` | From host start (or the previous detach) to the device descriptor and to the configured device. |
| `device.config` | The first configuration: `max_power_ma` (what the device declares it draws), `self_powered`, `remote_wakeup`, `interface_count` (alternate settings included) and up to 8 `interfaces` with their class numbers and names. `truncated`: the descriptor was longer than the pod reads; `malformed`: a descriptor in it had a bad length, so the list stops there. |

While the pod hosts, it is **off the computer's USB**: no USB console and no USB network
adapter. Start host mode over the network (LAN or Wi-Fi) or the cloud; a request over the
pod's own USB link is refused (BP0076, `usb_host_over_usb`). Other refusals: BP0077
(`usb_host_port_unavailable`, args `port`: no such port on this pod), BP0078 (`usb_host_no_crystal`:
the crystal clock is not running), BP0079 (`usb_host_other_port`, args `port`: host mode already
runs on the other port), BP0006 (`missing_argument`, `port`) on a pod without a USB-A host
port.

### `usb_cc` — USB-C CC-line state

**v3 pods only.** The pod is a USB-C sink with the usual 5.1 kΩ Rd on each CC
line; rev3 added an ADC tap on both. An attached source pulls one of them up
through its Rp, so the voltage is the source's **current advertisement** and the
line that is live gives the **cable orientation**.

```json
{"cmd": "usb_cc"}
{"status": "ok", "data": {
  "supported": true, "cc1_mv": 1682, "cc2_mv": 3,
  "orientation": "cc1", "advertised": "3.0A", "advertised_ma": 3000
}}
```

| Field | Description |
|---|---|
| `supported` | `false` on a v2 pod (no CC taps). |
| `cc1_mv` / `cc2_mv` | Measured CC pin voltages in millivolts. |
| `orientation` | `"cc1"`, `"cc2"`, or `"none"` — which line the source is pulling up. |
| `advertised` | `"none"`, `"default"`, `"1.5A"` or `"3.0A"`. |
| `advertised_ma` | The same as a number: `0`, `500`, `1500` or `3000`. |

Bands are the USB Type-C sink-side vRd thresholds: below 200 mV nothing is
advertised, 200–660 mV is default USB power, 660–1230 mV is 1.5 A at 5 V, and
above 1230 mV is 3.0 A at 5 V.

> A legacy USB-A-to-C cable or a plain 5 V supply presents **no Rp at all**: both
> CC lines read ~0 mV and this reports `"none"` even though VBUS is live. That is
> correct — there is no advertisement to read. Treat `"none"` as "unknown, assume
> the minimum", not as "not powered".

This is **report-only**: nothing in the firmware gates on it. It is there so a
host can decide whether the upstream supply can carry what it is about to switch
on — the internal 5 V eFuse (`target_power` eFuse 1) feeds both the screw
terminal and, on v3, the new USB-A output socket.

#### Budget accounting

USB-C VBUS is the **only** source of the pod's `+5V` rail (through input eFuse
U57), and that rail feeds both the pod's own electronics *and* eFuse 1 — the
internal DUT rail that `power_status` measures. So the advertised budget has to
cover the internal rail's draw, and

```
headroom  ≤  advertised_ma − power_status.internal.current_ua/1000
```

is an **upper bound**, not a promise: the pod's own consumption comes out of the
same budget and is not measured (there is no shunt on the pod's supply, on any
board revision). The **external** rail (eFuse 2) is fed from screw terminal J4, a
separate supply, so it does not count against the USB-C budget at all.

The web UI renders exactly this on its Power tab (`UsbBudgetPanel`).

#### Error cases

| Condition | Message |
|---|---|
| pod is a v2 board | `"usb cc monitoring needs a v3 pod"` |
| ADC conversion failed on a v3 pod | `"usb cc read failed"` |

---

### Target power supplies

What the DUT gets from the pod has one name, `supply`, in every command, reply and wiring profile
(firmware 4.0.7 and later, feature `supply_3v3_1v8`):

| `supply` | The DUT gets | Switch | Current monitor |
|---|---|---|---|
| `"5v"` | the pod's 5 V, through eFuse 1 (DUT INT terminal) | eFuse 1 | yes (INA238 `0x40`) |
| `"external"` | your own supply, 5 V to 20 V, through eFuse 2 (DUT EXT terminal) | eFuse 2 | yes (INA238 `0x44`) |
| `"3v3"` | switched 3.3 V on J1 pin 17, BenchPod v4 only | load switch, limit about 1.45 A, reverse blocking | no |
| `"1v8"` | switched 1.8 V on J1 pin 18, BenchPod v4 only | its own regulator | no |

`"3v3"` and `"1v8"` start off on v4 and later with profile-aware firmware. The active
profile can enable them independently at boot. Earlier firmware enabled both at boot. Older
boards have both pins always on: the hw fact `supply_3v3_1v8` (`status` `hw`) says which pods can
switch them, and `target_power` for `"3v3"` or `"1v8"` on any other pod is refused with `BP0092`.

**Only one of `"3v3"` and `"1v8"` by default** (firmware 4.2.5 or later). The two pins sit side by side, so
the pod refuses to switch the second one on while the first is on, with `BP0122`; the first stays as it
was. Both may be on when the **active wiring profile** has both `j1_3v3` and `j1_1v8` set to `true`: then
they come on with the profile, or later with `target_power`. There is no request flag for it, and naming
another profile in the request does not count.

- Switching off is always allowed, and switching on a supply that is already on changes nothing.
- A delayed switch-on (`delay_ms`) counts as on from the moment it is accepted. A delayed switch-off
  counts only once it happened: to go from one to the other, switch the first off, then the second on.
- Activating a profile that does not enable both leaves at most the one it enables on, and cancels
  delayed changes.
- The same check covers timed sequences: `bp.power_on("1v8")` while `3v3` is on fails that step.

This keeps a leftover or mistaken 3.3 V output from joining a 1.8 V board. It is not short-circuit
protection: with only `"3v3"` on and pins 17 and 18 bridged, 3.3 V still reaches the 1.8 V wire.

**Legacy names.** Firmware before 4.0.7 called the 5v and external supplies eFuse 1 and 2. The
request key `efuse` (`1` or `2`) is still accepted: `1` is `"5v"` and `2` is `"external"`. Send
`supply` or `efuse`, not both: a request with both is refused with `BP0091`. Replies and status
objects keep their `efuse` keys next to the new ones for hosts written before `supply`, but new
code uses `supply`. A value that is not one of the four names is refused with an error that lists
them.

Where it appears:

| Command | Request | Reply |
|---|---|---|
| [`target_power`](#target_power--enabledisable-a-target-power-efuse) | `supply` (or `efuse`) | `supply`, plus `efuse` for 5v and external |
| [`target_status`](#target_status--read-target-power-efuse-state) | none | `supplies` map, plus `efuse1` and `efuse2` |
| [`power_status`](#power_status--one-shot-rail-measurement) | none | `supplies` map, plus `internal` and `external` |
| [`power_profile`](#power_profile--record-a-rail-current-profile) | `supply` (or `efuse`) | `supply`, plus `efuse` |
| [wiring profile](#wiring-profiles-wiring_list-wiring_get-wiring_put-wiring_delete-wiring_default) | `supply` key (or `efuse`) | as saved |

```json
{"cmd":"target_power","supply":"external","enabled":true}
{"cmd":"target_power","supply":"3v3","enabled":false,"delay_ms":500}
{"cmd":"target_power","efuse":1,"enabled":true}
{"cmd":"power_profile","action":"start","supply":"5v","sample_rate_hz":500}
```

`"3v3"` and `"1v8"` have no current monitor: `power_status` reads 5v and external only, and
`power_profile` for either is refused with `BP0090` (measure them with an external current monitor).

---

### `target_power` — enable/disable a target-power eFuse

Switches one target-power supply on or off (see [Target power supplies](#target-power-supplies)).
This is how a host powers the DUT before flashing/debugging it (the CLI's `flash --target-power`,
for example, enables a supply, lets the target boot, then connects over SWD).

After a pod reset the 5v and external supplies return to off. The saved active profile
determines initial switched auxiliary outputs. Direct overrides are temporary.

#### Request

```json
{"cmd":"target_power","supply":"<5v|external|3v3|1v8>","enabled":<true|false>,"delay_ms":<ms>}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `supply` | string | yes (or `efuse`) | — | Which supply to switch: `"5v"`, `"external"`, `"3v3"` or `"1v8"`. |
| `efuse` | integer | legacy | — | `1` (5v) or `2` (external), the name before `supply`. Not together with `supply` (`BP0091`). |
| `enabled` | boolean | yes | — | `true` switches the supply on, `false` off. Firmware up to 3.10.13 took `"state":1\|0`. |
| `delay_ms` | integer | no | `0` | Apply the change after this many milliseconds. `0` = immediately. The command **acks right away** and the supply switches later from the pod's poll loop — so the connection is free to do something else meanwhile (e.g. enter `uart_proxy_start` to capture the target's boot output as it powers up). A new `target_power` for the same supply replaces a still-pending delayed change. A delayed switch-off that does not reach the supply switch is tried again until it does (firmware 4.2.7+). |
| `profile` | string | no | — | The wiring profile the board is powered on with (a name from `wiring_list`). The pod keeps it while the supply is on and `target_status` reports it, so every tool shows which wiring the DUT runs with, whoever turned it on. The tools set the profile's I/O voltage first; the pod does not. Ignored with `enabled` `false`, and for `"3v3"` and `"1v8"`. A bad name is refused with `BP0008`. |

#### Response

```json
{"status":"ok","data":{"supply":"5v","efuse":1,"enabled":true,"delay_ms":0}}
{"status":"ok","data":{"supply":"3v3","enabled":false,"delay_ms":0}}
```

| Field | Type | Description |
|---|---|---|
| `supply` | string | The supply that was switched (echoes the request, also when it was sent as `efuse`). |
| `efuse` | integer | `1` or `2`, for `"5v"` and `"external"` only: the legacy name, kept for older hosts. |
| `enabled` | boolean | The **requested** state (firmware up to 3.10.13: `1`/`0`). With `delay_ms` > 0 this is the state the supply will reach once the delay elapses. |
| `delay_ms` | integer | The delay applied (echoes the request; `0` when immediate). |

#### Error cases

| Condition | Message |
|---|---|
| neither `supply` nor `efuse` | `"missing supply (5v, external, 3v3, 1v8)"` |
| `supply` and `efuse` together | `BP0091` (`power_supply_and_efuse`) |
| `supply` not one of the four | `"supply must be one of 5v, external, 3v3, 1v8"` |
| `efuse` not 1 or 2 | `"invalid efuse: use 1 or 2, or supply 5v, external, 3v3, 1v8"` |
| `"3v3"` or `"1v8"` on a pod that cannot switch them | `BP0092` (`power_supply_not_on_pod`, arg `supply`) |
| `"3v3"` on while `"1v8"` is on (or the reverse), and the active wiring profile does not enable both | `BP0122` (`power_supply_interlock`, args `supply`, `other`) |
| `"external"` on while the [heat limit](#heat-limit) keeps it off (first v3 boards, firmware 4.2.7+) | `BP0124` (`power_external_heat`, arg `seconds`) |
| `enabled` missing or not `true`/`false` | `"enabled must be true or false"` |

> **Scheduled power-on + UART capture.** `uart_proxy_start` turns the connection
> into a raw byte stream, so that connection cannot send a power-on *while*
> capturing. Schedule it instead (or send it from a second connection):
> `target_power` with `delay_ms` → `uart_proxy_start` → the supply switches mid-
> capture and you catch the boot banner.

> Read the supplies' fault/valid status with `target_status`. (Firmware before 3.9.0 also had
> `power` and `pstat` on the USB console; a computer on the USB cable now uses these JSON
> commands over the [USB network adapter](usb-serial-interface.md#usb-network-adapter).)

---

### `target_status` — read target-power eFuse state

Reports the live enable/fault/valid state of every target-power supply (see
[Target power supplies](#target-power-supplies)). On the STM32H563 pod the 5v and external
supplies' `V` (power-good) and `FLT` (fault) lines are wired to the TCA9554 power expander
at I2C `0x22`, so `status_supported` is always `true`.

#### Request

```json
{"cmd":"target_status"}
```

No parameters.

#### Response

```json
{"status":"ok","data":{"efuse1":{"enabled":true,"fault":false,"valid":true,"flt_pin":0,"reverse_blocks":0,"profile":null},"efuse2":{"enabled":false,"fault":false,"valid":false,"flt_pin":0,"reverse_blocks":0,"profile":null},"status_supported":true,"supplies":{"5v":{"enabled":true,"fault":false,"valid":true,"flt_pin":0,"reverse_blocks":0,"profile":null},"external":{"enabled":false,"fault":false,"valid":false,"flt_pin":0,"reverse_blocks":0,"profile":null},"3v3":{"enabled":true},"1v8":{"enabled":true}}}}
```

| Field | Type | Description |
|---|---|---|
| `supplies` | object | Each supply by name (firmware 4.0.7+): `"5v"` and `"external"` with the fields below, and on a pod that switches them (hw fact `supply_3v3_1v8`) `"3v3"` and `"1v8"` with `enabled` only. Other pods leave those two out. `efuse1` and `efuse2` carry the same objects for `"5v"` and `"external"` under their older names. |
| `efuseN.enabled` | boolean | `true` if the eFuse EN output is currently driven on (firmware up to 3.10.13: `1`/`0`, as `fault` and `valid`). |
| `efuseN.fault` | boolean | `true` while the eFuse has a confirmed fault: `FLT` held for 30 ms and not reverse-current blocking (below). Firmware before 3.10.1: the `FLT` pin as read. |
| `efuseN.flt_pin` | integer | `1` if the `FLT` pin is asserted right now (firmware 3.10.1+). |
| `efuseN.read_ok` | boolean | Only present when it is `false`: the power expander did not answer, so `flt_pin` and `valid` are unknown and reported as `0` and `false`. `enabled` is the last state set, `fault` the last confirmed one (firmware 4.2.7+). |
| `efuseN.reverse_blocks` | integer | How many times since boot a held `FLT` was reverse-current blocking, not a fault (firmware 3.10.1+). |
| `efuseN.valid` | boolean | `true` once the eFuse's input supply is valid and its inrush is done (the TPS259470A's `AUXOFF` pin). It is not output power good: no output fault takes it low. |
| `status_supported` | boolean | `true` — `V`/`FLT` are wired through the power expander. |

The TPS259470A pulls `FLT` low for real faults and also while it blocks reverse current: when
its output is more than 29 mV above its input it turns off its blocking FET, and turns it back on
only once the input is 104 mV above the output. With a light load, a dip of the pod's 5 V (a Wi-Fi
bridge on the USB-A port transmitting, for example) can hold `FLT` low for tens of ms while the
output stays up. So a held `FLT` (firmware 3.10.1+) is a fault only when the output's current
monitor shows the output collapsed (below 1 V) or carrying current (over 250 mA, the limits are
about 2 A and 3 A); otherwise it counts in `reverse_blocks`.

`FLT` is also sampled every 10 ms in the background, so a trip is reported asynchronously
(and over the cloud as an `efuse.event` frame) without polling this command. The eFuses
auto-retry after ~110 ms, and `FLT` stays asserted through the retry, so the sampling
interval never misses a trip.

---

From firmware 3.10.8 each eFuse object also has `"profile"`: the wiring profile named
when that supply was switched on (`target_power` `profile`), or `null` when it is off or none was
named.

### `power_status` — one-shot rail measurement

Reads both on-board INA238 current monitors (`0x40` = the `"5v"` supply, `0x44` = `"external"`)
and reports each supply's bus voltage and current. `"3v3"` and `"1v8"` have no monitor. Boards with the pod's own current monitor
(`0x41`, capability `pod_current`) add `pod`: what the pod itself draws from its 5 V input. This is the cheap "what is the DUT
drawing right now" call; for a waveform over time use
[`power_profile`](#power_profile--record-a-rail-current-profile).

#### Request

```json
{"cmd":"power_status"}
```

No parameters. (Treated as a high-frequency poll: it is not traced on the console.)

#### Response

```json
{"status":"ok","data":{"supplies":{"5v":{"ok":true,"bus_mv":5008,"current_ua":142300},
                                   "external":{"ok":false,"bus_mv":0,"current_ua":0}},
                       "internal":{"ok":true,"bus_mv":5008,"current_ua":142300},
                       "external":{"ok":false,"bus_mv":0,"current_ua":0},
                       "pod":{"ok":true,"bus_mv":5012,"current_ua":231000,"total_ua":373300},
                       "temp_c":41,"heat_off":false}}
```

| Field | Type | Description |
|---|---|---|
| `supplies` | object | `"5v"` and `"external"`, each with the three fields below (firmware 4.0.7+). `internal` and `external` at the top level carry the same readings under the older names (`internal` is `"5v"`). |
| `<supply>.ok` | boolean | `false` when that INA238 did not answer (an unpopulated / unpowered supply). |
| `<supply>.bus_mv` | integer | Bus (DUT-side) voltage in mV. |
| `<supply>.current_ua` | integer | Current in µA, computed from the measured shunt voltage and the known shunt resistance — signed, so a back-feeding DUT reads negative. |
| `pod` | object | Only on boards with the pod's own monitor (`0x41`): `ok`, `bus_mv` and `current_ua` of the pod's own 5 V draw (the DUT's 5v supply bypasses that shunt), and `total_ua` = pod + 5v supply, which is what the USB-C input delivers (compare it with `status.usb.source_ma`). `total_ua` is left out when either read failed. The console `ina` line `pod(0x41)` (development builds) shows the same reading. |
| `pod.input_alert` | object | Digital v4 only (firmware 4.0.10+): the input undervoltage alert. The pod's own monitor raises it when the USB-C input (`+5V_IN`, behind the input eFuse) drops below `limit_mv` (4500); an overload of the input shows up the same way, since the eFuse limits the current and the voltage drops. `active`: the input is low now. `events`: dips since boot (one event per dip, however long). `before_boot`: the input was low before this boot and the pod restarted without losing its power entirely (with a full power loss, `status.reset` says `"power-on"`). `min_mv`: the lowest input voltage read during the dips (`null` when none was read). `last_s_ago`: seconds since the last dip started (`null` without one). Left out on other boards. |
| `temp_c` | integer | The temperature of the pod's own processor in degrees Celsius, as in [`diag`](#diag--heap-stack-and-network-diagnostics), not of the board under test. Absent until the first reading and on firmware before 4.3.0. |
| `heat_off` | boolean | `true` while the pod is [shut down for heat](#heat-shutdown) (firmware 4.3.0 or later). |
| `heat_limit` | object | Only on the first v3 boards (firmware 4.2.7+): the [heat limit](#heat-limit) on `"5v"` and `"external"` together. `state`: `"ok"` or `"off"` (the pod switched external off; stays until it is switched on again). `trips`: how often since boot. `retry_s`: seconds until external may be switched on again, `0` = now. |

Both reads are taken under the hardware lock that serialises this I2C bus against the console
`ina` command, the eFuse expander and the profile sampler.

---

<a id="heat-shutdown"></a>
#### Heat shutdown

From firmware 4.3.0, when the pod's processor reads 95 C twice in a row (it is read every 2 s), the
pod switches off:

- every supply it switches for the board under test: `"5v"`, `"external"`, `"3v3"` and `"1v8"`, a
  delayed switch-on included;
- its own outputs: the DAC (stopped and parked), the 4-20 mA output (to 4 mA, its lowest), a control loop, emulated
  sensors (defined again when you need them), CAN, step trains, SPI, I2C, UART and debug sessions,
  USB host mode, GPIO outputs and pull resistors. On a two-board pod also the analog module's power.

A running sequence is aborted; its `safe_state` and `finally` still run, and a step in them that
drives something may be refused. The I/O voltage and J1 pin 21 stay as they are.

Until it has cooled down, the pod refuses what drives or heats anything, captures included, with
`BP0128` (`pod_too_hot`, args `temp` and `resume`), on every transport and in a sequence. Reads, every
way to stop or switch off something, `reboot`, settings and updates still work.

When it reads 70 C or less twice in a row it takes those commands again. It never switches anything
back on by itself: switch on what you need, on a two-board pod the analog module first
([`module_power`](#module_power--module-and-bridge-port-power)). A restart does not end the shutdown, and a pod restarted
while hot leaves the supplies of its stored wiring profile off. Removing the power does end it, but a
pod that is still hot shuts down again after about 4 s.

`diag` has `temp_c`, `heat_off` and `heat_trips`, `power_status` has `temp_c` and `heat_off`, the status LED
blinks red, and the console `status` shows `BP0128` on its `heat` line. Only the processor has a
sensor: the supplies' switches and the analog module may be hotter.

---

<a id="heat-limit"></a>
#### Heat limit on the first v3 boards

The first v3 boards (the v3 boards without the pod's own current monitor, so without `pod` in
`power_status`) get too hot when `"5v"` and `"external"` both run near their limits for long.
From firmware 4.2.7 they allow that for short peaks only. Every other board has no such limit.

- The limit is on both currents together: 4 x I(5v)^2 + 5 x I(external)^2 above 46, in amps. For
  example 2 A on 5v with more than 2.45 A on external, or 1.5 A with more than 2.7 A. With less than
  0.5 A on 5v it does not apply, so external alone keeps its full rating, and so does 5v alone.
- Over the limit for about 1 s in total, the pod switches external off. 5v stays on. Time under
  the limit gives the 1 s back ten times slower, so repeated peaks add up.
- External then stays off for 10 s while the board cools: switching it on, also delayed, from
  SCPI or from a sequence, is refused (`BP0124`).
- The status LED blinks red during the 10 s. `power_status` has the state in
  `heat_limit`, and a cloud pod sends it as `heat` in the `efuse.event` frame of eFuse 2.

---

<a id="power-profile"></a>
### `power_profile` — record a rail current profile

Samples one supply's ("5v" or "external") INA238 continuously and returns the statistics (and optionally the
waveform) of the window. This is what turns "the board browns out sometimes" into a number:
inrush at power-on, sleep-current floors, the energy of one duty cycle.

#### Supply limits (rev3 hardware)

| | `5v` (eFuse 1) | `external` (eFuse 2) |
|---|---|---|
| Source | 5 V from USB-C | J4 terminal, 5–20 V |
| INA238 | `0x40`, 50 mΩ shunt | `0x44`, 30 mΩ shunt |
| Current LSB | 100 µA | 167 µA |
| Full scale | ±3.28 A | ±5.46 A |
| eFuse current limit (TPS259470A) | ≈ 2.0 A | ≈ 3.0 A |
| Over-voltage lockout | 5.7 V | ≈ 21.8 V |

The eFuses auto-retry after ~110 ms and blank faults for ~2.8 ms, so **a fast trip (< 1 ms)
will not appear in a ~1 kHz profile** — `stats.fault` is the reliable indicator that one
happened. `VBUS` is measured on the **DUT side** of the eFuse. (The ADC `current_in` input is a
4–20 mA terminal, 249 Ω or 100 Ω from analog module v4, *not* the DUT supply — do not use it for this.)

#### Start

```json
{"cmd":"power_profile","action":"start","supply":"5v","sample_rate_hz":1000,"max_duration_ms":60000,"keep_samples":2048}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `supply` | `"5v"` or `"external"` | no | `"5v"` | Which supply to sample. `"3v3"` and `"1v8"` have no current monitor: `BP0090`. |
| `efuse` | `1` or `2` | legacy | — | The name before `supply`. Not together with `supply` (`BP0091`). |
| `sample_rate_hz` | integer | no | `500` | 100..500, whole numbers only. Accurate to ~200 Hz; above that the sampler (one register read per worker pass) beats against the pass interval and flattens near 365 Hz. `stats.sample_rate_hz` reports what was delivered, `stats.adc_sample_rate_hz` what the sensor was configured for. |
| `max_duration_ms` | integer | no | `60000` | 1..600000. The sampler stops by itself at the limit and marks the result `truncated`. |
| `keep_samples` | integer | no | `0` | 0..4096 samples to keep for the reply. `0` = statistics only. |

```json
{"status":"ok","data":{"started":true,"supply":"5v","efuse":1,"sample_rate_hz":907}}
```

The INA238 is put into continuous shunt+bus mode with a conversion time × averaging that makes
one conversion period ≈ the sample period (gap-free). The hw worker reads **one** register per
pass — a shunt value every period, a bus voltage every ~10 ms, the last bus value held in
between — so the worker is never blocked. `ADC_CONFIG` is restored when the profile ends.

Statistics run over **every** raw sample. The samples kept for the reply are **bin-averaged**
down to `keep_samples`: when the store fills, neighbouring entries are averaged in pairs and
the bin size doubles, so every entry averages the same number of raw samples.

A `target_power` with `delay_ms` may fire while a profile is running — that is how you capture
inrush: start the profile, then schedule the supply on.

#### Stop and read the result

```json
{"cmd":"power_profile","action":"stop"}
```

Stops the sampler (if running) and returns the result using the same chunked framing as
`la_capture` — `"more":true` on every packet but the last:

```json
{"status":"ok","t_us":[0,1102,2204],"current_ua":[830,142300,141900],"bus_mv":[5008,4990,4992],"more":true}
{"status":"chunk","t_us":[…],"current_ua":[…],"bus_mv":[…],
 "stats":{"supply":"5v","efuse":1,"sample_rate_hz":364,"adc_sample_rate_hz":907,"n":3640,"duration_ms":10000,
          "avg_ua":141200,"min_ua":830,"peak_ua":612400,
          "avg_mv":4995,"min_mv":4870,"max_mv":5012,
          "energy_uj":7052000,"charge_uc":1412000,
          "fault":false,"truncated":false},"more":false}
```

| Field | Meaning |
|---|---|
| `t_us` | Start of each bin, µs since the profile started. |
| `current_ua` / `bus_mv` | Bin-averaged current (µA, signed) and bus voltage (mV). |
| `stats.sample_rate_hz` | Samples per second actually **delivered** (`n` over `duration_ms`, measured). |
| `stats.adc_sample_rate_hz` | Conversion rate the current monitor was configured for — the ceiling `sample_rate_hz` works towards, not what arrived. |
| `stats.n` | Raw samples taken (not the number returned). |
| `stats.energy_uj` / `charge_uc` | ∫I·V·dt in µJ and ∫I·dt in µC over every raw sample. |
| `stats.supply` / `stats.efuse` | The supply that was sampled and its legacy number. |
| `stats.fault` | An eFuse fault was seen at any point in the window. |
| `stats.truncated` | The sampler stopped itself at `max_duration_ms`. |

The result is kept until it is read or the next `start`. Errors: `"no power profile to stop"`
when none ran.

#### Status

```json
{"cmd":"power_profile","action":"status"}
{"status":"ok","data":{"running":true,"supply":"5v","efuse":1,"elapsed_ms":4213,"n":3821}}
```

#### One-shot

Omit `action` and give `duration_ms`: the pod starts, waits (without blocking the worker) and
then sends the same reply `stop` would. Needs a streaming connection.

```json
{"cmd":"power_profile","supply":"5v","duration_ms":2000,"sample_rate_hz":500,"keep_samples":1024}
```

#### Error cases

| Condition | Message |
|---|---|
| a profile is already running | `"power profile already running on the 5v supply"` |
| `supply` and `efuse` together | `BP0091` (`power_supply_and_efuse`) |
| `supply` `"3v3"` or `"1v8"` | `BP0090` (`power_no_meter`, arg `supply`) |
| `supply` not one of the four | `"supply must be one of 5v, external, 3v3, 1v8"` |
| `efuse` not 1 or 2 | `"invalid efuse: use 1 or 2, or supply 5v, external, 3v3, 1v8"` |
| `sample_rate_hz` out of range | `"sample_rate_hz must be 100..500"` |
| `max_duration_ms` / `duration_ms` out of range | `"max_duration_ms must be 1..600000"` / `"duration_ms must be 1..600000"` |
| `keep_samples` > 4096 | `"keep_samples must be 0..4096"` |
| the supply's INA238 does not answer | `"power profile: the current monitor for the 5v supply (I2C 0x40) is not responding"` |
| not enough heap for `keep_samples` | `"not enough memory to keep N samples (M bytes); ask for fewer keep_samples"` |
| `action` not recognised | `"action must be start, stop or status"` |
| no `action` and no `duration_ms` | `"power_profile needs an action (start, stop, status) or duration_ms for a one-shot"` |
| `stop` with nothing to return | `"no power profile to stop"` |
| kept samples requested over the cloud **command** channel | `"the power profile kept N samples; read them over a stream connection (LAN or tunnel), or start with keep_samples 0"` |
| a one-shot over the cloud command channel | `"a one-shot power_profile waits for its result, which needs a stream connection; over the cloud command channel use action start, then stop"` |

The chunked result needs a streaming connection (LAN, or a cloud **tunnel**); the single-reply
cloud command channel can still `start`, `status` and `stop` a `keep_samples: 0` profile.

The [features table](#features-table) has `power_profile`.

---

### `uart_proxy_start` — transparent UART bridge

Bridges a DUT UART through two LA channels, turning the connection into a serial-over-TCP pipe (the network equivalent of the console's `uart-proxy`). The iCE40 gateware runs a soft UART on the chosen channels (**8N1** by default; 8E1, 8O1, 8N2 and the other parity and stop-bit combinations with gateware v56+). The LA pins run at the I/O voltage: 1.8 V or 3.3 V, and on digital v4 also 5 V (feature `la_5v`, see [5 V I/O](https://embeddedci.com/docs/benchpod-targets/5v-rs485#5v-io)). On older boards a 5 V UART needs a level shifter between the pod and the device. An RS-485 bus (Modbus RTU) needs an external RS-485 transceiver between the pod and the bus. The MCU forwards bytes both ways over SPI.

Like `dap_start`, this is **connection-scoped** and changes how the connection's bytes are interpreted:

1. Send `uart_proxy_start` as a normal JSON command. The pod arms the UART and replies `{"status":"ok","data":"uart ready"}` **while still in JSON mode**.
2. **Immediately after the ack the same TCP connection becomes a transparent byte stream:** everything you send is transmitted to the DUT, and everything the DUT sends is delivered back to you (asynchronously — no polling).

#### Request

```json
{"cmd":"uart_proxy_start","rx":<1-14>,"tx":<1-14>,"baud":115200,"parity":"none","stop_bits":1,
 "half_duplex":false,"tx_gap_us":0,"entry":{"reset_ms":10,"tx_low":true,"hold_ms":10,"idle_ms":10,"hex":"00"}}
```

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `rx` | integer | yes | — | LA channel the FPGA samples (wire the DUT's TX here). |
| `tx` | integer | yes | — | LA channel the FPGA drives (wire the DUT's RX here); distinct from `rx`, or the same channel with `half_duplex`. |
| `baud` | integer | no | 115200 | Line rate; the firmware computes the FPGA bit-period divisor. ≤115200 solid, higher best-effort. |
| `parity` | string | no | `"none"` | `"none"`, `"even"` or `"odd"`: a parity bit after the 8 data bits, sent and checked. A received frame with a wrong parity bit is still delivered, and `status` reports `uart_rx_parity_error: true` until the next session. Gateware v56+. |
| `stop_bits` | integer | no | `1` | `1` or `2`. The pod sends this many; when receiving it checks the first one, as most UARTs do. Gateware v56+. With `half_duplex` on gateware older than v78 the pod does not hear a device that answers before the second stop bit ends; use `1` there. |
| `half_duplex` | boolean | no | `false` | A one-wire UART: `rx` and `tx` are the same LA channel. The pod only pulls the line low and lets the pull-up hold it high, so the device can answer on the same wire, and it does not read back its own bytes. It does not listen while it sends: bytes sent while a reply is still arriving cut that part out of the reply, without an error, so read the whole reply first. Use LA1 to LA14 on digital v4 or LA1 to LA6 on earlier boards (the pod holds the pull-up for the session) or a pull-up on the board. Gateware v57+ (`uart_hd` in the [features table](#features-table)). |
| `de` | integer | no | none | An RS-485 transceiver's DE (tied to /RE) on this LA channel. The pod drives it high from the moment it has a byte to send, before the start bit, to the end of the last stop bit, and low otherwise, so the transceiver listens whenever the pod is not sending. A pin of its own, not `rx` or `tx`. Gateware v58+ (`uart_de` in the [features table](#features-table)). |
| `de_active_low` | boolean | no | `false` | Drive `de` low while sending, for a transceiver whose enable is active low. |
| `tx_gap_us` | integer | no | `0` | The pod keeps the line idle at least this many microseconds after the stop bit(s) of each byte it sends, the `entry` bytes included: `0` to `1000000`. For a device that cannot take bytes back to back, such as a boot ROM at a low clock or a console that polls its UART. The gap is a minimum. Up to 63 bit times (546 us at 115200) the FPGA times it, rounded up to a whole bit (gateware v78+). Longer gaps, and every gap on older gateware, are timed by the firmware and come out longer, usually by 0.3 to 2 ms and by more while the pod runs a long command; `de` then goes inactive between the bytes. The pod queues up to 4096 bytes and drops what does not fit (`uart_tx_dropped` in [`diag`](#diag--heap-stack-and-network-diagnostics)), so send long data in parts. It does not affect receiving. Feature `uart_tx_gap` in the [features table](#features-table). |
| `entry` | object | no | none | A boot-mode entry the pod runs before the ack, timed on the pod so no network delay sits between the reset and the first byte. See [boot-mode entry](#boot-mode-entry). Needs the pod's reset pin (`nrst_pin` in `caps`). |

#### USB serial port (`"port":"usb"`)

Firmware 4.0.3 and later (feature `uart_usb`). With `"port":"usb"` the bridge carries the serial
port of the board the pod hosts ([`usb_host`](#usb_host--usb-host-mode) on): a CDC ACM port, or the
FTDI, CP210x or CH34x chip of a dev kit, instead of the soft UART on LA channels. No LA channel, pull-up
or I/O voltage is involved and none is touched. After the ack the connection is the same raw byte
stream: client bytes go to the port, the port's bytes come back, `<1 s idle> +++ <1 s idle>` returns
to JSON, and closing the socket ends the session. Ending the session closes the port (DTR and RTS go
low, as when a computer closes a serial port) and frees its 4 KB receive ring.

```json
{"cmd":"uart_proxy_start","port":"usb","baud":115200,"dtr":true,"rts":true,"parity":"none","stop_bits":1}
{"status":"ok","data":"uart ready"}
```

| Field | Type | Default | Description |
|---|---|---|---|
| `port` | string | none | `"usb"`. Left out: the soft UART on `rx` and `tx`. |
| `baud` | integer | 115200 | 300 to 3000000. Real on a USB-serial chip; a board's own USB port ignores it. |
| `dtr`, `rts` | boolean | `true` | The control lines. Many boards reset or enter their loader on these: set them to what the board expects. |
| `data_bits`, `parity`, `stop_bits` | | `8`, `"none"`, `1` | 5 to 8; `"none"`, `"even"` or `"odd"`; 1 or 2. |

`rx`, `tx`, `half_duplex`, `de` and `entry` do not apply. Client bytes the port cannot take within
20 ms are dropped; when the board resets and enumerates again the session stays open (no bytes
meanwhile) and the pod sets baud, format and lines again once a port of the same kind is back. The
session ends, and the pod closes the connection, when host mode ends or its timeout runs out.
Refusals: BP0085 (`usb_serial_no_port`, arg `why`: host mode off, no device attached or no serial
port), BP0086 (`usb_serial_busy`: a `usb_flash` or `usb_check` runs), BP0049 (`uart_session_open`:
another UART session is open). While the port is open, `usb_flash` and `usb_check` are refused
(BP0084 and BP0087). The SDK's UART capture (`capture_uart`) and `open_uart` take `"port":"usb"` on
top of this command.

#### Boot-mode entry

Some boot ROMs pick their mode from the level of the UART pin when the chip leaves reset, then
expect a byte soon after. `entry` runs that sequence on the pod:

1. With `tx_low`, drive TX low.
2. Hold the target in reset (the pod's reset pin) for `reset_ms`, then release it.
3. Wait `hold_ms` (TX still low with `tx_low`).
4. Arm the UART: TX is released and the line idles high.
5. Wait `idle_ms`, then send the `hex` bytes.
6. Reply `"uart ready"`; the connection carries raw bytes from here.

| Field | Type | Default | Description |
|---|---|---|---|
| `reset_ms` | integer | `10` | Reset hold, 0 to 1000 ms. |
| `tx_low` | boolean | `true` | Hold TX low across the reset release. `false` leaves TX idle high (a plain reset followed by a timed write). |
| `hold_ms` | integer | `10` | Time after the reset release before TX is released, 0 to 1000 ms. |
| `idle_ms` | integer | `10` | Time from TX release to the first byte, 0 to 1000 ms. |
| `hex` | string | none | Bytes sent right after `idle_ms`, as hex, at most 32 bytes. |

`{"entry":{}}` runs the sequence with the defaults and sends nothing. The target's own timing
requirements come from its datasheet; the pod's waits are in whole milliseconds.

#### Response

```json
{"status":"ok","data":"uart ready"}
```

After this line, the byte stream is raw UART (no more JSON until the connection returns to JSON mode, below).

#### Leaving the mode

There is no single "escape key" for a network client, so the proxy ends on either:

- **Closing the socket** (primary, recommended) — the pod auto-disarms the UART and releases the TX channel to high-Z.
- A **guard-timed `+++` escape** (Hayes convention): ≥1 s idle, then `+++`, then ≥1 s idle with no other bytes → the connection returns to JSON mode on the same socket. (The `+++` is also passed through to the DUT.)

There is **no inactivity timeout** — an idle serial console stays open.

#### Error cases

| Condition | `message` |
|---|---|
| `rx`/`tx` field missing | `"missing rx"` / `"missing tx"` |
| an LA channel is outside 1..14 | `"invalid uart args"` |
| `rx` and `tx` are the same channel without `half_duplex` | code `BP0018` |
| `half_duplex` with two different channels | code `BP0019` |
| `half_duplex` on gateware older than v57 | code `BP0017` |
| `entry` on a pod without the reset pin | code `BP0020` |
| an `entry` time out of range, or `hex` not hex or longer than 32 bytes | code `BP0021` |
| `de` is the `rx` or `tx` channel | code `BP0022` |
| `de` on gateware older than v58 | code `BP0017` |
| `tx_gap_us` is not a whole number from 0 to 1000000 | code `BP0123` |
| `parity` or `stop_bits` has another value | `"invalid uart frame: parity is none, even or odd; stop_bits is 1 or 2"` |
| parity or two stop bits on gateware older than v56 | `BP0017` (feature `parity and stop_bits`, min 56) |
| a UART proxy is already active (console or another connection) | `BP0049` (`uart_session_open`) |
| `rx` or `tx` belongs to another function | `BP0031` (see [pin ownership](#la-pin-ownership)) |
| `rx`/`tx` on a channel with its pull-**down** engaged (LA7 or LA8 before digital v4) | `BP0032`: the UART idles high |
| the iCE40 does not answer after arming | `"uart proxy failed: FPGA not responding (check gateware)"` |

`rx` and `tx` are **claimed** for the session (functions `uart_rx` / `uart_tx`, or `uart_hd` for the one pin of a half-duplex UART, and `uart_de` for `de`) and released
when the proxy ends, so nothing else can be armed onto them meanwhile.

> **RX pull hold.** The proxy holds the RX line high for the session so a DUT's floating TX
> pin does not decode as a flood of `0x00` before its firmware brings the UART up. On digital
> v4 this works on every channel (a 10k pull-up to J1 pin 21). On older boards it only
> happens on **LA1-LA6**, whose resistors pull **up** (to the bank rail, so at 1.8 V too;
> firmware before `la_pull_1v8` skipped it at a 1.8 V bank): LA7/LA8 pull *down* (engaging theirs
> would guarantee the very flood it prevents) and LA9-LA14 have no resistor. On the digital
> v4 board every channel pulls up (10k, 2.2k on a one-wire line). This session hold is separate from the 5 V output rule and
> temporarily replaces even an explicit off setting. When the proxy ends the previous state
> is restored unless a new pull command succeeded on that channel during the session.
> A failure to restore it is logged on the console.

---

## SPI master (flash an SPI device)

Gateware v45+ (`status` caps `spi_master`; `spi_stream` with it on firmware that has the command).  The iCE40 engine that runs SWD has a second job:
an SPI master on any four LA pins, used to read and program SPI NOR flash (W25Q, MX25, GD25,
IS25 and other 25-series parts) or to talk to any other SPI device.  One engine, so an SPI
session and an SWD session (`dap_start`) exclude each other.  From gateware v65 the engine is not
in the emulation image: `spi_start` switches to the loop image first when no I2C, SPI or UART
sensor runs, and fails with `BP0059` while one does ([the emulation image](#the-emulation-image)).

Hold the DUT in reset while you flash its SPI flash (`{"cmd":"nrst","assert":true}`) so its own
controller does not drive the same wires, and release it afterwards.

Every command and reply fits one cloud frame, so all of this also works over the cloud
command channel.

### `spi_start` — claim four pins for SPI

```json
{"cmd":"spi_start","sck":3,"mosi":4,"miso":5,"cs":6,"clock_hz":1000000,"mode":0}
```

| Field | Meaning |
|---|---|
| `sck`, `mosi`, `miso`, `cs` | LA pins 1..14, all different |
| `clock_hz` | SCK rate in Hz, default 1000000.  The pod picks the nearest rate at or below it from 24 MHz / (2 * n), n = 2..63: 6 MHz down to 190 kHz |
| `mode` | 0 (default), 1, 2 or 3 (CPOL = mode / 2, CPHA = mode % 2).  Modes 1 and 2 need gateware v55 (firmware with I2C master support) |

Reply: `{"sck":3,"mosi":4,"miso":5,"cs":6,"clock_hz":1000000,"mode":0}` with the rate actually used.
CS is driven high (released) until a transfer.  Needs the LA voltage set first.

Errors: `BP0017` (the SPI master needs gateware v45, modes 1 and 2 v55), `BP0004` (an SPI session
is open), `BP0005` (the engine runs an SWD or I2C session), and the pin codes `BP0031` / `BP0032`.

### `spi_stop` / `spi_status`

`{"cmd":"spi_stop"}` releases the four pins (they go back to high-Z).
`{"cmd":"spi_status"}` returns `{"active":false}` or the session's pins, rate, mode and whether
CS is held.

### `spi_xfer` — raw full-duplex transfer

```json
{"cmd":"spi_xfer","tx":"nwAAAA","cs":"release"}
```

`tx` is 1..768 bytes, base64url.  The reply carries the bytes clocked in at the same positions:
`{"rx":"_-9AFw","cs":"released"}`.  CS is asserted before the first byte; `"cs":"hold"` keeps
it asserted for the next `spi_xfer`, so one transaction can span several commands.

### `spi_stream` — send a staged upload in one CS frame

For data too big for `spi_xfer`, such as an FPGA bitstream into its slave-SPI configuration port.
Stage the bytes in PSRAM first with `load_bin` and `"psram":true` (a stream connection), then:

```json
{"cmd":"spi_stream","len":262144,"head":"egAAAA","cs":"release"}
```

| Field | Meaning |
|---|---|
| `len` | bytes of the staged upload to send (0 .. its size; 0 sends only `head`) |
| `head` | optional, up to 64 bytes (base64url) sent first in the same frame, e.g. a command opcode |
| `cs` | `release` (default) or `hold` after the last byte |

CS is asserted once and stays asserted for the whole stream; between 512-byte chunks SCK pauses
(about 3 ms per chunk, so about 1.5 s for 256 KB at 6 MHz).  A held CS from an earlier
`spi_xfer` is released first, so the stream is a frame of its own.  The pod holds the PSRAM bus
and the heavy-operation gate while it runs: send it on the connection that did the upload, or
after that connection closed.  Reply: `{"sent":262144,"ms":1450,"cs":"released"}`.

Errors: `nothing staged: load_bin with "psram":true first`, `len is more than the staged upload`,
`busy` (a capture or another connection owns the gate), `spi_stream: SPI transfer failed after N
bytes`.

Example, an ECP5 (Lattice sysCONFIG slave SPI, write-only), with PROGRAMN and DONE on two more
LA pins as `gpio`: pulse PROGRAMN low, wait 50 ms, `spi_xfer` `xgAAAA` (ISC_ENABLE 0xC6 + 3 zero
bytes), `spi_stream` with `head` `egAAAA` (LSC_BITSTREAM_BURST 0x7A + 3 zero bytes) and `len` the
bitstream size, `spi_xfer` `JgAAAA` (ISC_DISABLE 0x26), then read DONE.

### `spi_flash` — SPI NOR flash operations

Standard 25-series commands with 3-byte addresses (the first 16 MB).

| Request | Reply |
|---|---|
| `{"cmd":"spi_flash","op":"id"}` | `{"id":"ef4017","present":true,"size":8388608,"status":0}` |
| `{"cmd":"spi_flash","op":"read","addr":0,"len":1024}` | `{"addr":0,"len":1024,"data":"<b64url>"}` (len 1..1024) |
| `{"cmd":"spi_flash","op":"erase","addr":0,"len":65536}` | `{"addr":0,"len":65536,"ms":152}` |
| `{"cmd":"spi_flash","op":"write","addr":0,"data":"<b64url>"}` | `{"addr":0,"len":768,"verified":true,"ms":9}` |
| `{"cmd":"spi_flash","op":"chip_erase"}` | `{"ms":21500}` |

- `present` is false when the ID reads all 00 or all FF: nothing is answering on those pins.
- `erase` erases every 4 KB sector the range touches (64 KB block erases where a whole block
  is covered), up to 1 MB per command.  The reply gives the range actually erased.
- `write` programs 1..768 bytes on an already-erased range and reads them back
  (`"verify":false` skips the read-back).  Page boundaries are handled.
- `chip_erase` can take minutes on a large part and can outlast the cloud reply timeout; over
  the cloud prefer `erase` in 1 MB steps.

Errors: `write enable did not stick: no flash answering, or it is write-protected`,
`flash stayed busy (WIP never cleared)`, `verify failed at 0x...: not erased, write-protected,
or a bad wire`, `no SPI session: send spi_start first`.  The pod does not clear block-protect
bits; a part that ships protected needs its status register written with `spi_xfer`.

A whole image: `spi_start`, `nrst` assert, `op:"id"`, `erase` the image's range in 1 MB steps,
`write` it in 768-byte chunks, `nrst` release, `spi_stop`.

## Chips without SWD or a bootloader (prog_flash)

### `prog_flash` — flash a chip over its programming pins

Firmware 4.0.4 and later (feature `prog_flash`). The pod runs the chip's own programming protocol on its LA
pins: no programmer, no USB cable to the target. At the DUT's I/O voltage (1.8 or 3.3 V).

| `proto` | Chips | Wiring |
|---|---|---|
| `updi` | AVR tinyAVR 0/1/2, megaAVR 0, AVR DA/DB/DD | UPDI on an LA pin, `data` |
| `pic` | PIC16F1xxx, PIC16F18xxx, PIC18F Q (low-voltage entry) | ICSPCLK on `clk`, ICSPDAT on `data`, MCLR on the pod's reset pin or an LA pin (`reset`) |
| `c2` | Silicon Labs EFM8, C8051F | C2CK on `clk`, C2D on `data` |
| `tpi` | AVR ATtiny4/5/9/10/20/40/102/104 | TPICLK on `clk`, TPIDATA on `data`, RESET on the pod's reset pin or an LA pin (`reset`) |
| `pdi` | AVR XMEGA | PDI_CLK (the chip's RESET pin) on `clk`, PDI_DATA on `data` |
| `sbw` | MSP430 FRAM parts (FR2xx, FR4xx, FR5xxx, FR6xxx) over Spy-Bi-Wire | SBWTCK (the chip's TEST pin) on `clk`, SBWTDIO (its RST/NMI pin) on `data`; the pod's reset pin is not used; gateware v52+ |

`status` lists the protocols the running firmware has in `protos`. A protocol that is listed but
not finished answers `not supported` (the result).

The six protocols run from the pod's W25Q (the `xip_prog` blob, `blob-xip_prog.bin`, made by the
same build as the firmware and installed with the other blobs), like the USB flash protocols: a
job holds that W25Q code for its whole run, so a `usb_flash` cannot start meanwhile (it answers
busy) and the other way round. Without the blob, or with another build's, `start` and `info` are
refused with an error that says to install the blobs (`benchpod install-blobs`).

AVR TPI and XMEGA PDI notes:

- Voltage: the ATtiny4/5/9/10, 20 and 40 can be programmed at 5 V only (their datasheets say
  "Apply 5V", 4.75-5.5 V). The pod's 1.8 and 3.3 V I/O cannot program them: use the board's own 5 V
  with a level shifter. The ATtiny102/104 datasheet contradicts itself (1.8-5.5 V
  in one place, 5 V in another): try it. XMEGA: 3.3 V is fine, 1.8 V when BODLEVEL is below VCC.
- `tpi` fields (the SDK sets them from its device table): `write_words` = words per flash write (1:
  ATtiny4/5/9/10 and 102/104; 2: ATtiny20; 4: ATtiny40), `page_erase` = the chip has a page erase
  (ATtiny102/104). Before firmware 4.0.6 these were bits of `flags` (bits 0-2 and bit 3). `page` must be a multiple of the write size (2, 4 or 8 bytes). The chips erase
  flash only as a whole code section, so `erase: "page"` is one section erase before the first page
  (the whole code section is gone, also outside the written range); with the page-erase flag it
  erases each page it writes. Use `erase: "chip"` when in doubt.
- `pdi`: needs no chip fields. The PDI turns itself off when its clock runs slower than about 10 kHz; the
  pod keeps the clock running while it waits and re-enters programming mode when a pause between
  two steps of a job switched it off. The chip may start its program for a moment in such a pause.
- `sbw` (MSP430 Spy-Bi-Wire, FRAM parts with CPUXv2: FR2xx, FR4xx, FR5xxx, FR6xxx): `clk` is the
  chip's TEST pin (SBWTCK) and `data` its RST/NMI pin (SBWTDIO); the pod's reset pin is not used.
  The I/O voltage must equal the chip's VCC. It needs gateware v52 or newer (the fast SPI link keeps
  the clock-low phase under the chip's 7 us limit); older gateware answers an error. `id` is 3 bytes:
  JTAG ID (0x98 FR2xx/FR4xx, 0x99, 0x91) then the device ID low and high byte (FR2433: `984082`). A
  JTAG-locked chip answers `info` with the JTAG ID only (1 byte); `start` then fails with `locked`
  and `erase: "chip"` (JTAG mailbox mass erase, about 0.7 s) unlocks it. `mem` is `flash` (main FRAM)
  or `config` (information FRAM, signatures): the same access, you pass the address; `addr` and
  `len` must be even and `addr + len` at most 0x100000. `erase: "page"` writes 0xFFFF over the
  range (FRAM needs no erase). `page` is not used (send any value 1..4096). `flags` bit 0 (1): enter
  with RST held low, for a chip that does not answer while its program runs. `baud` is not used.
  Speed: about 4 ms per 16-bit word written and verified, so 16 KB takes about 70 s; poll `status`.
  Flash parts (MSP430F/G series, JTAG ID 0x89) answer `not supported`. At the end TEST is left low.

Stage the image in PSRAM first with `load_bin` and `"psram":true` (as for `esp_flash`), then start.
`pic`, `c2`, `tpi`, `pdi` and `sbw` run on the FPGA's bus-master engine, which gateware v65 and later has
only in the loop and deep images. On the emulation image `start` fails with `BP0058` (load the deep
image, then stage the file) or `BP0059` while I2C, SPI or UART sensors run; `info` switches to the
loop image by itself when no such sensor runs. `updi` runs in every image.
The job runs in the background: `info` and `start` answer at once and `status` reports progress.
Meanwhile captures, uploads, updates and DAP, SPI or I2C sessions answer busy.

```json
{"cmd":"prog_flash","op":"info","proto":"c2","clk":3,"data":4}
{"cmd":"prog_flash","op":"start","proto":"c2","clk":3,"data":4,"mem":"flash","addr":0,"len":8192,
 "page":512,"erase":"chip","expect_id":"0x30","run":true}
{"cmd":"prog_flash","op":"status"}
{"cmd":"prog_flash","op":"abort"}
```

| Field | Meaning |
|---|---|
| `op` | `info` (enter programming mode and read the chip's ID, nothing written), `start`, `status`, `abort` |
| `proto` | `updi`, `pic`, `c2`, `tpi`, `pdi`, `sbw` |
| `clk`, `data` | LA pins (1..14); `updi` takes `data` only; `sbw`: TEST and RST/NMI. Use a `data` channel with a pull-up (below) |
| `reset` | `pic` and `tpi`: `"nrst"` (default, the pod's reset pin) or an LA pin, driven open-drain |
| `mem` | `flash` (default), `eeprom`, `config` (PIC configuration words, AVR fuses, C2 lock byte), `user` (AVR user row, PIC user ID) |
| `addr` | start address in that memory, in bytes (PIC: 2 bytes per word) |
| `len` | bytes of the staged upload to write (`start` only) |
| `page` | the chip's write page or row in bytes (`start` only; the SDK takes it from its device table) |
| `erase` | `chip` (also unlocks a locked chip), `page` (default: only the pages written) or `none` |
| `expect_id` | hex bytes the chip's ID must start with; the pod stops before erasing anything when it does not |
| `baud` | `updi` only: the link rate after entry (default 115200) |
| `cp_addr` | `pic` only: the byte address (as `addr` counts) of the configuration word that holds the code-protect bit, so a protected chip reports `locked`; 0 or absent: no lock check. The bit itself is in `flags` |
| chip fields | Firmware 4.0.6 and later (feature `prog_named`): the chip's protocol options as named fields, set by the SDK from its device table; see below. Unknown values, a field of another protocol and a mix with `flags` are refused |
| `flags` | the same options as one packed integer, as firmware 4.0.5 and older read them; still accepted for one release, not together with a named field |
| `run` | `true` (default): let the chip start its program at the end |

Write one memory region per `start`; the SDK splits a `.hex` or `.elf` file. Every page written is
read back and compared.

Chip fields (firmware 4.0.6 and later; each one replaces the `flags` bit given in brackets):

| `proto` | Field | Meaning |
|---|---|---|
| `updi` | `flash_base` | the chip's flash in the UPDI data space: 0x8000 tinyAVR 0/1/2, 0x4000 megaAVR 0, 0x800000 AVR DA/DB/DD (`flags` was this number); absent: from the chip's SIB |
| `pic` | `cmd_set` | `"6bit"` (default) or `"8bit"` (bit 0) |
| `pic` | `pc` | `"word"` (default) or `"byte"`, the PIC18 Q program counter in bytes (bit 1); needs `"8bit"` |
| `pic` | `ee_erase`, `cp_high`, `q10`, `id_split`, `key_flip` | booleans for bits 2, 3, 4, 5 and 6, described below; `q10` needs `pc` `"byte"` |
| `pic` | `cp_bit` | the code-protect bit number, 0..15 (bits 8..11) |
| `tpi` | `write_words`, `page_erase` | 1, 2 or 4 words per flash write; the chip has a page erase |
| `c2` | `fpdat`, `no_setup` | the FPDAT register address (0 = by device ID); skip the per-device setup writes |

`pic` `flags` (before firmware 4.0.6; bit values in `stm32h563/src/prog_pic.h`):
bit 0 8-bit command set (PIC16F18xxx, PIC18 Q), bit 1 PIC18 Q (byte PC), bit 2 chip erase also
clears the data EEPROM (6-bit set), bit 3 code-protect bit is 1 when protected, bits 8..11 the
code-protect bit number, bit 4 PIC18 Q10 (bulk erase without a region payload, 16-bit config
words, 80 ms erase), bit 5 6-bit chip with separate revision (0x8005) and device ID (0x8006) words
(default: both packed in 0x8006, device ID in `id[0..1]`, revision in `id[2..3]`), bit 6 entry key in
the other command set's order. PIC18 Q user ID is 16-bit words and the Q43/Q84 config is bytes
(Q10: words). Chip erase on PIC18 Q also clears the EEPROM. Bulk erase needs VDD above the chip's
brown-out level (about 2.7 to 2.85 V on most; PIC18 Q10 about 1.9 V): at 1.8 V the erase can be
ignored.

`info` and `start` reply `{"started":true,"op":"start","proto":"c2"}`. `status` (and `abort`) reply:

```json
{"running":false,"op":"start","proto":"c2","phase":"done","done":16,"total":16,"id":"3001",
 "ms":2140,"protos":["updi","pic","c2","tpi","pdi","sbw"],"result":"ok"}
```

`phase` is `enter`, `erase`, `write`, `leave` or `done` (after a failure: the step it failed in);
`done`/`total` count pages. `id` is the chip's ID bytes in hex, in the order the chip sends them.
`result` is `null` while running, then `ok` or: `no answer (wiring, power or I/O voltage)`,
`wrong chip (the ID is not expect_id)`, `locked (erase the chip to unlock it)`, `verify failed`
(with `at_addr`, the first differing address, and `at_read`/`at_expected`, the value read there and
the image's, in hex: a byte, or a word for PIC flash and user ID), `timeout (the chip stayed busy)`, `protocol error (an answer the protocol does not
allow)`, `memory, address, length or page size not valid here`, `could not read the staged image`,
`not supported (this chip, memory or protocol)`, `aborted`.

Data-line pull-up (firmware 4.0.10+, feature `prog_pull_warning`): every protocol reads its data
line while the pod has released it, so the pod holds a pull-up on the `data` channel for the job
(10k; 2.2k for `updi`). Only a channel with a pull-up resistor can: on the digital v3 boards LA1 to LA6
pull up, LA7 and LA8 only pull down and LA9 to LA14 have no resistor ([`la_pins`](#la_pins--report-every-la-pin)
lists each channel's `pull_dirs`); a board whose channels all pull up both ways has no such channel.
On a channel that cannot, the job is not refused (the target may pull the line up itself), but the
`info`/`start` reply and every `status` reply of that job carry two more fields:

```json
{"started":true,"op":"start","proto":"pic","warning":"LA14 has no pull-up resistor on this board: the data line floats when released. Use a channel with a pull-up for data (la_pins shows them) or add a 10k pull-up on the target.","warning_code":"BP0095"}
```

`warning_code` is `BP0095` (`prog_data_no_pull`, informational: it is not an error reply). A channel
that can only pull down says `can only pull down` instead of `has no pull-up resistor`, and a channel
that can pull up but whose pull-up is off (no I/O voltage yet) says `pull-up is not on`. The fields are absent
when the pod holds the pull-up. A floating line makes reads random, so a job that ends with `no answer`
or `protocol error` gets the same text appended to `result` after a semicolon, for example
`no answer (wiring, power or I/O voltage); LA14 has no pull-up resistor on this board: ...`; the start of
`result` is unchanged. Wire `data` to LA1 to LA6, or add a 10k pull-up to the target's supply on the
data line. The pod also logs the warning once per job.

Errors at `info`/`start`: `missing or unknown proto`, `nothing staged: load_bin with "psram":true
first`, `len is more than the staged upload`, `BP0047` (`pod_busy`, also while a job runs), `BP0005`
(the engine is in use by a DAP, SPI or I2C session), `BP0049` (a UART session is open, `updi`),
`BP0031` (a pin conflict), `this pod has no reset pin: wire the chip's reset to an LA pin and pass reset`,
`reset must be another pin than clk and data`.

## ESP32 targets (flash over the UART ROM bootloader)

`esp_flash` writes an image into an ESP32-family target's flash through the chip's own ROM
bootloader, the way `esptool` does, with no USB cable to the target. The ROM-loader protocol runs
from the pod's W25Q (the `xip` blob of the running firmware, see [`xip`](#xip--code-that-runs-from-the-w25q)),
so `start` and `sync` need it: with the `xip` slot empty or from another build they are refused with
BP0083 (install the blobs, `benchpod install-blobs`) and no pin is touched. The job holds that image
until it ends, so while it runs `usb_flash` and `prog_flash` answer busy too. ESP32, ESP32-S2, S3, C2, C3,
C6 and H2; the ESP8266 is refused. Firmware 3.10.7 and later. Wiring, at 3.3 V:

| Target | Pod |
|---|---|
| U0TXD (TXD0) | an LA pin, `rx` |
| U0RXD (RXD0) | an LA pin, `tx` |
| IO0 (IO9 on the C3, C6 and C2) | an LA pin, `boot`, driven open-drain |
| EN | the pod's reset pin (`"en":"nrst"`, the default) or an LA pin, open-drain |
| GND | GND |

Stage the image in PSRAM first with `load_bin` and `"psram":true` (a stream connection, as for
`spi_stream`), then start the flash. It runs in the background: `start` and `sync` answer at once
and `status` reports progress. Meanwhile captures, uploads and updates answer busy.

```json
{"cmd":"esp_flash","op":"start","rx":3,"tx":4,"boot":5,"en":"nrst","offset":65536,"len":524288,
 "baud":460800,"flash_size":4194304,"run":true}
{"cmd":"esp_flash","op":"status"}
```

| Field | Meaning |
|---|---|
| `op` | `start` (write), `sync` (enter the loader and read the chip, flash untouched), `status`, `abort` |
| `rx`, `tx`, `boot` | LA pins (1..14), see the wiring above |
| `en` | `"nrst"` (default) or an LA pin |
| `offset` | flash address, a multiple of 4096 (`start` only, default 0) |
| `len` | bytes of the staged upload to write (`start` only) |
| `baud` | rate after the ROM's CHANGE_BAUDRATE, 9600..2000000 (default 460800; the loader starts at 115200) |
| `flash_size` | the target's flash size in bytes, a power of two (default 4 MB); `offset + len` must fit |
| `run` | `true` (default): reset into the new image at the end; `false`: stay in the loader |

Sequence: boot pin low, EN low 100 ms, EN released, 50 ms, SYNC (retried); the boot pin is
released once the ROM answers. Then CHANGE_BAUDRATE, SPI_ATTACH, SPI_SET_PARAMS, FLASH_BEGIN
(the ROM erases the region, seconds for a large image), the data in 1 KB blocks, the chip's MD5
of the region, FLASH_END. With `run` the pod pulses EN with the boot pin released. Every pin is
released at the end, whatever the result. With firmware 4.0.0+ the pod also holds `rx`
high with its pull-up for the run, where the channel has one (as the UART proxy does, see
[RX pull hold](#uart_proxy_start--transparent-uart-bridge)), and puts back what the channel did
before at the end. Write each region of a multi-file image (bootloader, partition table,
application) with its own `start`, `run` only on the last.

`start` and `sync` reply `{"started":true,"op":"start"}`. `status` (and `abort`) reply:

```json
{"running":false,"op":"start","phase":"done","done":512,"total":512,"chip":"ESP32-S3",
 "magic":"0x00000009","offset":65536,"len":524288,"baud":460800,"resends":0,"ms":21450,
 "md5":"9e107d9d372bb6826bd81d3542a419d6","result":"ok"}
```

`phase` is `enter`, `sync`, `detect`, `baud`, `attach`, `params`, `erase`, `write`, `verify`, `end`,
`reset` or `done` (after a failure: the step it failed in); `done`/`total` count 1 KB blocks. `result` is `null` while running, then `ok`
(the chip's MD5 matched), `unverified` (every block acknowledged, no MD5 came back), or the
failure: `no answer from the ROM loader` (wiring, straps, or the target is not powered),
`FLASH_BEGIN failed`, `a block was not acknowledged`, `MD5 mismatch`, `chip not supported
(ESP8266)`, `aborted`.

Errors at `start`: `nothing staged: load_bin with "psram":true first`, `len is more than the
staged upload`, `BP0047` (`pod_busy`, also while an ESP32 flash runs), `BP0083` (the `xip` blob is
missing or from another build, or a USB flash, a pin programmer or a capture holds the W25Q code
right now: `why` says which), `BP0049` (a UART
session is open), `BP0031` (a pin conflict), `this pod has no reset pin: wire EN to an LA pin and pass en`.

## I2C master

The pod is an I2C master on any two LA pins (firmware with gateware v55 and later): read and write
registers of a chip on the DUT's board, or scan the bus. The pins are open drain, so the bus needs
pull-ups. SWD, SPI and I2C sessions exclude each other: they share one engine in the FPGA. Every
command and reply fits one cloud frame. From gateware v65 that engine is not in the emulation image:
`i2c_start` switches to the loop image first when no I2C, SPI or UART sensor runs, and fails with
`BP0059` while one does ([the emulation image](#the-emulation-image)).

### `i2c_start` — claim two pins as an I2C master

```json
{"cmd":"i2c_start","sda":1,"scl":2,"clock_hz":400000,"pullups":"pod"}
```

| Field | Meaning |
|---|---|
| `sda`, `scl` | LA pins 1..14, different |
| `clock_hz` | 10000..1000000 (Hz), default 100000. 100 kHz runs at 100 kHz, 400 kHz at about 364 kHz, 1 MHz at about 923 kHz: each speed keeps SCL low as long as its I2C mode needs. The pod counts SCL high only once SCL reads high, which lets a target stretch the clock, so the SCL rise time adds to each period: the bus never runs faster than the reply's `hz`, and somewhat slower with slow edges (with the pod's 4.7 kOhm pull-ups on a short cable, 400 kHz measured about 333 kHz and 1 MHz about 774 kHz). Stronger pull-ups bring it closer |
| `pullups` | `pod` (default): both pins need a pod pull-up (LA1..LA14 on digital v4, LA1..LA6 on earlier boards) switched on (`{"cmd":"la_pull","la":1,"pull":"up"}`); they go to the LA bank rail, so they work at 1.8 V and 3.3 V (firmware before `la_pull_1v8`: 3.3 V only). `external`: the board has its own pull-ups |

The pod never switches a pull-up by itself; the error says which command does.
Reply: `{"sda":1,"scl":2,"clock_hz":363636,"pullups":"pod"}` with the rate actually used.

Errors: `BP0017` (the I2C master needs gateware v55), `BP0061` (`i2c_needs_pullups`: switch on
the pull-up, or pass `"pullups":"external"`), `BP0029` (pin 21 is down, so the pod's pull-ups are
off), `LA7 has no pod pull-up on this board...`, `BP0003` (an I2C session is open), `BP0005` (the
engine runs an SWD or SPI session), and the pin codes `BP0031` / `BP0032`.

### `i2c_stop` / `i2c_status`

`{"cmd":"i2c_stop"}` releases both pins. `{"cmd":"i2c_status"}` returns `{"active":false}` or the
session's pins, rate and pull-ups.

### `i2c_xfer` — write, read, or write then read

```json
{"cmd":"i2c_xfer","addr":72,"write":"Dw","read":2}
```

| Field | Meaning |
|---|---|
| `addr` | the 7-bit address, 0..127 |
| `write` | 0..128 bytes, base64url, sent after the address |
| `read` | 0..248 bytes to read; after a write, a repeated START comes first. The last byte is NACKed |

With neither, the pod sends the address alone (a probe). Reply:
`{"addr":72,"ack":true,"rx":"ARc"}`. When a byte is not acknowledged, `ack` is false and `nack_at`
says which: 0 the address, 1..N the Nth written byte, N+1 the address of the read. `rx` is empty
when the device did not answer the read.

Errors: `BP0062` (`i2c_session_not_open`), `BP0063` (`i2c_engine_reset`: a gateware reload
ended the session), `SCL held low: a target stretched the clock for
over 200 ms, or the bus is stuck; the pod released the bus`, `arbitration lost: another master
drove SDA low; the pod released the bus`.

### `i2c_scan` — which addresses answer

`{"cmd":"i2c_scan"}` probes 0x08..0x77 (`from` and `to` change the range) and returns
`{"from":8,"to":119,"found":[72,118]}`.

## Emulated sensors

The pod can **play sensors** for the DUT: I2C, SPI and UART sensors on LA channels, and analog
sensors on the analog outputs. What a sensor does is not built into the firmware: the host sends a
**sensor definition** (the format is documented in the public sensor library,
`embeddedci-com/benchpod-sensors`, `docs/format.md`), the pod compiles it and plays it. The pod
never stores definitions; they are gone after `sensor_stop`, a reboot or a firmware update.

A definition is JSON (clients convert YAML). **Key order matters**: `constants`, `functions`,
`fragments` and `let` refer to earlier entries, and the pod reads them in the order they appear
in the text. A converter must keep the source order of every object.

Up to **4 I2C sensors** (on one bus or on several), **1 SPI sensor**, **1 UART sensor** and **2
analog sensors** (one on the DAC voltage output, one on the 4-20 mA output) run at the same time.
Each one is an **instance** with a name the host picks: 1 to 16 characters of `a-z`, `0-9` and
`_` (usually the definition's `name`; the limit keeps `la_pins` and `sensor_status` inside the
cloud reply cap). At most 8 instances are defined at once.

Feature `sensors` in the [features table](#features-table) (definition format 1). `status` and
the cloud capabilities frame carry `"sensors_digital"` (the emulation image is installed or
running, so I2C, SPI and UART sensors work). Firmware up to 3.10.13 also sent `"sensors_format":1`
and, in the frame, `"sensors":true`. These commands replace the single-sensor `sensor_*`, `sensor_types` and `gps_*` commands
of firmware 3.10.1 and earlier (see [Removed in firmware 3.10.3](#removed-in-firmware-3103)).

Typical flow:

1. `sensor_define` (one or more chunks) for each instance.
2. `sensor_start` with its pins (`la_voltage` first, and pull-ups on I2C lines).
3. `sensor_set` to change readings, `sensor_stimulus` + `sensor_stimulus_start` to play values over
   time, `sensor_fault` to inject a fault.
4. `sensor_stop`.

### The emulation image

I2C, SPI and UART sensors need the **emulation** gateware image (image 2, gateware v54 and
later, W25Q slot `gw2`). The first `sensor_start` of such a sensor loads it when another image is
running (about 2 seconds; the reply says `"image_loaded":true`). Loading it is refused while a
DAC waveform plays (`generate`, `replay` or the control loop): `"loading the emulation image stops
the DAC waveform that is playing: dac_stop it first"`. Without the image installed:
`"the emulation image is not installed (W25Q slot gw2 is empty): install the gateware blobs"`.

While the emulation image runs, the closed DAC loop (`dac_control_loop`, `dac_loop_input`,
`dac_loop_probe`) and deep DAC replay (`load_bin` with `psram`, a deep `replay`) are not
available; they fail with `BP0059` (`fpga_image_sensors_first`, args `feature` and `image`: stop
the sensors, then switch to that image). Captures, the UART
proxy, GPIO, `generate` and shallow `replay` work in every image.

From gateware v65 the emulation image has no bus masters either: SWD (`dap_start`: flashing and
debugging the DUT), JTAG, the [SPI master](#spi-master-flash-an-spi-device), the
[I2C master](#i2c-master) (and the GPIO expanders it drives) and the two-wire pin programmers
(`prog_flash` pic, c2, tpi, pdi and sbw) need the loop or deep image. While I2C, SPI or UART sensors run,
`dap_start`, `spi_start` and `i2c_start` fail with `BP0059` (`feature` `"SWD"`, `"the SPI master"` or
`"the I2C master"`). Flash the DUT first, then start the sensors: that order needs one image swap.
With the emulation image loaded and no such sensor running, those commands switch to the loop
image themselves before they answer (about 0.1 s; 2 to 3 seconds before firmware 4.0.6), so older clients keep working. Up to
gateware v64 every image had the bus masters. The pod does
not swap back by itself: after `sensor_stop` the emulation image stays loaded until
[`fpga_image`](#fpga_image--switch-the-running-gateware-image) switches it, and `fpga_image` to
another image is refused while I2C, SPI or UART sensors run. Analog sensors work in every image
and never load one.

After any reconfiguration (an image reload, `flash-ice40`, the boot-time gateware update) the
running instances are armed again with their values and the register bytes the DUT wrote; when the
emulation image is no longer running, the I2C, SPI and UART instances stop and release their pins.

### `sensor_define` — upload and compile a definition

The JSON is sent base64 encoded (standard or URL alphabet, padding optional) in chunks: `offset` 0
first, then each next chunk at the offset where the previous one ended. The chunk that reaches
`total` compiles it. The cloud command channel takes a command of at most 1280 bytes, counting the
whole command text (`{"cmd":"sensor_define",...}` with every field); `data_b64` itself takes at
most 1240 characters. A chunk of 768 raw bytes (1024 base64 characters) always fits, with room for
the other fields, in a command of at most 1152 bytes, which is what the SDK sends.

```json
{"cmd":"sensor_define","instance":"env","offset":0,"total":3225,"data_b64":"eyJmb3JtYXQi..."}
```

| Field | Type | Required | Description |
|---|---|---|---|
| `instance` | string | yes | Instance name. Defining a running instance stops it first. |
| `offset` | integer | yes | Byte offset of this chunk in the JSON (before base64). |
| `total` | integer | yes | Size of the whole JSON, 1..32768. |
| `data_b64` | string | yes | This chunk, base64. |
| `dry_run` | bool | no | Compile and report, keep nothing (validation). Send it on the last chunk. |

One upload (a definition or a stimulus) is in flight at a time: a chunk at offset 0 starts a new
one and drops the old. An upload idle for 60 s is dropped.

The definition and stimulus compilers run from the pod's W25Q (the `xip_prog` blob, `blob-xip_prog.bin`, made by
the same build as the firmware and installed with the other blobs; see [`xip`](#xip--code-that-runs-from-the-w25q)),
for the time of the compile only. So `sensor_define` and `sensor_stimulus` (and `dry_run`, which compiles too) need two
things, and answers before the upload when it lacks them (on the chunk at offset 0) or after the last
chunk when the situation changed meanwhile: no capture, upload, update or flash may be running
(`BP0048`, `storage_bus_busy`; try again when it ends, the upload is dropped and starts again at
offset 0), and the pod must hold the `xip_prog` image of its firmware (`BP0083`, `xip_unavailable`:
install the blobs with `benchpod install-blobs`). Every emulated sensor is a definition, the library
ones included, so a pod without the blob cannot start one; a running sensor or stimulus, `sensor_set`
and the captures do not need it.

Replies: `{"status":"ok","data":{"instance":"env","received":768}}` for a chunk, and for the last:

```json
{"instance":"env","kind":"i2c","name":"bme280","label":"Bosch BME280...","program_bytes":1648,
 "i2c":{"address":"0x76","alt_addresses":["0x77"]},
 "params":[{"key":"temperature_c","unit":"C","min":-100,"max":150,"default":25}]}
```

SPI definitions report `"spi":{"mode":3}`, UART `"uart":{"baud":9600,"format":"8N1"}`, analog
`"analog":{"output":"voltage","min":0,"max":3.3}`. `params` lists every param unless the reply
would not fit the cloud cap (16 params with long keys); it then ends early and the reply carries
`"params_cut":true` (`sensor_status` lists every value).

Errors:

| Condition | `message` |
|---|---|
| bad instance name | `"instance must be 1..16 characters of a-z, 0-9 and _"` |
| a chunk out of order | `"chunk at offset N, expected M (start again at offset 0)"` |
| `total` out of range | `"total must be 1..32768 bytes"` |
| not base64 / too long | `"data_b64 is not base64"`, `"data_b64 too long: at most 1240 characters per chunk"` |
| the definition does not compile | `"invalid definition: registers[4].s16be: unknown name 'ax' at 17"` (format.md section 10) |
| a capture, upload, update or flash is running | `BP0048` (`storage_bus_busy`): `"busy: a capture, upload or update is using the PSRAM bus; try again when it ends"` (or the words of what holds the bus) |
| the `xip_prog` blob is missing or from another build | `BP0083` (`xip_unavailable`): `"... sensor_define and sensor_stimulus need the xip_prog blob, which is missing or from another build: install the blobs (benchpod install-blobs)"` |
| the heap is short | `"out of memory: compiling needs N bytes, M free"` |
| 8 instances defined | `"8 instances are defined already: sensor_stop one first"` |

Memory: the upload, the compiler's scratch (about 28 KB) and the program live on the heap only
while they are needed (the compiler's code, about 37 KB, is in the `xip_prog` image and takes the
pod's shared sample buffer for the compile, which is why a running capture refuses it); a running instance holds its program (up to 8 KB, typically 1.5 to 3 KB),
about 4.5 KB of state, a 256-byte register image (I2C/SPI) or 2.5 KB of UART buffers.

### `sensor_start` — start an instance

```json
{"cmd":"sensor_start","instance":"env","address":"0x77","pins":{"sda":2,"scl":1,"drdy":7},
 "values":{"humidity_pct":40}}
```

| Field | Type | Required | Description |
|---|---|---|---|
| `instance` | string | yes | A defined instance. |
| `pins` | object | yes | I2C `sda`, `scl`, optional `drdy`; SPI `sclk`, `mosi`, `miso`, `cs`; UART `tx` (pod to DUT) and optional `rx` (DUT to pod); analog `output`: `"dac"` or `"current"`. Values are LA channels: `3` or `"LA3"`. The pod does not know wiring names: clients resolve them (the SDK and MCP take wiring names and send channels). |
| `address` | string | no | I2C: the definition's `address` or one of its `alt_addresses` (`"0x77"` or `119`). |
| `baud` | integer | no | UART: overrides the definition's baud rate (300..3000000). |
| `values` | object | no | Initial param values (otherwise the defaults), checked like `sensor_set`. |

Reply:

```json
{"instance":"env","slot":"i2c0","image":"emulation","image_loaded":true,"address":"0x77",
 "unavailable":["dac_control_loop","deep_replay"]}
```

`slot` is the gateware block the instance uses: `i2c0`..`i2c3`, `spi0`, `uart0`, `analog0` (the DAC
voltage output) or `analog1` (the 4-20 mA output). UART replies add `"baud"`. `unavailable` is
there while the emulation image runs.

Pins are claimed as LA functions with the instance as owner (`la_pins` shows
`"function":"i2c_sda","owner":"sensor:env"`, see
[LA pin ownership](#la-pin-ownership-functions-and-conflicts)). Several I2C instances may share
`sda`/`scl` when they use the same pair and different addresses. A pin conflict is refused as for
every LA owner.

What the gateware supports, and the limits that follow:

- **I2C**: 8- or 16-bit register addresses (`i2c.page` is the 256-aligned window), 16-bit word
  registers (`i2c.register_bytes: 2`: up to 128 registers, pointer bit 7 ignored, so `p` and
  `p + 0x80` are one register), 16-bit commands in any high byte (`register_address_bits: 16`
  without `page`: the pod lays out every answer, and the bytes a set command writes
  (`write_bytes`), plus one byte per high command byte, in the 256-byte image; a command the
  definition does not list reads whatever its high byte's layout points at), the conversion
  handshake (`trigger`, `busy`, `while_busy` flag, nack or stretch), commanded sensors, the FIFO
  register, `writable: false` bytes (the DUT's writes are counted but not stored), data ready on
  `drdy`. A target has 4 conversion times of at most 65535 us: a longer `time_us` / `busy_us` is
  cut to 65.535 ms, and a definition with more than 4 distinct times uses the longest set one for
  the rest. The pointer always auto-increments and wraps at the end of the window.
- **SPI**: modes 0..3, read and increment bits, address mask, 0..3 dummy bytes, the FIFO register
  and `writable: false`. The SPI target has no conversion handshake and no data-ready pin
  (`"drdy"` is refused: `"the emulated SPI target has no data-ready pin"`); SCK up to about 2 MHz.
- **UART**: 8N1 only (`"the emulated UART is 8N1 only (the definition asks for 7E1)"`); messages
  go out at their times, requests are matched byte by byte and answered after `delay_ms`.
- **FIFO**: one instance with a `fifo` runs at a time (the gateware has one 2047-byte FIFO); frames
  are pushed at `rate_hz` while `enabled`, up to `depth` frames. When it is full new frames are
  dropped (`overflow: drop_oldest` behaves like `drop_newest`: the gateware cannot drop the oldest
  frame). `fifo_level` in a register reads the frames waiting.
- **Data ready**: `on: conversion` asserts in the gateware at the end of each conversion;
  `on: sample` with each FIFO frame and each stimulus step; `on: rate` at `rate_hz`. While the
  definition's `enabled` condition is false the pin keeps its inactive level and never asserts (a
  held level is released). All targets share one pulse width: the last started instance's
  `pulse_us` (1..255).
- **Analog**: one instance per output. The DAC instance picks the smallest output path that covers
  its `range.max` (3v3, 5v, 12v); the current instance drives the 4-20 mA output. `excitation: adc`
  is refused for now (`"excitation: adc is not supported by the pod yet"`). An analog start is
  refused while a DAC waveform plays, and while an analog sensor plays an output, the commands that
  drive it (`generate`, `replay`, `load`, `load_bin`, `measure`, `dac_set`, `dac_out`,
  `dac_control_loop`, and `current_out`) are refused with `BP0065` (`output_used_by_sensor`, args
  `output` `dac` or `current` and `instance`). On a board where the
  4-20 mA output shares the DAC (no quad DAC), both outputs count as the DAC. `dac_stop` stops the
  analog instances on the DAC too (they stay defined).

Errors include `BP0055` (`sensor_instance_unknown`), `"env is running: sensor_stop it first"`,
`"an I2C sensor needs pins sda and scl"`, `"address 0x76 is not one of this sensor's addresses"`,
`"address 0x76 is used by sensor:env on this bus"`, `"all 4 I2C sensor slots are in use:
sensor_stop one first"`, `"the sensor FIFO is used by sensor:imu (one FIFO sensor at a time)"`,
`BP0001` (`la_voltage_not_set`), `BP0017` (I2C, SPI and UART sensors need gateware v54) and the
pin codes (`BP0031` and on).

### `sensor_set` — change readings

```json
{"cmd":"sensor_set","instance":"env","values":{"temperature_c":31.5,"humidity_pct":60}}
```

Every value is checked before any is applied: a value outside the param's range is refused with
its range (`"humidity_pct must be 0..100 %"`), an unknown key with `"env has no param 'x'"`.
Reply: `{"instance":"env","values":{"temperature_c":31.5,"humidity_pct":60}}` (the values as sent).
One param can also be given as `"param"` and `"value"`:
`{"cmd":"sensor_set","instance":"env","param":"humidity_pct","value":60}` (a sequence's `bp.sensor.set`).
The DUT sees the new reading on its next read (I2C/SPI) or next message (UART); an analog output
moves on the next poll.

### `sensor_stimulus` — upload a stimulus

Same chunking as `sensor_define`, without `instance` (a stimulus may drive several instances; its
signals use `instance.param`, or `param` when only one instance runs). One stimulus is loaded at a
time; a new one replaces it. The last chunk's reply:
`{"program_bytes":412,"signals":["env.temperature_c"],"faults":2,"duration_s":95,"repeat":false}`.

```json
{"cmd":"sensor_stimulus","offset":0,"total":812,"data_b64":"..."}
{"cmd":"sensor_stimulus_start"}
{"cmd":"sensor_stimulus_start","at_s":30}
{"cmd":"sensor_stimulus_stop"}
```

`sensor_stimulus_start` checks that every signal and fault names a running instance and one of its
params (`"signal env.temp: env has no such param"`), then starts at t = 0 or `at_s`. Values are
applied `rate_hz` times a second (default 50, at most 100), clamped to the param ranges. It ends
after its last segment (signals hold their last value) unless it has `repeat: true`. Replies:
`{"running":true}` and `{"running":false}`; stopping switches its faults off. Stopping or
redefining an instance a running stimulus drives stops the stimulus.

### `sensor_fault` — inject a fault now

```json
{"cmd":"sensor_fault","instance":"env","type":"no_response","duration_s":2}
{"cmd":"sensor_fault","instance":"env","type":"corrupt","at":"0xFA","mask":"0x01"}
{"cmd":"sensor_fault_clear","instance":"env"}
```

Types and fields as in the format's faults section: `type`, `duration_s`, `param`, `value`, `at`,
`mask`, `rate_hz`; `at` and `mask` take integers or hex strings. Without `duration_s` a fault lasts
until `sensor_fault_clear`; `bus_stuck` needs a `duration_s` of at most 1 s. At most 4 faults are
on per instance. Reply: `{"instance":"env","fault":"no_response"}`; `sensor_fault_clear` replies
`{"instance":"env","faults":[]}` and also clears the faults a stimulus switched on.

| Type | What the pod does |
|---|---|
| `no_response` | I2C: the address is not acknowledged; SPI: MISO stays released; UART: no messages and no answers |
| `bus_stuck` | I2C: SDA held low (the gateware), released after `duration_s` |
| `stuck`, `offset`, `gain`, `corrupt`, `open`, `short` | in the engine: the next image, message or output carries it |
| `garbage` | UART: random bytes at `rate_hz` (default 100) instead of the messages |
| `drop` | UART: each message dropped with probability `value` |
| `baud_error` | UART: UART2 runs `value` percent off the baud rate |

A fault that does not apply to the kind is refused: `"fault bus_stuck does not apply to a uart
sensor"`.

### `sensor_stop`

`{"cmd":"sensor_stop","instance":"env"}` or `{"cmd":"sensor_stop","all":true}`. Releases the pins
and forgets the definition. Reply: `{"stopped":["env"]}` (every name for `all`). The emulation
image stays loaded.

### `sensor_status`

```json
{"image":"emulation","stimulus":{"loaded":true,"running":true,"t_s":12.4},
 "instances":[{"instance":"env","kind":"i2c","name":"bme280","slot":"i2c0","running":true,
   "address":"0x76","pins":{"sda":2,"scl":1},
   "values":{"temperature_c":25,"pressure_pa":101325,"humidity_pct":40},
   "faults":[{"type":"no_response","left_s":1.25}],
   "bus":{"writes":14,"transfers":null,"log_lost":0,"last_write":{"at":"0xF4","value":"0x27"}}}]}
```

`{"cmd":"sensor_status","instance":"env"}` reports one instance. Every reply fits the cloud reply
cap (1792 bytes): when the next instance would not fit, the list ends there and the reply carries
`"next":N`; ask again with `"first":N` for the rest. Six typical instances fit one reply; six with
16 long-named params each take two or three.

Per instance: `slot` as in `sensor_start` (empty when not running); `pins`; `values` (the params
as set); `faults`, a list of objects with `type`, the fields it was given (`param`, `value`, `at`,
`mask`, `rate_hz`), `"stimulus":true` when a stimulus switched it on, and `left_s` (null: until
cleared). I2C/SPI `bus`: `writes` (the DUT's data bytes), `transfers` (always `null`: the v54
gateware counts written bytes, not transfers), `log_lost` (writes that happened while more than 32
were pending, so the rules saw them only as "something was written"; the pod then reads the DUT's
registers back, for an SPI sensor once chip select stays high for about 0.1 ms), `last_write`, `drdy` (asserts
the firmware sent), `fifo_frames` and `fifo_drops`. The pod can be busy for a while, for example
during a long capture. With gateware v79 an SPI sensor notices any number of writes in that time and
`writes` is exact up to 767 of them, a lower limit above that; older gateware can miss them
when there were 256 or more. UART `bus`: `sent_bytes`, `received_bytes`,
`messages`, `answers`, `overruns` (a message or answer due while the last one was still going out:
the baud rate is too low for the rate and the messages), `dropped` (the `drop` fault), `late`
(epochs skipped because the pod was busy when they fell due, for example during a long capture:
the pod sends the newest one, as a busy receiver would). Analog instances report `output` (the value last driven, V or mA).

### `sensor_regs` — read an I2C/SPI image

`{"cmd":"sensor_regs","instance":"env","start":"0xF7","len":8}` returns the bytes the DUT reads now
(its own writes included) in **one reply** (not the chunked uint8 array of firmware 3.10 and
earlier: at most 256 bytes fit, and a single reply works over the cloud command channel):
`{"instance":"env","start":"0xF7","len":8,"data_b64":"gAAAgAAAgAA="}` (standard base64). `start`
0..255, `len` 1..256 (default the whole image).

### `sensor_la` — raw I2C bus capture

`{"cmd":"sensor_la","instance":"env","samples":1024,"sample_rate_hz":500000}` captures the two bus
pins of a running **I2C** instance. By default it **waits for the DUT's next transaction**: the
capture starts on the first SDA fall (on an idle bus that is a START) and keeps 1/8 of the samples
from before it, so the START itself is in the window. A DUT that reads its sensor every 200 ms is
then always caught, where a capture at once mostly missed it.

| Field | Type | Required | Default | Description |
|---|---|---|---|---|
| `instance` | string | yes | | A running I2C instance. |
| `samples` | integer | no | 256 | Packed bytes to return, 1..4096 (4 samples per byte). |
| `sample_rate_hz` | number (Hz) | no | the highest rate | Sample rate. |
| `trigger` | string | no | `"start"` | `"start"`: wait for the bus's next START, as above. `"none"`: capture at once (the behavior of firmware 3.10.3 and earlier). |
| `timeout_ms` | integer | no | 2000 | How long `"start"` waits, 1..600000. |

While it waits the emulation keeps running (the DUT's reads and writes are answered as usual) and
the pod answers other commands; the ones that need the capture engine or its buffer (other captures, `sensor_regs`, `load`) answer `BP0047` (`pod_busy`). When nothing happens on
the bus in time the reply is `BP0039` (`sensor_trigger_timeout`, args `la`, `instance`,
`timeout_ms`), the sensor form of the other captures' `BP0038`.

The data comes back chunked like the other sample arrays (a stream connection: not over the cloud
command channel), one byte per four samples, oldest first in the high bits: bit7 SCL(s0), bit6
SDA(s0), bit5 SCL(s1) ... bit0 SDA(s3), the format of the earlier single-sensor `sensor_la`. The
first chunk carries `"la_sample_rate_hz"` (the rate the capture ran at) and, with `"start"`, the last chunk
carries `"trigger":{"la":2,"edge":"falling","fired":true}`. When the START came sooner after the
request than the pre-trigger part covers, the samples before the capture began repeat the level
the bus had then. The features table has `sensor_la_trigger` for firmware that takes `trigger` and
`timeout_ms`; older firmware ignores both fields and captures at once.

SPI and UART instances are refused
(`"sensor_la captures I2C sensors only; use la_capture for the pins of acc"`): capture their pins
with [`la_capture`](#la_capture--deep-raw-logic-analyzer-capture).

### Removed in firmware 3.10.3

User-defined sensors replaced the built-in single-sensor commands. Firmware 3.10.1 and earlier still
have them (their documentation is `docs/API.md` at the `v3.10.1` tag).

| Removed | Replaced by |
|---|---|
| `sensor_start` with `type`, `addr`, `sda`, `scl` (one built-in model: `bmp280`, `bme280`, `sht4x`, `mpu6050`) | [`sensor_define`](#sensor_define--upload-and-compile-a-definition) with the model's definition from the sensor library, then [`sensor_start`](#sensor_start--start-an-instance) with `instance`, `address` and `pins` |
| `sensor_set` without `instance` | `sensor_set` with `instance` |
| `sensor_stop` without `instance` | `sensor_stop` with `instance` |
| `sensor_status` (the one sensor and its bus counters) | `sensor_status` (every instance) |
| `sensor_regs` without `instance` (a chunked uint8 array) | `sensor_regs` with `instance` (one reply, `data_b64`) |
| `sensor_la` without `instance` | `sensor_la` with `instance` |
| `sensor_types` | the sensor library (`embeddedci-com/benchpod-sensors`): each definition lists its values and ranges |
| `gps_start`, `gps_set`, `gps_stop`, `gps_status` | the library's `gps_nmea` definition with `sensor_define`, `sensor_start` (a UART instance), `sensor_set` (the fix), `sensor_stop` and `sensor_status` |
| capability `i2c_sensor` | `sensors` |
| capability `sensor_types` | `sensors` (and `sensors_format`) |
| capability `gps` | `sensors` with `sensors_digital` (UART sensors need the emulation image) |

## Timed sequences

A sequence is a short Python function the pod compiles and then runs on its own clock, so the gaps
between commands are set by the pod and not by the network. Steps run in order; `sleep(...)` and
`at(...)` set when the next one starts. The SDKs wrap this (`@on_pod`); the commands below are what
they send.

```python
def boot(bp, hold=5 * ms):
    with setup():                       # not timed
        bp.power_on("3v3")
    try:                                # the timed body: time 0 is its first step
        bp.gpio("BOOT0").high()
        sleep(hold)
        v = bp.adc_read("ext")
        check(v > 3.0, "rail low")
        return v
    finally:                            # always runs, also after a failure or an abort
        bp.power_off("3v3")
```

Supported: calls on `bp` (the list below), `sleep(seconds)`, `at(seconds)`, `check(condition, "message")`,
`fail("message")`, `name = expression` (numbers, text, bytes, lists of numbers, `+ - * / // % **`,
comparisons, `and or not`, `abs min max round`, the units `s ms us ns V mV A mA uA Hz kHz MHz`),
`return`, `pass`, a docstring, the layout `with setup():` (or `with prepare():`, the same) then `try:` / `finally:`, control flow
(`if`, `for`, `while` inside `with deadline(...)`, `break`, `continue`, bit operators `& | ^ ~ << >>`:
[Control flow](#control-flow)), calls of other functions of the source ([Calling
functions](#calling-functions)), and `print(...)` / `log(...)` ([Printing](#printing)). Python the pod does not run yet (imports, classes, a `def` inside a
function) is refused with `BP0099` (`seq_not_supported_yet`); a typo, and forms that are not part of the
language here (a conditional expression, `x %= 2`), get `BP0097` (`seq_compile_error`). Both name the line and
give a fix.

Also as in Python (firmware 4.1.3 and later, feature `sequence_words`; the SDK rewrites them for older firmware):
- `n += 1`, `-=`, `*=`, `/=` on a name that has a value: `n = n + (1)`, also inside a loop or a branch.
- Chained comparisons: `3.2 < v < 3.4` is `3.2 < v and v < 3.4`. Each operand in the middle is compiled twice,
  so it must be a name, a number or an attribute, without a call or brackets (`1 < abs(v) < 3` is refused:
  assign `abs(v)` to a name first). Both comparisons are evaluated.
- `assert condition, "message"` is `check(condition, "message")`; without a message the condition's text is the
  message (`assert v > 3.0` fails with "v > 3.0"). Not in `safe_state()` or a fault set.
- `v.voltage` and `v.value` of a number (the result of `bp.adc_read`, which is the number itself in a sequence)
  are the number.
- `with task(cancel_at_end=True):` is `join=False`, `cancel_at_end=False` is `join=True`.

Messages call the untimed part `prepare()`.

An `if` or `elif` condition that is a chain of `and` (`if ready and bp.gpio(5).read():`, no `or` outside
brackets) stops at the first part that is false, as in Python: the parts after it, their reads included, do
not run, and they may divide by a value that the part before tests (`if n != 0 and 10 / n > 1:`).

Anywhere else (`while`, `check`, an assignment, a condition with `or`), `and` and `or` give `True` or `False`
(1 or 0) and both sides are evaluated, also when the left side already decides. Where Python would give one of
the operands instead (`d or 5 * ms` is `5 * ms` when `d` is 0), the expression is refused with `BP0099`: use
`and` and `or` as conditions (`if`, `while`, `check`, `not`) or between comparisons (`v > 1 and v < 3`), and
pick a value with an `if` statement. There, a division or modulo on the right of `and` or `or` by a value that
can be 0 is refused too (`check(n != 0 and 10 / n > 1, ...)` would fail when `n` is 0): test the divisor in an
`if` first. So are a bit operator, a shift, `~` and a power that is not a whole number on the right side when
they use a value read during the run (`v > 1 and (v & 1) == 0`: `v` may not be whole). A read on the right
side of such an `and` or `or` always runs: write the condition as an `if` with `and` when it should not.

Text cannot hold a 0 byte (`"\0"`, `"\x00"`): use bytes (`b"a\0b"`). A list of numbers (`[x, 1]`) may use
names whose values are known before the run.

The compiler runs on the pod, on a fixed stack, so a sequence has limits: 16 KB of source, 512 steps, 16
parameters, 40 names, 64 assignments and reads, text up to 500 bytes, names up to 31 characters, numbers
up to 46 characters, 12 `elif` arms, loops and deadlines 4 deep each, at most 5 blocks (`if`, `for`,
`while`, `with deadline`) and function calls inside each other, 8 functions in one source (calls 3 deep), and
expressions about 8 brackets deep (signs, `not`, calls and operators waiting for their right side count too), and a value
computed from at most 8 assignments in a chain (`b = a + 1`, `c = b + 1`, ...: a 9th is refused with `BP0099`
`seq_not_supported_yet`). Past a limit the compile answers `BP0097`, or `BP0104`
for steps and size.

### `sequence` — compile, run, read

Tier T1. One command with an `op`:

| `op` | Fields | Reply |
|------|--------|-------|
| `compile` | `offset`, `total`, `data_b64` (up to 1240 characters per chunk, standard or URL base64; the whole line stays within 1279 bytes, so with the other fields about 1150 characters fit: the SDK sends 768 raw bytes, 1024 characters), `line_offset`, `dry_run` | `received`, and on the last chunk `compiled`, `prog_bytes`, `steps`, `params` (`name`, `required`), `prog_hash` (16 hex digits: the built-in table's hash and a CRC-32 of the program) |
| `run` | `prog_hash` (optional: the program the client compiled; another one loaded meanwhile answers `BP0106` `seq_no_program`, compile again), `args` (object), `wiring` (object: name to `"LA5"` or `"3v3"`), `timeout_s` (seconds, default 60, more than 0 and up to 600; another value is refused), `async`, the timing options `trigger_out`, `mark_steps`, `require`, `allow_overlap` ([Timing levels](#timing-levels)), `capture` ([Capture during a run](#capture-during-a-run)), `start_on`, `start_timeout_ms` ([Waiting for an edge](#waiting-for-an-edge)), and `link_timeout_ms`, `max_misses`, `miss_ignore`, `safe_state_on` ([Safety](#safety-safe-state-monitors-link-loss)) | sync: `run_id`, `status`, and the first slice of the result (`total`, `offset`, `data`); async: `started`, `run_id`, `status:"running"` |
| `status` | `run_id` | `program`, `running` (a run is live, sync or async), `done` (the last run ended: its result can be read), `run_id`, `steps`, `step`, `status` (`running` while live), `elapsed_us` (the ended run's time; 0 while it runs) |
| `result` | `run_id`, `offset` | `run_id`, `status`, `total`, `offset`, `data`: a slice of the result JSON text; `offset` and `total` are bytes of that text |
| `abort` | `run_id` (optional: when it is not the live run's, nothing stops and `aborted` is `false`) | `aborted`: the body stops, `safe_state` runs (when the program has one), then `finally` |

The source is at most 16 KB. A bytes value in `args` is sent as `{"b64": "..."}`. Reported line numbers
include `line_offset`, so they match the file the sequence came from.

`compile` runs the compiler from the `xip_seq` blob (see the blob list); without it
the pod answers `BP0108` (`seq_blob_missing`). While another client's capture, upload or output holds the pod's
storage bus or sample memory, `compile`, `run` and the timeline ops answer `BP0048` (`storage_bus_busy`, with
`what`): try again when it ends. `run` checks every step against the same gates a single
command would meet (tier, leases, board, DAC limits, sensor conflicts) **before anything moves**; a
refusal names the step and its line and nothing ran. Each step then runs through the command's normal
handler as the connection that started the run. While an `async` run is active every other command except
`sequence`, `status` and `ping` answers `BP0105` (`seq_running`), and so does a timeline's; SCPI lines that
set something get an execution error then (queries answer), and USB console commands other than `help`,
`status`, `ping`, `identity`, `uid`, `wifi-show`, `lan-clients` and `log` are refused. During any run (sync too) the pod
answers `ping`, and a `sequence` `status` or `abort`, from other connections between the steps (an async run
from its own connection too). If the connection that started an async
run closes, the run aborts and `finally` runs.

The result:

```json
{"ok":true,"run_id":7,"status":"done","t0_clock":"tim5","value":3.71,
 "steps":[{"i":0,"line":5,"cmd":"gpio","sec":"body","planned_us":0,"issued_us":3,"end_us":40,"late_us":3,"ok":true,"unsplit":true}],
 "faults":[],"checks":[{"line":7,"ok":true,"message":"rail low"}]}
```

`status` is `done`, `failed` or `aborted`. Times are microseconds since the start of the step's section
(the body, or `finally`); setup steps have none. A fault in setup skips the body but still runs `finally` (setup may have changed state); a fault in
the body stops it and runs `finally`. `late_us` is how late a step started after its planned time. A read's step
carries `data`: `{"value":...}` for a read bound to a variable, and the command's own `data` object
for a call that returns a reply (`bp.power_status()`, each pass of a loop its own; at most 2 KB of them a run).

Errors: `BP0097` (`seq_compile_error`, with `line`, `col`, `message`, `fix`), `BP0098`
(`seq_unknown_builtin`), `BP0099` (`seq_not_supported_yet`), `BP0100` (`seq_bad_argument`, with `step` and
`line`; from the compile, its `fix` names the closest argument to a misspelled keyword, else the command's arguments in
order), `BP0101` (`seq_step_not_timed`), `BP0102` (`seq_time_backwards`), `BP0103` (`seq_too_long`),
`BP0104` (`seq_too_many_steps`, with `line`, `detail`, `fix`), `BP0105` (`seq_running`), `BP0106` (`seq_no_program`), `BP0107`
(`seq_table_mismatch`), `BP0108` (`seq_blob_missing`), `BP0109` (`seq_result_gone`), `BP0110`
(`seq_schedule_conflict`, with `step`, `line`, `other`, `resource`), `BP0111` (`seq_level_not_met`, with
`step`, `line`, `level`, `required`, `detail`), `BP0112` (`seq_capture_unavailable`, with `reason`, `detail`,
`fix`), `BP0113` (`seq_wait_unavailable`, with `step`, `line`, `reason`, `detail`, `fix`), `BP0115`
(`seq_monitor_unavailable`, with `step`, `line`, `reason`, `detail`, `fix`). When a step would be refused by its own command, `BP0100` carries
that refusal's code in `gate_code` (for example `BP0031` for a pin in use).

### Timing levels

Each step of the timed body runs at one of three levels:

| Level | What runs at the deadline | Start within |
|-------|---------------------------|--------------|
| `hard` | nothing on the CPU: a timer edge applies the FPGA frames armed before it ([Hard timing](#hard-timing), gateware 70 and later) | one FPGA clock (41.7 ns), checked on the FPGA's timestamp |
| `bounded` | only the FPGA write the pod built for the step before the run, with interrupts masked | 2 us of its planned time |
| `best_effort` | the step's whole command, as a single command would run | the command's own time (tens of us to ms) |

A step runs `bounded` when its command is split (the table below) and the pod knows the state of its pin
before the run: a pin that an earlier best-effort step changes (a `pull`, `la_dir`, a bus start or stop, the
I/O voltage) makes later steps on it best effort. `setup()` and `finally` steps are always best effort.

| Command | Bounded when | Resource |
|---------|--------------|----------|
| `gpio` (`high`, `low`, `set`, `open_drain`, `input`, `release`) | one pin; in 5 V mode, the step does not change that pin's pull-up | `fpga` |
| `la_step` (`gpio.pulse`, `la_step`) | no step train started before the run is still running | `stepper` (and `fpga` for its write) |
| `trigger_out` | always (it is refused otherwise) | `stepper` for a pulse, `fpga` for a level |
| `dac_output` (`dac_out`) with a level | analog module v3r2 or later (DAC8554, gateware with `DAC_CTRL`); the path is already routed (an earlier `dac_output` or the state before the run, with no other analog command in between); no DAC waveform plays | `fpga` |
| `power_on`, `power_off` (`target_power`) | the `5v` or `external` supply, no delay, and no delayed power change pending (before the run or earlier in it) | `power_i2c` |
| `can.write` (`can_write`) | at most 32 data bytes | `can1` |
| `spi.xfer` (`spi_xfer`) | at most 12 bytes; CS not held by an earlier transfer (`cs:"hold"` before the run); an SPI session open (before the run, or `spi.start` earlier in the program) | `bus` |
| `i2c.write` (`i2c_xfer` without `read`) | 1 to 6 bytes; an I2C session open (before the run, or `i2c.start` earlier in the program) | `bus` |
| `adc_read` | no `range`; the source has been routed for 20 ms: before the run (an earlier `adc_read` of the same source, for example) or by an earlier step (`dac_output("cal1")` for `cal1`; a level change on the same route is no route change), with no other analog command in between. A route set in `setup()` counts from t0 | `adc` |
| `sensor.fault` (`sensor_fault`) with `no_response` or `bus_stuck`, `sensor.fault_clear` | an I2C or SPI sensor emulation running before the run (`bus_stuck`: I2C only); no other fault on it (or one with a duration); no stimulus switching its faults; no other sensor step or `fpga_image` earlier in the program, and no earlier fault with a duration on that sensor | `fpga` |

The write is the same bytes the command writes: one frame per pin, about 8.4 us per pin at the FPGA link's
3.906 MHz (about 14.5 us for a step train's frame, about 12.5 us for a DAC level). A `dac_output` level is one `DAC_CTRL`
frame; the relay writes the command repeats on a path that is already routed change nothing and are left
out. A `dac_output` without a level (it only routes, over I2C) runs best effort, and so does the first level
on a path that is not routed yet: route it with an earlier `dac_output(path)`. The pod starts the write early by that latency (`effect_us` is
when the change reaches the pin) and masks interrupts for the write plus a 5 us guard; one masked window is at
most 60 us.

A bounded power step is one I2C write to the power expander (the same register value the command writes, which
the pod reads once before the run and follows through the program). Only its start is masked (about 1 us): the
pod sets the start condition at its time and feeds the remaining bytes with interrupts on, so the eFuse's
enable pin changes when the last byte is acknowledged, about 0.28 ms after the start at 100 kHz. The pod starts
it that much early, so `effect_us` is the planned time. `end_us` is when the transfer ended. Power steps on
`power_i2c` need 0.6 ms between them (chained steps move that far); a best-effort power step on `5v` or
`external` counts too. A NACK or a bus error fails the step (category `fault`) and records nothing. The
`3v3` and `1v8` supplies (J1) run best effort, and switching the second one on while the first is on fails
the step with `BP0122` unless the active wiring profile enables both. The power-change notification goes out right after the run
instead of with the write.

A bounded `can.write` puts the frame into the CAN controller's transmit FIFO at its time, with interrupts
masked (about 7 us with the guard). What the request means is decided then, as the command decides it: FD by
default on an FD bus, and the same refusals (CAN not started, bus off, a full transmit FIFO, more than 8 bytes
on a classic bus) fail the step with a `fault`. `effect_us` is when the frame was queued plus the idle-bus start
at 500 kbit/s (4 us); on a busy bus the frame waits for arbitration, and the real start of frame is not
reported. Frames back to back queue in the FIFO; the schedule does not space them.

A bounded `adc_read` takes the same 16-sample burst as the command, with the capture command timed: just
before the window the pod arms the capture (the PSRAM bus handed to the FPGA, interrupts on), the window holds
the capture command (about 28 us masked with the guard), and the first conversion follows one sample period
later (`effect_us`). The burst takes 40 us at 400 kS/s; the pod reads it back and scales it after the window,
outside any later window, before the next check that could use it, so `check` and `return` see the same value
as with the command. The command's 20 ms settle after routing is skipped: the source is already routed and
settled, which is why the step needs that. A burst that is not settled fails the step with the command's
message. Reads on `adc` need 0.2 ms between them.

A bounded sensor fault is the one write the command makes to the emulation gateware: its `I2C_CONFIG` (or
`SPIT_CONFIG` for SPI) frame with the mute and bus-stuck flags, from the sensor's faults, which the pod reads
once before the run and follows through the program (about 24 us masked with the guard). `effect_us` is when
the sensor stops (or starts again) answering. After the window the pod records the fault as the command
does, without writing the frame again; `sensor_status` lists it. A duration ends at the sensor manager's next
poll, as with the command: in a run without `async` that is after the run, so end a fault at a planned time
with `sensor.fault_clear`. `bus_stuck` needs a duration of at most 1 s, as the command does (refused before
the run). The other faults (`stuck`, `offset`, `gain`, `corrupt`, the UART and analog ones) change the
values the sensor serves at the manager's next update, not at a write: best effort.

A bounded `spi.xfer` or `i2c.write` writes the same frames to the FPGA's bus engine as the command, the
first ones in the window: for SPI the chip select assert (`effect_us` is when CS falls) and the frame with
the bytes that starts the clock (SCK starts about 2 us per byte plus 7 us after CS falls), for I2C the frame
with the tokens (`effect_us` is the START condition: the engine takes the START token, the frame's 4th byte,
while the rest still comes, and SDA falls two half bits of the bus clock later, 10 us at 100 kHz; the same
when the step runs hard). The transfer then runs
on its own; after it, outside the windows, the pod does the rest of the command: waits for the engine, reads
the reply back, releases CS, and on an I2C failure recovers the bus, with the command's errors failing the
step. A NACK is no error, as with the command. Steps on `bus` need the transfer's time between them (from the
session's clock); chained steps move that far. After the write, outside the window, the pod records what the command would have recorded (pin
ownership, levels, the step train), so a later command sees the same state as after the command itself.

Steps with nothing between them (no `sleep` or `at`) chain: such a step runs as soon as the previous step on
its resource is done (the previous write's end, or the end of a step train, plus the 5 us guard and 2.5 us
for the pod to get from one step to the next). It
stays bounded relative to that moved time; the result marks it `"chained":true` with the moved `planned_us`,
and every later step moves with it until the next `at`. So `gpio("STROBE").high()` directly followed by
`gpio("STROBE").low()` gives a strobe about 14.5 us wide.

Before anything moves, the pod checks the schedule. Only a gap the program asks for (a `sleep` or `at`) that is
shorter than the resource needs is a conflict (the minimum is the chained spacing): two bounded writes closer
than the first one's write plus 7.5 us, or a step train that starts while another still runs, are refused with `BP0110`
(`seq_schedule_conflict`), naming both steps and the resource (step `-1` is the `trigger_out` pulse).
`allow_overlap: true` runs them anyway and marks the later step with `conflict_with`; a write over 60 us is
always refused.

Run options:

| Field | Value | Effect |
|-------|-------|--------|
| `trigger_out` | a pin (`"LA1"`, a number or a wiring name) | a 1 us high pulse on that pin at t0, for a scope or logic analyzer; when the first bounded step is less than about 23 us after t0, the pulse rides in that step's write (the result says `with_step`) |
| `mark_steps` | a pin | driven low before t0, toggled in the same write as every body step (best-effort steps toggle it as they start), and driven low again when the body ends (done, failed or aborted) |
| `require` | `"bounded"` or `"hard"` | refuse the run with `BP0111` (`seq_level_not_met`) when a body step would run below that level; the error names the first such step, its `level` and `required` |
| `allow_overlap` | `true` | see above |

`trigger_out(pin, pulse?, polarity?, level?)` does the same as a step: a pulse (default 1 us, `polarity="low"`
pulses low on a pin already driven high) or, with `level`, the pin driven: `level=1` asserts it (high, or low with `polarity="low"`), `level=0` puts it
back to its idle level. It always runs bounded and is refused anywhere else.

Result fields of a body step: `level`, `resource`, and for a bounded step `effect_us` (when the change
reached the pin: the planned time plus `late_ns`), `masked_ns` (how long interrupts were off), `late_ns` (how
late the write started); `trigger` when the step is a trigger, `chained` when it was moved, `conflict_with`
with `allow_overlap`. Best-effort steps keep `"unsplit":true`. The run adds:

```json
"timing":{"bounded_steps":3,"max_late_us":0.4,"max_late_step":4,"max_masked_ns":12100,"max_post_ns":9800},
"trigger_out":{"la":1,"issued_us":-13,"effect_us":-0.4,"late_ns":120,"ok":true},
"mark_steps":{"la":2}
```

`max_post_ns` is the longest stretch the pod spent recording steps' state between writes; it does that only
when no masked window is due within 50 us, so it never delays a step. A bounded step later than its bound (2 us) adds a fault with category `timing`; it is a warning: the step ran,
`ok` and `status` do not change.

The pod's latency constants (`stm32h563/src/seq_split.h`): design values until the bench fills in the
measured ones with the commit and run they came from.

| Constant | Value | What | Measured |
|----------|-------|------|----------|
| `SEQ_FPGA_BIT_NS` | 256 ns | one bit on the FPGA link (250 MHz / 64, gateware 52 and later; 512 before) | design |
| `SEQ_FPGA_SW_NS`, `SEQ_FPGA_START_NS` (sum: `SEQ_FPGA_SETUP_NS`) | 800, 1100 ns | the write's call to CSTART (registers and a 200 ns settle); CSTART to the first clock (the SPI master's own start) | 2026-12-09, seq-phase4 a10dce28, `probe_hard` link sweep (3 to 24 bytes, 3 rounds): CSTART to EOT 1166 ns + 2049 ns a byte, call to CSTART 771 ns + 6 ns a byte |
| `SEQ_SPLIT_CALL_NS` | 270 ns | in a run: the executor's spin reaching a bounded frame's target to the write's call | 2026-12-09, seq-phase4 89096f30, `hard1.py` at 34 and 50 us with a 12 MS/s capture: hard steps 0.19 to 0.31 us early against bounded ones (whose capture start shares the path) |
| `SEQ_FPGA_TAIL_NS`, `_GAP_NS` | 200, 200 ns | last bit to chip select high, chip select high between frames | same runs: EOT to the return 404 ns |
| `SEQ_FPGA_DECODE_NS` | 125 ns | last bit to the pin, `GPIO_SET` (3 fabric clocks) | same runs: the pin 7344 to 7384 ns after CSTART for 3 bytes (80 to 120 ns of decode) |
| `SEQ_FPGA_STEP_DECODE_NS` | 335 ns | last bit to the stepper's first edge, `GPIO_STEP` (`la_step`, a `trigger_out` pulse), bounded; a hard step's replay has no extra (bench c20f84c8) | 2026-12-09, seq-phase3 2ffe6bc4: 0.21 us after `GPIO_SET`, a run's capture at 12 and 6 MS/s, 5 runs each |
| `SEQ_I2C_FEED_START_BYTES`, `SEQ_I2C_START_FIX_NS` | 4, 300 ns | `i2c.write`: the START token is the feed frame's 4th byte; the START condition two half bits (the frame's `extra_us`) plus this after it | 2026-12-09, 30a9f1: bounded (gw 68) 4 bytes + 10.5 us; hard (c20f84c8) 4 replayed bytes + 10.2 us |
| `SEQ_CAP_START_LAT_NS` | 330 ns | a run's capture: its start edge after the frame's decode | 2026-12-09, same runs: gpio steps 0.33 us early in the samples (0.20 to 0.40) |
| `SEQ_DAC_UPDATE_NS` | 1200 ns | `DAC_CTRL` frame to the DAC8554 output moving (its 24-bit frame; slew and settling come after) | design (phase 0: the whole HAL write 10.8 us typ) |
| `SEQ_GUARD_NS` | 5000 ns | interrupts masked before the issue time | design |
| `SEQ_I2C_START_NS`, `SEQ_I2C_BIT_NS` | 1000, 10000 ns | the I2C start condition, one bit at 100 kHz (a power step: start + 28 bits to the last acknowledge) | design |
| `SEQ_POWER_GAP_NS` | 600000 ns | the minimum spacing of two power steps | design |
| `SEQ_CAN_PUT_NS`, `SEQ_CAN_SOF_NS` | 2000, 4000 ns | the frame resolved and queued in the TX FIFO; the queue to the start of frame on an idle bus | design |
| `SEQ_ADC_START_US` | 3 us | the capture command's last bit to the first conversion (one sample period at 400 kS/s, rounded up) | design |
| `SEQ_ADC_BUSY_NS` | 200000 ns | the minimum spacing of two bounded `adc_read` steps (burst and read-back) | design |
| `SEQ_SPI_TX_MAX`, `SEQ_I2C_W_MAX` | 12, 6 bytes | the longest bounded `spi.xfer` and `i2c.write`: one FPGA frame inside the 60 us window | design |

### Hard timing

With gateware 70 or later (`status`: `gateware` of 70 or more; every image has it), a bounded step whose write goes to the FPGA (`gpio`,
`la_step`, `trigger_out`, `dac_output`, `adc_read`, `spi.xfer`, `i2c.write`, the sensor faults) runs `hard`
when there is room for its arm: the pod writes the step's FPGA frames into the gateware's arm buffer over SPI
before the deadline, with interrupts on, and at the deadline a timer compare raises the spare MCU-FPGA line
through DMA. On that edge the gateware applies the armed frames as if they had arrived then and timestamps
the edge on its own 24 MHz counter. Nothing is masked; the CPU is not involved at the deadline.

A step stays `bounded` when its arm does not fit: the arm (about 8.3 us plus 2 us per frame byte, at the
3.9 MHz link, with room for one interrupt) and the status read after it (about 15 us) need the FPGA link free,
so the step before must be done before the arm starts (with 3.3 us before it for the pod to compute the edge's
time), and the status read done before the next step's own write. `gpio` steps 41 us or more apart all run hard; closer ones alternate hard and bounded, or stay bounded. In a loop,
keep hard steps 45 us or more apart: at 41 us an iteration's second step now and then misses its edge (about 2 in
20 iterations on the bench) and runs bounded, `guarantee_broken`. A step on
I2C (power) or CAN, and `setup()` and `finally` steps, are never hard. On older gateware every step stays
bounded.

Before t0 the pod sends one or two unarmed edges (10 ms apart, the first run after a boot; one later, with the
ratio it measured kept) to measure the FPGA clock against the sequence clock, then places every edge on the
FPGA counter where the sequence clock reaches the step's time: one time base for the run, so hard and bounded
steps land on the same clock (the one every time in the result is on) and the drift between the two clocks
(tens of ppm) does not show. Each apply refines the ratio, and so does an unarmed edge every 20 ms during a
long sleep or a UART or CAN wait.

Result fields of a hard step: `level:"hard"`, `late_ns` from the FPGA timestamp (the edge against the plan),
`effect_us` (the plan plus `late_ns`), `fpga_ts` (the effect on the FPGA counter, in 24 MHz clocks, on the same
scale as `timing.fpga.t0_ts`), `masked_ns: 0`. The run's `timing` adds `hard_steps` and
`"fpga":{"clk_hz":24000000,"t0_ts":N,"ppm":39.2,"arm_ns":N,"status_ns":N,"slack_ns":N,"prep_ns":N,"check_ns":N,"gap_ns":N,"cache_misses":N,"warms":N,"lead_min_ns":N,"lead_min_step":N}`
(`null` when the sync edges failed and the hard steps ran bounded). The six after `ppm` are the executor's own times
over the hard steps: the longest arm (with the timer set up), the longest status read, the least time left
between an arm's end and its edge, the longest preparation of a step (its edge's time, and the previous step's
checks), the longest of those checks alone, and the least time between a hard step's status read and the next
hard step's arm. `cache_misses` is the most instruction cache misses between a hard step's status read and the
next hard step's arm, over hard steps less than 100 us apart (0 when there are none): the executor's code for
hard steps is kept together so that it stays cached from one step to the next. `warms` counts how often the pod
read that code into the cache before a hard step because other work ran since (an async run's other jobs, a pause
of a sync run, the wait to a monitor sample), when the step was at least 40 us away. `lead_min_ns` is the least time from the executor reaching a hard step
(its spin, the read into the cache and the arm still ahead) to its edge, and `lead_min_step` that step. With a
hard step off its guarantee, `broken` counts them by cause: `off_plan` (its edge further off the plan than the
tolerance), `flags` (the FPGA deferred, replaced or collided it), `not_applied` (retained for older firmware)
and `failed` (arm, strobe or acknowledgement failure). `off_max_ns` is the largest timing error.
`bounded_steps` counts the bounded ones only.

A hard step whose timestamp is off its plan by more than 84 ns (one FPGA clock plus the counter's sync, plus the
ratio's uncertainty since it was last refined), whose edge came while another frame was on the link
(deferred), or which was not applied as armed, adds a `timing` fault with `"guarantee_broken":true`, and the
step says `guarantee_broken` too. A step whose arm failed or ended too late runs bounded at once (late) and
says `"ran_bounded":true`. Clients fail on a broken guarantee by default.
Once the timer compare is armed, the pod reads status up to three times. If the strobe fails or the
pod cannot confirm completion, the run reports an FPGA fault. The command may already have taken
effect, so the executor does not send it again.

The edge reaches the step's effect a fixed time later, which the pod subtracts: 7.5 clocks plus 8 clocks for
each byte of the frames up to the effect (16 clocks a frame in front of it). `SEQ_HARD_*` in
`stm32h563/src/seq_split.h`; design values from the gateware simulation until the bench measures them.

### Waiting for an edge

With gateware 70 or later, a sequence can wait on the pod for an edge on an LA input, in the body:

```python
def handshake(bp):
    try:
        bp.gpio("REQ").high()
        bp.wait_for(rising("ACK"), timeout=10 * ms)   # or falling(pin), edge(pin): either edge
        bp.gpio("DATA").high()                        # 60 us after ACK's edge (the reaction time)
        sleep(100 * us)
        bp.gpio("DATA").low()                         # 160 us after the edge
        at(2 * ms)                                    # at() after a wait counts from its edge
        bp.gpio("REQ").low()
    finally:
        bp.gpio("REQ").low()
```

`bp.wait_for(pin, edge="rising", timeout=...)` is the same call without the edge form. The timeout is
required (above 0, at most 600 s). The FPGA latches the first matching edge after the wait starts and
timestamps it on its 24 MHz counter. From gateware v75 the pod also uses a 48 MHz LA sample
to distinguish the two halves of that tick. This gives 20.83 ns timestamp resolution. Detection
still requires a transition visible at 24 MHz. The reference strobe and pin share the same
synchronizer delay, so the pod centers the timestamp within the indicated half tick before
converting to sequence time. Absolute accuracy also depends on clock alignment and capture timing. Every step after the wait keeps its planned offset from the edge (on the sequence clock), and runs
`hard` where it fits ([Hard timing](#hard-timing)), so a step 100 us after the edge happens 100 us after
the edge within the hard bound, however long the wait took.

**Reaction time.** The first step after the wait comes at least **60 us** after the edge: the pod sees the
edge within two status reads of the FPGA (about 26 us) and arms the next step (about 24 us for a `gpio`).
A wait with a timeout over 100 ms lets the pod do other work between polls (one RTOS tick), so its
reaction time is **2.06 ms**. A step planned closer to the edge moves to the reaction time and says
`"after_edge":true`; the steps after it move with it until the next `at()`. A step planned at the same
time as the wait (right before it, no `sleep()` between) gets the edge latch set just before it runs (a
bounded FPGA write carries it in front of its own frames; any other step has it written 6 us before), so
an edge that answers that step is never missed. That step runs bounded or best effort, not hard. A
best-effort step there takes as long as its command: a step after the wait that falls inside it runs late.

**Result.** The wait's step has `"cmd":"wait_for"`, `la`, `edge`, `timeout_us`, `planned_us`, `issued_us`
(when the latch was set), `end_us` (when the pod saw the edge), `measured_us` (the edge), `waited_us`
(from the latch to the edge) and `fpga_ts` (the edge on the FPGA counter, the scale of
`timing.fpga.t0_ts`; `"edge_from_poll":true` instead when the sync edges failed and the edge's time is
when the pod saw it), and `seen_late_us` when the pod saw the edge later than its detection time (a step
before the wait still ran after the edge, for example a pull change over I2C that raised the pin early in its
write): the steps after the wait then move by that much, so the first one keeps its reaction time from when
the edge was seen (their offsets from the edge are that much longer; nothing runs late). All times in the result stay microseconds from t0: a step after the wait shows its
planned time on the edge (its `planned_us` is the edge plus its offset).

**Timeout.** No edge within the timeout: a fault `{"cat":"wait_timeout", ...}` (owner: the DUT, failing
the run by default), the wait step says `"ok":false`, the steps after it do not run, `finally` runs.

**`start_on`.** The run option `"start_on":{"la":6,"edge":"rising"}` (`edge`: `rising`, `falling` or
`edge`) with `start_timeout_ms` (default 10000, up to 600000) prepares and arms the whole run, then waits
for that edge: **t0 is the external edge**, latched by the FPGA. The body's steps keep their times from it;
the first one comes at least the reaction time after it (as above, 60 us, or 2.06 ms with a timeout over
100 ms). The result adds `"t0_source":"start_on"`, a `start_on` object (`la`, `edge`, `timeout_us`,
`seen`, `waited_us`, and `seen_late_us` as above: t0 then moves by it) and `t0_edge_fpga_ts` (the edge on the FPGA counter). A run without it says
`"t0_source":"timer"`. No edge in time: a fault `{"cat":"start_timeout", ...}` (owner: the bench, failing
the run by default), nothing in the body ran, `finally` runs. The run's `timeout_s` counts from t0's wait
start, not the edge.

**Refusals** (`BP0113` `seq_wait_unavailable`, nothing ran; `step` is -1 for `start_on`): `reason`
`gateware` (older than 70), `pin` (the pod drives the pin: an output, a bus or an emulation on it, or the
run's `trigger_out` or `mark_steps` pin; a step that makes it an output before the wait fails the run at
the wait), `trigger_out` (`start_on` with `trigger_out`: t0 is the external edge), `capture` (`start_on`
with a run's capture; `wait_for` works with a capture, whose window grows by the waits' timeouts. Without
`rate_hz` the capture picks the fastest LA rate that holds that window, but not below 1 MS/s when the body
has waits: a longer window is truncated (`capture.error` says where it ends), since the edge usually comes
long before the timeout).

### Control flow

A sequence can decide on the pod (program format 2, firmware with the feature `sequence_flow`):

```python
def ramp_check(bp, n=20):
    try:
        for i in range(n):                         # bounds known before the run
            bp.gpio("LA13").pulse(5 * us, 1)
            sleep(10 * ms)                         # the period: 10 ms, kept by the loop
        if bp.adc_read("ext") > 1.5:               # the read runs as its own step first
            bp.dac_output("3v3", 1.0)
        elif bp.gpio("READY").read() == 0:
            fail("not ready")
        else:
            return 0
        with deadline(50 * ms, fault=True):        # while runs only inside a deadline
            while bp.gpio("BUSY").read() == 1:
                sleep(100 * us)
        bp.wait_for(bp.adc_read("ext") > 1.2, timeout=20 * ms, every=200 * us)
        return 1
    finally:
        bp.dac_output("3v3", 0)
```

- **if / elif / else** on any expression. A read of the pod inside a condition (`bp.adc_read(...)`,
  `bp.gpio(pin).read()`, any call that returns a value) runs as its own step just before the decision,
  also when `and` / `or` would not need it.
- **for** runs over `range(stop)` or `range(start, stop[, step])` with whole numbers known before the run
  (parameters and constants); the loops of a run make at most **10000** iterations in all (nested ones
  multiplied), and nest at most 4 deep. The loop variable is a number in expressions and checks.
- **while** runs only inside `with deadline(T):` so every sequence ends in a known time. When the
  deadline runs out the run goes on after the block; with `fault=True` it is a `deadline` fault (the body
  stops, `finally` runs). Deadlines nest at most 4 deep. `T` counts from the block's place on the
  timeline (after a `sleep()` before it, from the sleep's end). A step that started before the deadline
  finishes; when it was a read whose result ends the `while` loop (or meets a polled wait), the loop
  ends by its condition and the block is not expired. A `wait_for` on an edge, UART or CAN inside the
  block ends with it (no `wait_timeout`). Leaving the body (its end, `return`, a fault, an abort) ends every
  deadline: none runs on into `safe_state` or `finally`.
- **break** and **continue** work in both loops (not across a `with deadline` block). **return** may
  appear anywhere in the body or `finally`; it ends that section (`finally` still runs after the body).
- **Polled waits.** `bp.wait_for(condition, timeout=T, every=E)` reads until the condition is true,
  every `E` (default 100 us when the condition reads the ADC, 10 us otherwise); `timeout` is required and
  its expiry is a `wait_timeout` fault. The edge form `bp.wait_for(rising(pin), timeout=...)` is unchanged.
  The result's `{"cmd":"wait_for"}` entry of a wait that was met has `measured_us`: the time of the read that
  met it, from t0.
- **UART waits.** `bp.uart.wait_for(b"APP_OK", timeout=2 * s)` arms the pod's UART when the step's time
  comes (its FIFO emptied: only bytes received after that count) and waits until the last bytes received
  are the pattern (1 to 32 bytes). `rx`, `tx` and `baud` default to the wiring's `uart_rx`, `uart_tx` and
  `uart_baud`. The steps after it count from when the pod saw the bytes, like after an edge: its result entry
  (`"cmd":"uart.wait_for"`, `"edge":"uart"`) has `measured_us` (when the pod read the last byte of the pattern) and `waited_us`. The first step after it comes at least 60 us after that time, whatever
  the timeout (the time is already when the pod saw the bytes, so there is no 2.06 ms for a long timeout), and
  hard steps after it run hard. A timeout is a `wait_timeout` fault. A UART session (`uart_proxy_start`)
  holding the UART refuses the run (`seq_wait_unavailable`, reason `uart`). The wait claims the UART's pins and holds RX
  high with its pull-up, as `uart_proxy_start` does; it puts them back off the timed path (about 1.5 ms, the
  pull-up over I2C): in the first gap of 3 ms or more before a timed step, before a best-effort step or
  another UART wait, or at the end of its section.
- **UART and CAN detection.** The pod reads the UART's FIFO (the CAN ring) between its other work. A wait
  with a timeout over 100 ms sleeps one scheduler tick (up to 1 ms) between reads, except while bytes (frames)
  arrive and for 0.3 ms after the last ones: a pattern within or at the end of a stream of bytes is seen within
  about 0.1 ms of its last stop bit. A pattern whose bytes all arrive during one sleep, after a silence, is seen
  up to 1 ms after its last byte. Waits with a timeout of 100 ms or less read without a break. At most 20 ms of
  reading go without a sleep (the network and the watchdog run).
- **CAN waits.** `bp.can.wait_for(0x123, timeout=50 * ms, data=b"\x01", ext=False)` waits for a received
  frame with that id (29 bits with `ext=True`) whose data starts with `data` (any data without it). CAN must
  be started (`bp.can.start` in `setup()`, or `can_start` before the run), else the step faults. When the
  step's time comes the frames already received are dropped, and the frames the wait reads are consumed
  (a later `can_read` sees the ones after the match). The steps after it count from when the pod saw the
  frame: its result entry (`"cmd":"can.wait_for"`, `"edge":"can"`) has `measured_us` and `waited_us`;
  the reaction is 60 us, and the detection as for a UART wait. A timeout is a `wait_timeout` fault.
- **Names that change.** A name assigned inside a block, or assigned before a block and again inside
  it, is a variable: the pod sets it when it gets to the assignment (it takes no time of its own), so a
  counter carries from one iteration to the next and the code after the block sees the value of the
  path that ran (`n = n + 1` in a loop, `x = 2` in one arm of an `if`). A variable holds a number. Using
  one that no path assigned yet is a fault when the step runs. At most 16 such names.
- **Arguments computed during the run.** A number argument may use the loop variable, a variable or a read
  result (`bp.gpio(13).pulse(i * us)`, `bp.dac_output("3v3", volts=v)`): the pod writes the request just
  before the step runs, so that step runs `best_effort` (`require="bounded"` refuses it). Pins, text,
  bytes and lists, and the arguments of `bp.wait_for` and `trigger_out`, must be known before the run.
- Not yet: `at()` cannot follow or sit inside a block (use `sleep()`), and `sleep()` takes a time known
  before the run.

**Time.** Flow steps take no time on the plan. Every jump (the next iteration, the end of an `if` arm, a
`break`) moves the timeline so the step it lands on keeps its planned time from the jump: the loop above
pulses every 10 ms with no drift (a loop's steps land where its unrolled form's would, `hard` ones too), and `sleep()` after an `if` counts from the end of the arm that ran. Entering a `for` loop
over a range known to be non-empty is no decision: its first pass is planned like straight-line code. The
pod decides once the steps before the decision are done; a step planned less than **20 us** after that
moves later and says `"after_decision":true` (on the first pass, or on a jump). `require="bounded"` and
`require="hard"` refuse a program with such a step (`seq_level_not_met`): put a `sleep(20 * us)` before
it. A step that is the first after a decision runs `hard` only when its arm fits after the decision on
every path. A body with control flow holds until its last `sleep()`. When a deadline runs out, the steps
after its block keep their offsets from the moment it ran out.

When a decision itself comes late (a slow read before it, a best-effort step that ran long), the pod
moves the timeline so the next step still gets the time it needs before it runs, instead of running it
late: that step's `late_us` stays small and its `planned_us` moves. The result's `timing` then has
`late_decisions` (how many times) and `late_decision_max_us` (the largest move). A stretch of steps that keeps
the pod busy for more than 100 ms without a gap (bounded steps under 1.5 ms apart in a long loop) gets a yield
anyway, so the network and the watchdog are served: `timing.yields_forced` counts these, and each counts as a
late decision (the step after it may be late). A
`bp.gpio(pin).read()` runs `bounded` (one FPGA read in the masked window, a few us) on gateware that
reads all pins at once, so a polled read every 100 us keeps its period.

**Results.** With control flow, `steps` lists every occurrence of a step: `i` is the step's index in the
program, `iter` the iteration numbers of the loops around it (outermost first; a `while` loop counts
its passes from 0 like a `for`), and `planned_us`, `issued_us`, `end_us` and `late_us` are on the run's
own timeline, from the body's t0: the planned time is the one of that occurrence, so `late_us` is
measured against it. `anchor_us` (only when not 0) is how far jumps and late decisions moved the
timeline before that occurrence: its offset in the program is `planned_us - anchor_us`. The first 128 occurrences are listed in the order they finished, then each
step's last one. Past 128, `steps_truncated` has `dropped` and per step that ran more than once `count`,
`faults`, `late_min_ns`, `late_max_ns`, `late_mean_ns`. When the listed occurrences would not fit in the
reply, the last ones are left out and `steps_cut` says how many. The same holds for the other long lists:
`steps_truncated.per_step_cut`, `timing_faults_cut` (late steps past the last `timing` fault listed) and
`checks_cut`. When the pod cannot write the result at all, it answers `ok: false` with `steps_unavailable: true`
and a fault of `cat` `"result"`. A step in a branch that was not taken is not
listed. A deadline block or a polled wait is listed as `{"cmd":"deadline"}` or `{"cmd":"wait_for"}` with
`waited_us` and `expired`. Faults: `deadline` (a deadline with `fault=True` ran out), `wait_timeout`
(a polled wait timed out). `seq_plan` lists the flow steps in `flow` (`kind`, `target`, a loop's `range`,
a deadline's `timeout_us`) and each step's `loops` (the loops around it).

### Calling functions

Firmware 4.1.0 (features `sequence_calls`). The source may hold several functions at its top level: the
**last one is the sequence**, and it may call the others (and they each other) by name, with the pod as the
first argument. The compiler copies the called function's body to each call, so a call costs nothing at run
time: the steps run as if they were written where the call is, with the same timing, and each copy is its
own steps in the plan and the result (their `line` is the line in the called function).

```python
def pulse(bp, pin, width=10 * us):
    bp.gpio(pin).high()
    sleep(width)
    bp.gpio(pin).low()

def settle(bp, src="ext"):
    v = bp.adc_read(src)
    return v * 2

def boot(bp, n=3):                      # the last function: the sequence
    try:
        for i in range(n):
            pulse(bp, "STROBE", width=(i + 1) * us)
        v = settle(bp)
        check(v > 3.0, "rail low")
        return settle(bp, "cal1")
    finally:
        pulse(bp, "RESET")
```

- **Arguments** are bound where the call is, by position or by keyword, with the function's defaults for
  the rest, and the function's names are its own: it sees only its parameters and what it assigns, and its
  names end with the call. A read in an argument (`pulse(bp, "A", bp.adc_read("ext") * us)`) runs as a
  step before the call.
- **A call** is a statement of its own (`pulse(bp, "A")`), or all of an assignment or a return:
  `v = settle(bp)`, `return settle(bp)`. Inside an expression (`settle(bp) + 1`) it is refused with
  `BP0099`: assign the result first.
- **`return value`** in a called function must be its last statement, at its top level; a bare `return` or
  none gives no value (assigning it is refused). A `return` inside an `if` or a loop of a called function is
  refused with `BP0099`.
- Calls may go anywhere a statement goes in `setup()`, the body, a task, `safe_state()` (the function's
  statements must then be what `safe_state()` allows) and `finally`, not in a fault set's block. A called
  function may hold control flow (`break` and `continue` only for its own loops) and `with deadline`, but no
  `monitor()`, `with monitor()` or `with task()` (`BP0099`): put those in the sequence and call the function
  inside them. Recursion is refused (`BP0099`).
- Refused with `BP0097`: a function that is never called (usually the sequence is not the last function), a
  name defined twice, a call without the pod first, a missing or unknown argument, too many arguments.
- Errors point at the line in the source, also inside a called function. A client that sends functions
  from other files puts them into one source and maps the lines back (the `line_offset` of the compile is
  the first line's).
- Limits: 8 functions in one source, calls 3 deep, and calls count as blocks for the 5 levels of blocks
  inside each other. The steps, names and assignments of every copy count toward the sequence's limits
  (512 steps, 64 assignments). An argument that is a name is passed as it is, and the same argument
  expression again (`pulse(bp, 5, 1 * ms)` called 40 times) reuses one assignment. The names a function assigns
  inside its blocks (at most 16 at once) are free again after the call, except those the value it returns
  reads while that value is kept.

### Printing

`print(...)` (or `log(...)`, the same) records a line in the run's result, with the time it ran. Feature
`sequence_print` (rev 46, firmware 4.1.0).

```python
@on_pod
def sweep(bp, n=3):
    for i in range(n):
        v = bp.adc_read("ext")
        print("pass", i, "ext", v, "V")
        sleep(1 * ms)
```

The result gets `prints` (in the order they ran) and `prints_dropped`:

```json
"prints":[{"line":5,"sec":"body","t_us":41,"text":"pass 0 ext 3.3 V"},
          {"line":5,"sec":"body","t_us":1043,"text":"pass 1 ext 3.31 V"}],"prints_dropped":0
```

- `text` is the values separated by a space, as Python prints them: numbers, text, bytes (`b'\x01'`) and
  lists of numbers. Numbers are taken when the line runs (a read, a loop variable, a variable); text, bytes and
  lists are known before the run.
- `sec` is `setup`, `body`, `finally` or `task` (then `task` is the task's number, from 1). `t_us` is the
  line's planned time: microseconds since the body's start in the body and in tasks (like the steps' times
  plus `anchor_us`), since the section's start in `finally`, the time it ran in `setup`.
- A print is not timed and never delays a step: it runs as soon as the step before it is done, in the time
  before the next step, and copies its numbers then (loop variables, variables and parameters always). A
  bounded read's value comes with its post operation, which waits when the next step's window is closer than
  100 us: a value from such a read is `?` in the text. It goes in `setup()`, the body, a task, a called
  function and `finally`; not in `safe_state()` or a fault set's block (`BP0097`).
- Limits: 8 values in one print, 4 of them numbers (`BP0097`); 120 characters of text (cut there); 64 lines a
  run, the rest counted in `prints_dropped` (also the lines the result had no room for). Without a print
  that ran, the result has no `prints`.
- Only positional values: `sep=`, `end=` and `file=` are not supported.
- A program with a print is format 7; an older pod refuses it (`BP0107`, `seq_table_mismatch`).

### Safety: safe state, monitors, link loss

A sequence can watch the DUT while its body runs and put the bench into a safe state when something goes
wrong, without waiting for the host:

```python
def charge(bp):
    with setup():
        bp.power_on("5v")
    with safe_state():                  # runs on an emergency, before finally
        bp.gpio("CHG_EN").low()
        bp.power_off("5v")
    try:
        monitor(bp.gpio("ESTOP").read() == 0, every=100 * us, on_fail="safe_state", name="estop")
        bp.gpio("CHG_EN").high(max_duration=50 * ms)
        sleep(40 * ms)
        bp.gpio("CHG_EN").low()
    finally:
        bp.power_off("5v")
```

**`with safe_state():`** comes after `with setup():` and before the body. It holds at most 16 calls and
`sleep()`s (at most 100 ms of sleep in all), no reads, checks or flow. Allowed calls: `gpio` high, low,
set, open_drain, input and release, `trigger_out`, `dac_output` with a level, `dac_stop`, `power_off`,
`current_out`, `set_reset`, `can.write` and the `sensor` fault and stop calls. A name it reads must not be
assigned again after it (in the body, a task or `finally`): it would see the later value, so the compile
refuses it with `BP0099` `seq_not_supported_yet` (give the later value another name). The same holds for a
monitor's condition and a fault set's actions, `when=` and `until=`. It runs only on an
emergency during the body, then `finally` runs:

| `safe_state.reason` | Trigger |
|---|---|
| `monitor` | a monitor with `on_fail="safe_state"` |
| `link` | the run's connection closed, or `link_timeout_ms` passed without a command on it |
| `abort` | the `abort` op |
| `timeout` | the run's `timeout_s` |
| `max_duration` | an output held past its `max_duration` |
| `max_misses` | more timing misses than `max_misses` |
| `fault` | any other fault that stops the body, with the run option `safe_state_on: "any_fault"` |

By default (`safe_state_on: "emergency"`) a failed `check()`, `fail()`, a step error or a wait timeout
stops the body and runs `finally` only. Its steps start as soon as possible, one after the other. A step
runs `bounded` when the body never changes its pin, else best effort. When a step fails, the others
still run and the result has a `safe_state` fault. A second emergency during `safe_state` or `finally`
is only counted (`ignored`). Without a `safe_state` block, an emergency stops the body and runs
`finally`.

**`monitor(condition, every=..., on_fail=..., confirm=..., name=...)`** checks a condition on its own
schedule while the body runs: as the body's first statement it watches the whole body, as `with
monitor(...):` (at the top level of the body) only that block. The condition reads at most two values,
each `bp.gpio(pin).read()` or `bp.adc_read(source)`, with constants, comparisons and `and`, `or`, `not`
around them (`lambda: ...` is accepted too). At most 4 monitors a run.

| Read | `every` | Default | Time it takes the pod |
|---|---|---|---|
| GPIO | 50 us to 10 s | 100 us | 20 us |
| ADC | 500 us to 10 s | 1 ms | 150 us |

The monitors together may take at most 40 % of the pod's time. A run with monitors starts its body 50 us
later after the request (the scopes' start runs before the first timed step). Timed steps come first: a sample due
during a step's window runs right after it (`slipped`, `max_slip_us`). A sample violates when the
condition is false or its read fails; after `confirm` violations in a row (1 to 16, default 1) the
monitor acts on `on_fail`: `"fault"` (default: a `monitor` fault, the body goes on and the run fails),
`"abort"` (the body stops, `finally` runs) or `"safe_state"` (the body stops, `safe_state` then
`finally`; needs a `with safe_state():` block). A gap between two samples longer than twice `every`,
not counting the time the run's own steps and fault set switches took meanwhile (the pod plans around them), is a
`timing` fault `monitor_gap` (a warning). Refusals before anything runs: `BP0115`
(`seq_monitor_unavailable`), `reason` `kind` (a read other than the two above), `period`, `load`,
`adc_route` (the ADC source must be routed in `setup()`, 20 ms before the monitor starts), `adc_source`
(the monitors read two ADC sources) or `count`. An ADC monitor samples on the capture engine, so a run
with one cannot have the run option `capture`, not even an LA-only one: `BP0112`, `reason` `engine`,
naming the monitor. Its result entry has the samples' `min`, `max` and the reaction instead.

Reaction: from the violating sample to `safe_state`'s first bounded GPIO write on the wire, 44 us
measured (50 us bound) for a GPIO monitor; for an ADC monitor 200 us (165 us measured: its read, a
16-sample burst through the capture engine and the PSRAM, comes first); from a pin's edge or
the input's change, at most `every` plus `max_slip_us` more.

**`max_duration=`** on `gpio` high, low, set and open_drain, `dac_output` with a level, `power_on` and
`current_out` (body only, known before the run) limits how long that output stays away from its default:
a pin's state before the run, 0 V, off, 0 A. The step starts (or restarts) the output's timer; a later
write of the default stops it. When the timer runs out the pod puts the output back to its default at
once, records a `max_duration` fault and runs `safe_state` and `finally`. An output still timed when the
run ends is put back too (`at_run_end`). At most 8 outputs. A pin that was an output before the run and
that the body only writes levels to is put back with a bounded write (within about 10 us of the expiry),
and so is a DAC level when no other body step uses the analog path (every step on it is a `dac_output` to
the same path). Other outputs go through their command (a pin's mode change, the DAC, a rail over I2C:
about 0.1 to 1.3 ms late, `late_us`). A rail's `reset_ok` says the switch turned off; the rail itself
takes milliseconds to fall, and the pod's current monitor converts about every 3 ms, so a
`power_status` right after the reset (in `finally`) can still read the old voltage: wait 10 ms first.

A body's last `sleep()` holds the run: `power_on(..., max_duration=50 * ms)` then `sleep(100 * ms)` keeps
the rail on (and its timer running) for the 100 ms, as the same lines with a step after them would.

**Link loss.** A run whose connection closes trips at once (reason `link`, a `connection` fault), sync or
async. With `link_timeout_ms` (200 to 600000, 0 off) any command received on the run's connection keeps
it alive (an SDK's `status` polls); none for that long trips it too. Over the cloud a WebSocket drop is
not a close: only `link_timeout_ms` catches it.

Run options:

| Field | Value | Effect |
|-------|-------|--------|
| `link_timeout_ms` | 0, or 200 to 600000 | trip when no command arrives on the run's connection for this long |
| `max_misses` | 0 to 65535 | timing miss `max_misses` + 1 (a bounded step late past its bound, a hard step off its plan) stops the body: that fault has `max_misses_exceeded`, then the trip |
| `miss_ignore` | a list of step indices | these steps' misses do not count |
| `safe_state_on` | `"emergency"` (default) or `"any_fault"` | with `any_fault`, every fault that stops the body runs `safe_state` |

**Results.** Steps of `safe_state` are in `steps` with `"sec":"safe_state"`, times from the body's t0.
New top-level members (each only when the program uses it):

- `monitors`: per monitor `m`, `name`, `line`, `every_us`, `on_fail`, `confirm`, `start_us`, `end_us`,
  `samples`, `violations`, `read_errors`, `first_violation_us`, `first_value`, `min`, `max` (one value
  per read), `max_gap_us` (without the steps' time, as for `monitor_gap`) and `max_gap_at_us` (where it began), `slipped`, `max_slip_us`, `read_ns` (the most one sample's parts took, in ns:
  the reads' preparation (an ADC read arms its capture), their writes, their read-back and scaling (an ADC
  read waits for its samples there), and the condition's check), `tripped`, and `reaction_us` when it
  tripped `safe_state`.
- `safe_state`: `null` when it did not run, else `reason`, `monitor`, `trigger_us`, `first_effect_us`,
  `reaction_us`, `ok`, `failed_steps`, `ignored`.
- `link`: `timeout_ms`, `last_seen_us`, `lost` (`null`, `"closed"` or `"timeout"`), `lost_us`.
- `max_duration`: per output that was set `i`, `line`, `output` (`LA13`, `dac:cal1`, `rail:5v`,
  `current_out`), `limit_us`, `set_us`, `reset_us`, `late_us`, `expired`, `at_run_end`, `reset_ok`. The limit
  holds in `safe_state` and `finally` too: an output whose time runs out there is reset at once (`expired`,
  no fault: those sections run to their end); `at_run_end` marks one reset when the run ended.
- `timing` gains `misses`, `max_misses`, `load_pct` (the pod's busy share of the body), `monitor_ns`, and `yields`:
  how often the pod gave the network and the watchdog a tick in a stretch of steps closer than 1.5 ms (one
  every 20 ms, where no timed step is near). With a monitor running, the yield never gives a tick away: it
  answers queued pings (and `sequence` `status` or `abort`) and sleeps only to the next sample, other commands waiting or not, so the samples keep their cadence (the wake slips them by tens of us).
  Between samples the pod answers one queued ping at a time, at most one a millisecond, and only where an answer
  fits before the next sample: the monitor's timing comes first. An answer takes about 330 us (bench), so with a
  monitor `every` under about 400 us the pings wait for a gap of 1.5 ms or more with no sample, or for the run's end.
  The pod learns an answer's time from the answers it gives where no sample is near (100 us until the first).
  `yield` says how they went: `tick` (a tick given away), `mon_sleep` (a sleep to the next sample), `served`
  (pings, and `sequence` `status` or `abort`, answered during the run), `busy` (other commands were waiting; a sync run
  answers them after its end; short commands of other connections wait aside, in order, so the pings behind
  them are still answered) and `busy_kind` (the last of those: 15 a command other than ping, 14 one on a sync run's own
  connection, 13 more pings than one answer, 12 commands waiting aside, 1 a console line, 2 a cloud command, 3 a
  connection's close, 4 to 10 a tunnel reset or an update step), `serve_max_ns` (the longest answer during the run), `serve_parts_ns` (diagnostics, the slowest answer's parts: before it,
  taking it off the queue, handling it) and `head` (diagnostics: the first bytes of the
  last command of another connection that waited, non-printable bytes and quotes as `.`).

An `async` run keeps the sync timing: the pod leaves its other work (polls, queued commands) only when the
next timed step, monitor sample or `max_duration` timer is more than 4.5 ms away. A command sent during an
async run may wait that long.

Fault categories: `monitor`, `safe_state`, `max_duration`, `connection`, and `timing` with
`monitor_gap` or `max_misses_exceeded`.

### Fault sets

A fault set groups faults that one statement switches on and off together, and the pod puts back what they changed.
Declare the sets at the top of the function, after `with setup():` and `with safe_state():`, and before the body:

```python
def brownout_test(bp):
    with setup():
        bp.can.start(500_000)
    with fault_set("bad_link"):           # nothing runs here: the set is only declared
        bp.gpio("READY").low()
        bp.sensor.fault("env", "no_response")
        bp.can.fault(0x100, "skip")
    try:
        sleep(10 * ms)
        fault_on("bad_link")               # all three actions, in this order
        bp.gpio("RESET").wait_for("rising", timeout=200 * ms)
        if fault_active("bad_link"):
            fault_off("bad_link")          # the restores, in reverse order
    finally:
        fault_off("bad_link")
```

A set holds at most 8 actions, the sets 16 together, and a program at most 4 sets, each with a name of 1 to 15
characters. Its actions are `bp.gpio(pin)` `high`, `low`, `set`, `open_drain`, `input` and
`release`, `bp.sensor.fault` and `bp.can.fault`, with their usual arguments. `fault_on("name")` runs the set's actions, `fault_off("name")` their restores, in reverse order:

| Action | Restore |
|--------|---------|
| a `bp.gpio(pin)` write | the pin back to its state before the run's first write to it: the last write `setup()` made, else as the run found it |
| `bp.sensor.fault(instance, ...)` | `bp.sensor.fault_clear(instance)` |
| `bp.can.fault(id, action, ...)` | `bp.can.fault_remove(id, action, ext)`: the rules with that id, ext and action |

`fault_on` and `fault_off` are statements of the body, of a task and of `finally`; `safe_state` may switch a set
off but not on. Switching a set that is already on (or off) does nothing and counts as a `noop`. Every set still on
is switched off when the body ends, after `safe_state` when it ran, and before `finally`, so `finally` sees the
bench without the faults; a set `finally` switches on again is switched off at the run's end.
`fault_active("name")` is true while the set is on: a condition of `if` and `while` in the body and the tasks.

A set's `bp.gpio` actions and restores run bounded, like the body's GPIO steps. Its `bp.sensor.fault` and
`bp.can.fault` actions run best effort, as they do in the body: each takes a few hundred microseconds, and a
`monitor` running meanwhile samples late (`slipped`); the switch's `took_us` says how long. Monitors stop
when the body ends, so the switch-off at the body's end and `safe_state` do not count against them.

A set can also switch itself, from conditions the pod samples during the body:

```python
with fault_set("stuck_low", when=bp.adc_read("ext") > 1.5, until=bp.gpio("ACK").read() == 1,
               duration=5 * ms, every=500 * us, confirm=2):
    bp.gpio("READY").low()
```

| Argument | Meaning |
|----------|---------|
| `when` | switches the set on the first time the condition holds (`confirm` samples in a row) while the set is off. It switches once a run; `fault_on` still switches it again |
| `until` | switches the set off each time the condition holds while the set is on |
| `duration` | the set switches off this long after each switch-on, from any source (up to an hour) |
| `every`, `confirm` | the conditions' sample period and the samples in a row that count, as for [`monitor`](#safety-safe-state-monitors-link-loss): GPIO reads every 50 us or more (default 100 us), ADC reads every 500 us or more (default 1 ms), `confirm` 1 to 16 |

`when` and `until` take the conditions a monitor takes: reads of `bp.gpio(pin).read()` and `bp.adc_read(source)`
(at most two) with comparisons, `and`, `or`. Each is a monitor: together with the `monitor()` statements a program
has at most 4, within the same load budget, and they sample while the body runs. A switch from a condition comes one
sample period (or `confirm` periods) after the condition starts to hold, plus the switch itself; `duration` is timed by the
executor and counts during the body. CAN frames (`can_frame(...)`) and `repeat=True` come later (`BP0099`).

`when` and `until` may also be an edge on an LA pin, `rising(pin)`, `falling(pin)` or `edge(pin)` (either), with
gateware 71 or later:

```python
with fault_set("glitch", when=rising("ACK"), duration=200 * us):
    bp.gpio("READY").low()
```

The gateware runs the set's bounded actions itself on the edge (the FPGA's edge latch replays them, like a hard
step), so the switch comes a few FPGA clocks after the edge whatever the MCU is doing; the set's other actions
(`bp.sensor.fault`, `bp.can.fault`) run when the executor sees the latch, within about 50 us. `until` on an edge
replays the restores the same way. The set's first GPIO write changes its pin 1.33 us after the edge (32 FPGA clocks at
24 MHz: the input synchronizer, the replay start and the 3-byte frame at 8 clocks a byte); each frame before it in the
set adds (bytes + 2) x 8 clocks, 1.67 us for another GPIO write. `duration=` switches the set off from the edge's
timestamp, also hard: the set's restores are armed after the switch-on, and the strobe replays them when the
duration ends (the switch-off says `"level":"hard"`, without `"edge"`). The duration counts from the edge, so a
deferred switch-on shortens the pin's low time by the deferral. A switch-off before that (`fault_off`, an
`until=` sample) drops the armed restores. If the strobe cannot fire in time, the restores run from the executor
(about 20 us late). The switch's `t_us` is the edge's FPGA timestamp. The pin may be one a set or the
body drives (a loopback), but not the run's `trigger_out` or `mark_steps` pin. `every` and `confirm` do not apply to
an edge.

The pod has one edge latch and one arm buffer, and a set switched by an edge holds both for the whole body:

* a program has at most one such set (`BP0116`, reason `latch_in_use`);
* no step of the run runs hard: `require="hard"` is refused with `BP0110` `seq_schedule_conflict`, resource
  `latch_in_use`, and the body's steps run bounded;
* `bp.wait_for` on an edge and the run's `start_on` are refused with `BP0113` `seq_wait_unavailable`, reason
  `latch_in_use`.

The body's bounded FPGA steps still run while the latch is armed. An edge that comes while one of them holds the
FPGA's link is latched and replayed right after it, a few microseconds late; the switch then says
`"deferred":true` with `"level":"bounded"` (else `"level":"hard"`), and its `t_us` is still the edge's.
Older gateware refuses an edge-switched set with `BP0116` reason `gateware`.

The body and the tasks must not drive a set's pins themselves: a step that writes one is refused before the run
with `BP0114` `seq_resource_shared`, as two tasks on one pin are. They may read them. A set that cannot run is
refused with `BP0116` `seq_fault_set_unavailable` and a reason: `too_many`, `action` (a call that is not a fault
action, or a wait, condition or assignment in the block), `restore` (a pin the set cannot put back),
`latch_in_use` (a second set switched by an edge) or `gateware` (an edge-switched set on gateware older than 71).

New calls: `bp.can.fault(id, action, byte=0, xor=255, count=0, every=1, ext=False, mask=None)`,
`bp.can.fault_remove(id, action, ext=False)` and `bp.can.fault_clear()` ([`can_fault`](#can_fault--fault-injection)),
also outside a set, in `setup()` and the body.

**Result.** `fault_sets` (only when the program has sets): per set `name`, `line`, `duration_us` (with `duration`),
`switches` (the first 8: `on`, `source` (`"step"`, `"when"`, `"until"`, `"duration"`, or `"end"` for the switch-off at
the body's end), `t_us` from t0, `step`, `task` when a task switched it, and `took_us`, how long the switch's
actions or restores took; a switch from an edge adds `"edge":true`, `level` and, when a bounded step held the link,
`"deferred":true`), `switch_count` (all switches) and
`noop`. A `when` or `until` is listed in `monitors` with `"on_fail":"fault_set"`, `"switch":"when"` or `"until"`, the
set's name, and `first_violation_us` the sample that first switched it. A sample that may switch its set waits until
the switch also fits before the next timed step's window. A set's GPIO actions and restores run bounded also on a
pin the body reads. The set's actions and restores are in `steps` with
`"sec":"fault_set"`, with their times. Programs with sets are format version 4.

Feature `sequence_faults` (rev 39).

### Capture during a run

The run option `capture` records LA channels, and the ADC if asked, while the sequence runs: from `pre_us`
before t0 to `post_us` after the body's last step, on the same clock as the steps. The result tells where t0
falls in the samples, so a step's `effect_us` can be found in them. With control flow the window covers the
body's longest path: every iteration of a `for` loop, and a `with deadline(T):` block for its whole `T` (a
`while` loop inside it may run that long). A `fault_on`/`fault_off` in the body counts as a step, and a
switch on of a set with `duration=` extends the window by that duration (firmware 4.1.3 and later). Without a `rate_hz` the rate then stays at 1 MS/s or faster, as
for a body with waits: when the window is longer than the memory holds, the capture is cut short
(`capture.error`) rather than slowed down.

```json
{"cmd":"sequence","op":"run","capture":{"la":[1,2,6],"rate_hz":12000000,"pre_us":100,"post_us":1000,
 "adc":{"source":"ext","rate_hz":400000}}}
```

| Field | Value | Default |
|-------|-------|---------|
| `la` | the LA channels to look at: numbers, `"LA5"` or wiring names. The capture records all 14 channels (one 16-bit word a sample, bit `n-1` is LA`n`); the list says which ones the run is about. | none |
| `rate_hz` | the LA sample rate: 24 MHz divided by a whole number, at most 12 MS/s | the fastest rate whose memory holds the whole window |
| `pre_us` | how long before t0 the capture starts, 0 to 1 000 000 | 100 |
| `post_us` | how long after the body's last step it goes on, 0 to 10 000 000 | 1000 |
| `adc` | `{"source": "ext", "rate_hz": 400000}`, a source (`"ext"`), or `true` (as routed). `source` is `ext`, `cal1`, `cal2` or `current_in`; the pod routes it and waits 20 ms before t0. Omitting `rate_hz` selects 400 kS/s. The maximum request is 444444 S/s from v75 and 400000 S/s on older images. | no ADC |
| `power` | Optional metered supply, `"5v"` or `"external"`. Requires `sequence_power_capture`. | off |

`la` or `adc` must be there. The object is at most 191 bytes.

**UART and supply current.** Include the DUT's TX line (pod RX) in `la`. Decode its recorded
levels after the run using the UART baud and framing, with the same t0 and FPGA rate correction
as other LA signals. This works alongside `uart.wait_for`. Its match time records when the
executor observed the pattern. The waveform shows when the bits arrived.

With `capture.power` the pod reserves the monitor before starting and returns the rail in
`capture.power`. Read the existing chunked profile on a stream connection after the run,
using its ID, for example `{"cmd":"power_profile","action":"stop","run_id":17}`.
A mismatched ID cannot stop another profile. The last chunk has `stats.run_id` and signed
`stats.start_us`. Add `start_us` to each `t_us` to get microseconds from the original body t0.
These are MCU register read times. Apply the FPGA clock correction only to the LA and ADC.
Read back before starting another profile. An active or unread profile blocks a new sequence
power capture. An ordinary `power_profile stop` can recover it if the client disconnects.

The monitor targets 200 Hz. Each executor yield can read at most one register with a 750 µs
polling budget in place of the idle tick. The voltage refresh runs about every 10 ms when
there is room. An interval in which another transfer has the monitor's bus is skipped. Shunt
readings retain the latest voltage. Gaps are expected during dense
steps and short waits. Check timestamps and sample count before inferring event order.
The first 2048 readings are kept without binning. The time limit, a full buffer or a failed
read stops sampling and sets `stats.truncated`. The monitor is restored after the run.
Power capture does not switch the supply. It is separate from ADC `current_in`.

How it runs:

* Before t0 (with interrupts on) the pod routes the ADC source, names the PSRAM regions, writes the ADC
  region's no-write marker and hands the PSRAM bus to the iCE40.
* The capture command (`CMD_CAPTURE`, the same as `capture_dual`'s) is a write of its own, planned like a
  bounded step: masked (about 28 us with the 5 us guard) and timed so that LA sample 0 is `pre_us` before t0.
  It comes before every other window of the body; when the trigger or the first step is too close to t0 for
  that, the pod starts the capture earlier and the result's `pre_us` says how much.
* The capture ends by itself after the planned number of samples: `post_us` after the planned end of the
  body's last step (its change plus the time its resource stays busy: a step train, or a stimulus playing its program), or when the
  sample memory for that rate is full. The body's steps do not wait for it. After `finally` the pod waits
  for the end and puts the samples where `capture_read` finds them.
* The run's result gets a `capture` object; the run's `ok` and `status` do not depend on it.

Planned against the memory, before anything moves:

| LA rate | Samples | Window |
|---------|---------|--------|
| 12 MS/s | 65 536 | 5.4 ms |
| 8 MS/s | 78 643 | 9.8 ms |
| 6 MS/s | 98 304 | 16.3 ms |
| 4.8 MS/s | 131 072 | 27.3 ms |
| 4 MS/s | 196 608 | 49.1 ms |
| 3 MS/s and below | 2 097 152 | 0.69 s at 3 MS/s, 2.1 s at 1 MS/s, 21 s at 100 kS/s |
| ADC, up to 444.4 kS/s from v75 | 2 097 152 | 5.2 s at 400 kS/s |

Above 3 MS/s the LA fills a burst buffer faster than it drains into the PSRAM, so the window is short; from
3 MS/s down a stream holds 2 097 152 samples (4 MB). The two streams and a resident DAC waveform share the
8 MB (a DAC waveform's memory comes off the capture's). Without `rate_hz` the pod picks the fastest LA rate
that holds the window. A window longer than the memory at the rate asked is not refused: the capture holds
the part from `pre_us` on and says `truncated` (reason `memory`).

Refused before anything moves, with `BP0112` (`seq_capture_unavailable`; `reason` says which):

| `reason` | When |
|----------|------|
| `rate` | the LA above 12 MS/s (a run's capture has no change capture), or above 8 MS/s with the ADC on gateware before v53; the ADC above 444444 S/s (400000 before v75) |
| `memory` | the memory at this rate does not reach t0 (`pre_us` is longer than the window the rate holds) |
| `bandwidth` | the streams together, with a DAC waveform playing from the PSRAM, are more than the PSRAM bus takes |
| `engine` | a capture, upload, DAC stream or loop holds the capture engine; or a step needs it: `adc_read` or `adc_range` in the body or `finally` (they can run in `setup`) |
| `gateware` | gateware before v40 |
| `board` | `adc` on a pod without the ADC (the digital board, or the analog module switched off) |

The result's `capture` object:

```json
"capture":{"la":[1,2,6],"la_rate_hz":12000000,"la_samples":25202,"la_t0_sample":1199.94,
 "adc_rate_hz":400000,"adc_samples":841,"adc_t0_sample":39.0313,"adc_source":"ext","adc_range":"normal",
 "pre_us":100,"post_us":1000,"start_us":-99.953,"stop_us":2002.422,"t0_uncertainty_ns":100,
 "truncated":false,"error":null}
```

| Field | Meaning |
|-------|---------|
| `la_rate_hz`, `adc_rate_hz` | the rates the capture ran at (24 MHz over a whole divider); `null` for a stream not captured |
| `la_samples`, `adc_samples` | the samples kept, what `capture_read` sends |
| `la_t0_sample`, `adc_t0_sample` | where t0 falls in each stream: a sample index with a fraction. A step whose `effect_us` is `e` (hard or bounded) is at sample `la_t0_sample + e * la_rate_hz / 1e6 * (1 + ppm / 1e6)`, with `ppm` from `timing.fpga.ppm`: the captures run on the FPGA's clock, the result's times on the sequence clock, tens of ppm apart (about 90 us after a 2 s wait). A run with a capture always has `timing.fpga`, also without hard steps |
| `pre_us` | how long before t0 LA sample 0 was planned (raised from the request when the start write needed the room) |
| `start_us`, `stop_us` | the start (the capture command's edge) and the last kept sample, from t0 |
| `t0_uncertainty_ns` | how well t0 is placed in the samples, see below |
| `adc_range` | the ADC range during the capture (`normal` or `low`), for scaling the counts |
| `truncated` | the capture holds less than the window: `error` says why |
| `error` | `null`, or `{"reason": ..., "message": ...}`: `memory` (the window was longer than the memory at that rate), `late` (the capture ended before the body's last step did: a best-effort step that took longer than planned; a stop a few us short of `post_us` is not late), `overflow` (the PSRAM could not keep up: nothing kept), `not_written` (the iCE40 did not write the ADC region: nothing kept), `timeout`, `aborted` (the run was aborted or timed out: the capture was stopped and holds the samples up to then), `arm` (the capture could not be armed at the run's start), `start` (its write timed out), `skipped` (the body did not run) |

A capture `error` also adds a fault with category `capture` to `faults`; like a `timing` fault it is a
warning: `ok` and `status` stay.

How t0 is placed: both streams sample on the 24 MHz clock from the capture command's edge. Sample `i` of a
stream with period `d` clocks is the pin (or the start of the ADC conversion) `d - 3 + i * d` clocks after
that edge, the same for the LA and the ADC (gateware v52 and later; before, the ADC's first conversion is up
to a period later). The pod times the edge with the sequence clock (TIM5, 4 ns): it starts the write early by
its latency, as for a bounded step, and adds how late the write really started (`late_ns`) to the plan, so
`la_t0_sample` moves with it. There is no FPGA timestamp of the edge. What is left is the write's latency
model and the edge being taken into the 24 MHz domain (2 to 4 clocks): `t0_uncertainty_ns` (100 ns, about one
sample at 12 MS/s). To measure it on a bench, add `trigger_out` on a captured channel: its pulse's rising
edge in the samples is t0 plus the trigger's `effect_us`.

Reading the samples: `capture_read` with `"offset":0` streams the run's capture like a `capture_dual`
read-back, the ADC samples first (counts, `adc_samples` of them) and then the LA words as `la_edges`, with
`adc_sample_rate_hz` and `la_sample_rate_hz` in the first packet. The SDK's `capture_correlated` reader
parses it. The samples stay until the next capture of any kind, or anything else that writes the PSRAM
(`capture_read` then says what wrote over them). The run's ADC routing stays as the capture left it.

While the capture records it holds the capture engine and the PSRAM bus: a body step whose command needs
them fails with the command's refusal, `BP0047` (`pod_busy`) for the capture engine or `BP0048`
(`storage_bus_busy`) for a command that runs code from the W25Q. The planner image (`seqp`) runs at prepare, before the arm, and
for the result, after the capture ended; nothing in between uses the W25Q.

`seq_plan` (the WASM planner) reports the plan's `capture` object: the same fields without the run's
(`la_samples` and `adc_samples` are the samples planned; `la_window_samples` and `adc_window_samples` are what
the whole window needs), for the newest gateware and no DAC waveform; the pod's own plan can lower the rate
or the depth.

<a id="capture-step"></a>
### Capture as a step

`bp.capture(...)` in the body records the same way as the run option, but around its own step: the window
counts from the step's planned time `T` instead of from t0 and the body's end.

```python
def alarm_latency(bp):
    try:
        bp.gpio("FAULT_IN").high()
        sleep(10 * ms)
        bp.capture(la=["ALARM", "LA6"], trigger=rising("ALARM"), pre=1 * ms, post=2 * ms, timeout=50 * ms)
        bp.gpio("FAULT_IN").low()
        sleep(60 * ms)
    finally:
        bp.gpio("FAULT_IN").low()
```

| Argument | Value | Default |
|----------|-------|---------|
| `la` | a list of LA channels: numbers, `"LA5"` or wiring names | none |
| `adc` | `True` (as routed) or a source: `"ext"`, `"cal1"`, `"cal2"`, `"current_in"` | no ADC |
| `rate_hz`, `adc_rate_hz` | the LA and ADC rates, as `rate_hz` above (at most 12 MS/s, 444444 S/s from v75 or 400000 S/s earlier) | the fastest LA rate that holds the window; ADC 400 kS/s |
| `pre`, `post` | seconds before and after (`1 * ms`): without a trigger the window is `[T - pre, T + post]`; with one, `post` after the edge and up to `pre` before it | 0, 1 ms |
| `trigger` | `rising(pin)`, `falling(pin)` or `edge(pin)` on the gateware's edge latch | none |
| `timeout` | with `trigger`: how long from `T` it waits for the edge (needed with `trigger`) | |
| `require_trigger` | `True`: no edge within `timeout` is a fault (category `capture_timeout`) | `False` |

`la` or `adc` must be there. Every value is known before the run.

- **No trigger:** it records `[T - pre, T + post]` and ends by itself. `pre` reaching before t0 is refused.
- **Trigger:** it records from `T` with the latch armed. At the edge `E` it stops at `E + post`; the window it
  keeps is `[max(T, E - pre), E + post]` (the samples run from `T`; `window_us` says which part is the window).
  No edge by `T + timeout`: it stops there with `"triggered": false`, a fault only with `require_trigger=True`.
  The pod polls the latch every 50 us (about 100 us after the body), and a poll due less than 20 us before a
  step waits until that step has run; the edge's time is the FPGA's timestamp (`exact`). The stop lands within
  about 0.1 ms of `E + post` (or of the timeout), also after the body has ended.
- **The start write** is planned like the run option's (masked, about 28 us): at its time between the body's
  windows, earlier when one is in the way, or before t0 (the body's lead) when `T` is near t0.
- The body's steps go on while it records (they do not wait for it). After `finally` the pod waits for its end,
  and `capture_read` reads it as above.

Refused before anything moves, `BP0112` (`seq_capture_unavailable`) with these reasons besides the run option's:

| `reason` | When |
|----------|------|
| `one_capture` | a second `bp.capture()`, or the step with the run option `capture` |
| `memory` | the window (`pre + post`, or `timeout + post` with a trigger) does not fit the sample memory at the rate asked; the message names the rate that fits (`rate_hz=...`) |
| `pre_before_t0` | `pre` reaches before t0 |
| `anchor` | a wait or control flow before the step in the body, or `start_on` (its start is timed from t0; not yet) |
| `latch_in_use` | a trigger with an edge `bp.wait_for` after it, or an edge-switched fault set (one edge latch) |
| `engine` | `adc_read` or `adc_range` in the body or `finally`, or an ADC monitor (the capture engine is the capture's) |
| `schedule` | no room for the start write between the steps before the window |
| `args` | a channel or value out of range |

The compiler refuses it in `setup()`, `finally` and `safe_state()` (`SEQ_E_SYNTAX`), and inside an `if`, a loop, a
`with deadline` or a task, or after one (`SEQ_E_NOT_YET`); triggers other than an edge (`fault_active`, a sampled
condition, a CAN frame) are `SEQ_E_NOT_YET` for now.

The result's `capture` object is the run option's, with its times from t0 (`la_t0_sample` is where t0 would be,
negative when the capture starts later), plus `step`, `window_us` (`[from, to]`) and with a trigger
`trigger`: `{"kind":"rising","la":13,"timeout_us":50000,"triggered":true,"exact":true,"t_us":20012.5,"sample":21012}`
(`sample`: the edge's sample in the first stream, the LA's if captured). Programs with a capture step are
format version 6.

Feature `sequence_capture_step` (rev 42).

### Tasks

A task runs a block of the body on its own cursor, next to the body, with its own times:

```python
def heartbeat_and_boot(bp):
    bp.gpio("RESET").high()
    with task(name="heartbeat", join=True):
        for i in range(20):
            bp.gpio("HB").high()
            sleep(500 * us)
            bp.gpio("HB").low()
            sleep(500 * us)
    bp.wait_for(bp.gpio("READY").read() == 1, timeout=50 * ms)
    bp.gpio("START").pulse(100 * us)
```

**`with task(name="...", join=False):`** goes at the top level of the body (not in a loop, a branch or
another block), at most 3 a sequence. `name` (1 to 23 characters) names it in the result and in errors.
The task starts when the body reaches it; its times count from the body's t0 at that point, and `at()` in a
task counts from the task's start. The body goes on with the statement after the block at once. A task
holds what the body may hold (calls, sleeps, flow, waits), except `monitor()` (not yet) and `return` with a
value: `return` ends the task. Variables are shared with the body.

A task ends at its last step (`end: "done"`), or when the body ends: `join=True` makes the body's end (its
last step or a `return`) wait for the task; a task without it still running then is cancelled (`end:
"cancelled"`, the step that was next does not run). A fault in the body or a task (a failed check, a wait
timeout, a deadline fault, a step error) stops every cursor (`end: "failed"` for the task that faulted),
then the trip rules and `finally` run as without tasks. `mark_steps` cannot run with tasks yet.

The pod runs, among the body, the tasks and the monitors, the item that is due first (ties: the body, then
the tasks in source order). A cursor in a wait is parked: its polls run between the other cursors' steps.
Each cursor keeps its own t0: a wait or a late decision in a task moves only that task's later steps.

What two cursors may not share while both run (a task runs alongside the body's steps after it and
alongside the other tasks), checked before anything runs: `BP0114` (`seq_resource_shared`, with `step`,
`task`, `resource`, `other`, `other_task`, `other_line`).

| Resource (`resource`) | Rule |
|---|---|
| an LA pin it writes (`LA5`) | one cursor writes it; others may read it. An edge wait on a pin another cursor drives is `BP0113` (`seq_wait_unavailable`, `reason` `pin`) |
| `stepper`, `edge_latch`, `soft_uart`, `can_receive` | one cursor (`pulse`/`la_step`, an edge `wait_for`, `uart.wait_for`, `can.wait_for`) |
| `dac_path` | one cursor a DAC path (`dac_output`, `dac_stop` stops them all) |
| `routing`, `adc` | analog routing (`dac_output` without a level, `analog_path`, `adc_range`) not next to another cursor's `adc_read`; concurrent `adc_read`s use one source |
| `power_rail`, `current_out`, `nrst` | one cursor a rail, `current_out`, nRST |
| `spi`, `i2c`, `can`, `sensor` | one cursor the bus engine or the sensor calls (`can.write` from any cursor) |

Steps of two cursors with fixed times (no wait or decision before them in their cursor, nor before the
task in the body) are checked as one schedule: two bounded writes too close are `BP0110`
(`seq_schedule_conflict`) naming both steps and both cursors; `allow_overlap` runs them. A hard step that
would land where another cursor's step is planned runs bounded. A for loop counts with its first pass
here; its later passes, and steps after a wait or a decision, meet only at run time: `seq_plan` lists
the pairs that may (`conflicts_possible`), and `require` refuses them (`BP0111`, "may meet step N of
task X at run time"). At run time the later one waits; its result says `collided_with: {"task": 0,
"i": 12}` (task 0 is the body).

Result: a task's steps have `"task": N` (1 to 3, in source order) and `"sec": "body"`; times stay from the
body's first t0. `tasks` lists each task: `{"task":1,"name":"heartbeat","line":3,"start_us":12,
"end_us":20040,"end":"done"}`. `seq_plan` adds `task` to the steps, `tasks` (`start_us`, `end_us` of
the planned path, `join`, `anchored`) and `conflicts_possible` (`i`, `task`, `other`, `other_task`).
Feature `sequence_tasks` (rev 37).

<a id="stimulus"></a>
### Stimulus on an emulated sensor

`stimulus(target, *segments, repeat=False, name=None)` drives a param of a running sensor emulation over time,
from the step's planned time on. The target is `"instance.param"`, as `sensor_show` lists the params. The
segments are the ones a loaded stimulus takes (`sensor_stimulus`), as calls:

```python
def heat(bp):
    try:
        stimulus("env.temperature_c", hold(25, 100 * ms), ramp(25, 85, 1.0), name="warm")
        bp.wait_for(rising("ALERT"), timeout=2.0)
        stimulus("env.temperature_c", step(25))        # restarts the target: the ramp stops
        sleep(10 * ms)
        if stimulus_done("env.temperature_c"):
            bp.ping()
    finally:
        stimulus_stop("env.temperature_c")
```

| Segment | Arguments |
|---------|-----------|
| `hold(value, duration)` | the value for `duration` s |
| `step(value)` | the value from now on (no duration) |
| `ramp(start, end, duration)` | linear; `start=None` starts from the value it has |
| `sine(offset, amplitude, period, phase_deg, duration)` | |
| `saw(low, high, period, duration)` | |
| `pulse(low, high, period, duty, duration)` | `duty` 0 to 1 |
| `noise(mean, sigma, duration, seed=1)` | Gaussian; `mean=None` around the value it has |
| `data(times, values, interpolate="linear")` | two lists of the same length, times in s from the segment's start, never going back; `interpolate="step"` holds each value |
| `seg_repeat(count, *segments)` | the segments `count` times (nested up to 4 deep) |

Arguments may be given by name or position and must be known before the run (numbers, parameters, constants; not
reads). `repeat=True` repeats all segments until the run ends or the target is stopped; else the last value holds.
At most 4 stimuli in a sequence, 64 segments in a stimulus (a `seg_repeat` and its segments each count) and 256
data points in all. `data` takes two flat lists because the language has no nested lists.

A new `stimulus()` on a target stops the one running on it. `stimulus_stop(target)` stops it (the value holds); it
may also be in `finally` and `safe_state()`. `stimulus_done(target)` is 1 once the last stimulus started on the
target has passed its segments, else 0 (in conditions). `stimulus()` goes in the body or a task.

A sensor tick steps the stimuli: values update at least every 100 ms, faster for cheap sensors. The tick is an
executor item planned like a monitor's sample, which sets the values and runs the sensor manager's update of every
running instance (the register images, a fault's duration, a loaded stimulus). A value that did not change (a hold)
updates nothing. It also runs when the program calls `bp.sensor.stimulus_start` or `bp.sensor.fault` with a duration.
Its cost is measured on the pod before the run (each running instance's update, steady state) and planned x 1.25 plus
50 us: tens of us for a simple definition, a few ms for one that solves its raw codes (a BME280's three `solve()`s,
about 2.5 ms). Its period is the shortest of 10, 20, 25, 50 and 100 ms that keeps the tick at 25 % of the executor
(`tick_hz` 100, 50, 40, 20 or 10: a BME280 ticks at 50 Hz); a tick longer than 25 ms is refused (`BP0115`
`seq_monitor_unavailable` reason `load`). The tick's 25 % comes on top of the monitors' 40 %. A monitor waits out a
whole tick, so the tick must fit in every monitor's `every` with the monitor's own sample (reason `period`). The
tick's time does not count as a monitor gap, up to its planned cost. The tick starts at t0 and stops at the body's end.

Refusals before the run, `BP0117` `seq_stimulus_unavailable` with a reason: `target` (no running instance of that
name, or no such param), `segments` (a segment's numbers out of range or not known before the run, more than 64
segments or 256 points), `too_many` (more than 4 stimuli), `stim_loaded` (a loaded stimulus,
`sensor_stimulus_start`, drives that param now). The reasons for a DAC output are below.

The result has `sensor_tick` (`tick_hz` its rate, `ticks`, `slipped` ticks more than 50 us late, `max_slip_us`, `max_us` the
longest tick, `planned_us` its planned cost, `errors`)
and `stimuli`, one per `stimulus()`: `target`, `name`, `step`, `line`, `repeat`, `duration_us` (one pass),
`start_us`, `ticks`, `late_ticks` (ticks more than a period late), `stopped` (`"end"` it passed its segments,
`"step"` a `stimulus_stop`, `"restart"` another stimulus on the target, `"run_end"` still running at the body's end),
`stop_us` and `last` (the last value set); one that never started says `"started":false`. Programs with a stimulus
are format version 5.

Feature `sequence_stimulus` (rev 40).

<a id="stimulus-dac"></a>
### Stimulus on a DAC output

`stimulus(output, *segments, repeat=False, name=None, rate=None)` with `output` one of `"3v3"`, `"5v"`, `"12v"`
or `"cal1"` plays the segments on that DAC output (analog v3r2 module or later). The pod renders them into the
DAC's waveform memory (2048 samples) before the run, and the stimulus's step starts the waveform at its planned
time, like a bounded call. The segments, `repeat=` and `name=` are the ones above.

```python
def sweep(bp):
    with setup():
        bp.dac_output("cal1", 0)                            # routes cal1 (and sets the level it starts from)
    try:
        stimulus("cal1", ramp(0, 1.5, 10 * ms), hold(1.5, 2 * ms))
        sleep(5 * ms)
        v = bp.adc_read("cal1")                             # the ramp, about halfway
        sleep(20 * ms)
    finally:
        stimulus_stop("cal1")
```

- **Rate:** the fastest rate that holds the whole program in the waveform memory, at most `rate=` (samples per
  second, known before the run) and at most the DAC's own limit (about 600 kS/s). A program that ends gets 2048 -
  41 samples; one with `repeat=True` loops one pass of 2048 samples or fewer. The result has the rate it played at.
- **Resolution:** the program is refused when it does not fit at the slowest rate (731 S/s, so about 2.7 s for a
  program that ends), or when a part is too fast for the rate: a ramp needs 8 samples, a sine's or saw's period 16,
  a pulse's high and low part 2 each. The error says the longest program that fits.
- **End:** when the program ends, the DAC holds its last value (written at that time by the executor).
  `stimulus_stop(output)` and the body's end stop the waveform and hold the level it was playing; `bp.dac_stop()`
  stops it as it stops any waveform. `stimulus_done(output)` works as above.
- **One at a time:** a sequence has one stimulus on a DAC output (the DAC plays one waveform). The output must be
  routed before the stimulus, by `bp.dac_output(output, v)` in `setup()`, before the run, or earlier in the body.
  While the stimulus can play, nothing else may move the DAC: `bp.dac_output`, `bp.analog_path`, `bp.current_out`,
  `bp.adc_range`, `bp.fpga_image` and the calibration are refused after it in the body, in a task, in a fault set or
  a monitor (`BP0114` `seq_resource_shared`, resource `dac_path`), and so is `max_duration` on the DAC or the
  4-20 mA output. They are fine before it, in `finally` and in `safe_state()`.

Refusals before the run, `BP0117` `seq_stimulus_unavailable` with a reason: `target` (an unknown output, the output
not routed, a level outside the DAC limits, the analog module off, no DAC8554 or gateware without DAC_CTRL),
`resolution` (see above), `engine_busy` (a second stimulus on a DAC output, or a DAC waveform or control loop
playing when the run is prepared: `bp.dac_stop()` first; loading the sequence's code from the W25Q stops a waveform
left playing, and that counts as playing until `dac_stop`, `dac_output` or another waveform sets the DAC), `segments` (as above, or `rate=` not a number known
before the run).

The entry in `stimuli` has `dac` (`rate_hz`, `samples` in the waveform memory, `program_samples` of them the
program's), no `ticks`, `stopped` as above plus `"dac_stop"`, `end_late_us` (the end's or stop's level write after
its time) and `last` (the level it ended on). A stimulus on a DAC output alone runs no sensor tick.

Feature `sequence_stimulus_dac` (rev 41).

### Timelines

A timeline runs commands the host sends while the run goes on, each at its own time on the pod's clock:
the host decides what comes next (from a test's logic, a log, a model) and the pod keeps the times. The
SDK's `bp.timeline()` block does all of this; the protocol is below for other clients.

The program is the wrapper: its setup, `safe_state` and `finally`, with an empty body (`try: pass`). Run
it with `timeline`, `async: true` and `link_timeout_ms` (required: the host's polls are the heartbeat):

```json
{"cmd":"sequence","op":"run","async":true,"link_timeout_ms":2000,"stop_on":["step_error"],
 "timeline":{"lead_us":50000,"report":"faults"}}
```

```json
{"status":"ok","data":{"started":true,"run_id":12,"status":"running",
 "timeline":{"epoch_us":81234567,"now_us":81240012,"depth":32,"batch_max":5}}}
```

`epoch_us` is the pod's uptime clock (microseconds) at the run's clock zero: a command's time `t_ns` counts
from it. `{"cmd":"sequence","op":"clock"}` samples the uptime clock at any time (`now_us`, and the run's
`run_id`, 0 when none runs): the host maps its own clock onto the pod's with a few of them. `report`:
`"faults"` (default) reports reads and failures, `"all"` every command. `stop_on` lists the fault
categories that stop the timeline (`step_error`, `timing`); a failed command in another category is
reported and the rest run. Use the returned `depth` as the queue limit. With enough heap and
request space, `report: "faults"` allows 64 queued commands. Otherwise the pod provides 32 slots,
or 16 on a short heap. Below that it refuses the run with `BP0103`. Reporting every item keeps
the 32-slot maximum so the client can drain the results frequently.

For dense streams with a long lead, a client can request `"depth":256` inside `timeline` with
`"report":"faults"`. This reserves about 80 KiB more than the 64-slot queue. The pod checks
available heap and request space and falls back to the normal depths if necessary. Older
firmware can ignore the hint. A slot is one command, so at 1 kHz even a full 256-slot queue
covers only about a quarter second. The lead and link timeout still apply. The 256-slot queue advertises eight commands per
push to refill quickly after host pauses. Smaller queues advertise five.

**`tl_push`** queues commands, up to 8 in one push; `batch_max` is the push size the pod serves best between
queued commands, so send that many and keep up to two pushes in flight:

```json
{"cmd":"sequence","op":"tl_push","run_id":12,"items":[
  {"n":1,"t_ns":20000000,"bi":"gpio.high","req":{"cmd":"gpio","la":2,"mode":"output","level":1}},
  {"n":2,"t_ns":25000000,"bi":"adc_read","req":{"cmd":"adc_read","source":"ext"}}]}
```

```json
{"status":"ok","data":{"refused":[],"acc":2,"free":30,"now_us":81241020,"state":"open","plan_us":310}}
```

`n` numbers the commands from 1 without gaps; `t_ns` is a multiple of 4 and never decreases; `bi` names the
built-in (the table below) and `req` is its command, as the built-in sends it. Each command is checked when
it arrives (the built-in, its constant members, the gates): a refused one is listed in `refused`
(`{"n","code","name","message"}`), counts as a `step_error`, and does not run. A push sent again is
ignored (`acc` says the last `n` taken). `plan_us` is the pod's time to check and plan the push. `tl_push` and `tl_poll` replies also have
`pod`: `{"xip_us","reused","op_us","srv_est_us","served"}` (the op's code session start and whether it reused
the code in RAM, the op's time, the pod's estimate for answering a command between queued ones, and how many it
answered so far; in a `tl_push` reply also `gate_us` and `split_us`, the parts of `plan_us` spent in the gates and in
planning the commands' hardware writes; `srv_est_short_us`: `srv_est_us` for short commands such as `clock` and
`tl_poll`; `srv_parts_us`: the slowest answer between items, before it, taking it off the
queue and handling it; `busy`, `busy_kind` and `busy_head`: how often other work came first, its kind and its first
bytes), for diagnosing a timeline that falls behind. A command that repeats one of
the two before it (a pin toggled high, low, high) is planned faster: send each command's `req` as compact JSON with
`cmd` first, as the SDK does. The pod
answers a push between two queued commands only where it fits, so a push of fewer commands fits closer ones. Over the
cloud command channel a push carries at most 8 commands (a cloud command is at most 1280 bytes) and the pod answers
one cloud command at a time, so a timeline runs about 40 commands a second there (one push a round trip of about
0.2 s); use USB or the LAN for denser timelines. Refused whole, nothing queued: a skipped `n` (`BP0119`
`seq_timeline_gap`, with `n`, `expected`), more new commands than `free` (`BP0120` `seq_timeline_full`),
a decreasing `t_ns` (`BP0102`), a push after the timeline stopped (`BP0118` `seq_timeline_stopped`, with
`reason`). A command whose time has passed when it arrives runs at once: a `timing` fault with
`late_arrival` (its only fault for running late). Setup-only built-ins (`set_la_voltage`, waits) cannot be queued (`BP0101`).
Two bounded commands with the same `t_ns` on the FPGA link run one after the other, as a sequence's calls with no
`sleep` between them: the second moves after the first's window (firmware 4.1.3 and later). A bounded command at
another time that comes too soon after the one before it runs late; the push says so at once with a `timing` fault
that has `collided_with` (the earlier command's `n`) and the expected `late_us`.

A command runs bounded when the pod can plan its write as in a sequence's body ([Timing levels](#timing-levels):
`gpio`, `la_step`, `dac_output`, `adc_read`, the bus transfers, `target_power`, `can.write`): it is planned on the
pin table as the queued commands before it leave it, so a GPIO write on a pin a queued step train still drives is
refused at push like the handler would refuse it then. Otherwise it runs best effort (sensor faults always do on a
timeline). A command that comes too close behind the one before it on the same resource is not checked at push:
it runs late (a `timing` fault). `level` in `tl_poll` says how each ran; a bounded read's `data` has the read
value only (`{"mv":1500,"uv":1500000}`, `{"levels":5}`), a best-effort read's the handler's reply.

**`tl_poll`** `{"run_id":12,"ack":0}` returns what happened after record `ack` (the highest `o` read so far)
and frees what is acked:

```json
{"status":"ok","data":{"now_us":81266001,"done":2,
 "out":[{"o":3,"n":2,"ok":true,"issued_ns":25001200,"late_ns":1200,"level":"best_effort",
         "data":{"source":"ext","mv":1500.2,"uv":1500213}}],
 "faults":[],"more":false,"state":"open","reason":"","lost":0,"skipped":0}}
```

`done` is the last `n` that ran. `out` has reads (their reply's `data`), failed commands (`ok` false,
`code`) and, with `report: "all"`, every command. `faults`: `{"o","cat","n","code","message"}`, with
`late_us` (and `late_arrival`, `collided_with` or `guarantee_broken`) for `timing`. `o` increases across both lists but
skips numbers; ack the highest one read. `more` says the reply was full. `lost` counts records dropped because the host did not poll (the run goes on),
`skipped` the queued commands a stop dropped. `state`: `open`, `stopped` (a fault, a trip or
`tl_close` without drain) or `done`; `reason`: `fault <cat>`, `link`, `abort`, `timeout`, `monitor "<name>"` (or
`monitor (line N)` for a monitor without a name; `monitor` before firmware 4.1.3), `max_misses`, `closed`.

**`tl_close`** `{"run_id":12,"drain":true}`: the queued commands run, then `finally`, and the run ends
`done`. `drain: false` drops them and aborts (`safe_state`, `finally`). The result is read with `result` as
for any run. A lost link, `abort`, the run's `timeout_s` and `max_misses` trip a timeline as any run: the
queue is dropped, then `safe_state` and `finally`. `clock`, `tl_push`, `tl_poll` and `tl_close` are
answered between the run's steps, like `status`.

Not on a timeline: `capture`, `start_on`, `trigger_out`, `mark_steps` (`BP0099`, with `line` 0). A missing
or wrong open option (`timeline` not an object, `async` not true, no `link_timeout_ms`, `report` other than
`faults` or `all`, `stop_on` not a list) is `BP0121` (`seq_timeline_option`, with `option` and `detail`);
nothing ran. `timeline` is read as the request's own key: the same name inside `args` or another object
does not open one, and `"timeline": null` is no timeline. Item numbers (`n`, `expected`, a `BP0102`'s
`step`) are reported in full past 32767. Monitors and tasks: see
the next section (rev 44; firmware with rev 43 only refuses them, `BP0099`). Feature `sequence_timeline` (rev 43).

#### A guard: monitors and tasks on a timeline

A timeline's program may have monitors and tasks (the SDK builds them from its `guard=` function). Monitors
start at the body's start and sample on their own schedule until the queue has drained at `tl_close` (or a trip);
a queued command comes first when both are due, so a dense timeline shows up as monitor slip. Tasks start when
the timeline opens and run next to the queued commands. At a drained `tl_close`, a task still running is cancelled
(`end: "cancelled"`), or waited for with `join=True`; then `finally` runs.

A queued command that uses a pin or a resource (a bus, the DAC path, the ADC, a rail, the stepper) that a running
task's steps use is refused at push with `seq_resource_shared` (`BP0114`), with the task's step:

```json
{"n":1,"code":"BP0114","name":"seq_resource_shared","message":"command 1 and task \"hb\" (line 4) both use LA8; the task runs next to every command","task":"hb","resource":"LA8","line":4}
```

A command's time is not checked against a task step's: when they meet, the later one runs late (a `timing`
fault).

A monitor with `on_fail: "safe_state"` or `"abort"` trips the run: the queue is dropped (`skipped`), the tasks are
cancelled, then `safe_state` (for `"safe_state"`) and `finally`. The timeline stops with reason `monitor`
(`tl_push` answers `BP0118`). With `on_fail: "fault"` it stops when `stop_on` has `monitor` (reason
`fault monitor`), else the run goes on. A monitor's or a task's fault goes out once, through `tl_poll`'s
`faults`, with `line` (the program's), `m` (the monitor's index) or `task`, and no `n`:

```json
{"o":2,"cat":"monitor","line":5,"m":0,"code":"","message":"a monitor's condition was not met"}
```

`cat` is `monitor`, or for a task's step `step_error`, `check`, `fail`, `wait_timeout` or `deadline`. The run's
result leaves these out of its `faults` (it has the rest: `safe_state` and `finally` steps, `connection`), and
has `monitors`, `safe_state` and `tasks` as for any run. Feature `sequence_timeline_guard` (rev 44).

### Commands a sequence can call

The table is `stm32h563/seq/builtins.toml`; `seq/builtins.json` is the same for the SDKs. A call becomes
exactly one JSON command, shown in the second column. Class `S` runs only in `setup()`, class `W` only in the
timed body.

| Call | Command | Class | Returns |
|------|---------|-------|---------|
| `gpio.high(pin)` | `gpio` | F | none |
| `gpio.low(pin)` | `gpio` | F | none |
| `gpio.set(pin, level)` | `gpio` | F | none |
| `gpio.open_drain(pin, level?)` | `gpio` | F | none |
| `gpio.input(pin)` | `gpio` | F | none |
| `gpio.release(pin)` | `gpio` | F | none |
| `gpio.read(pin)` | `gpio` | R | value |
| `gpio.pulse(pin, width, count?)` | `la_step` | F | none |
| `la_step(la, steps, delay, dir_la?, direction?)` | `la_step` | F | none |
| `trigger_out(pin, pulse?, polarity?, level?)` | `gpio` (a pulse runs as `la_step`) | F | none |
| `wait_for(pin, edge?, timeout)` | none: the executor waits ([Waiting for an edge](#waiting-for-an-edge)) | W | none |
| `pull(pin, direction)` | `la_pull` | F | reply |
| `la_dir(pin, dir)` | `la_dir` | F | none |
| `set_la_voltage(voltage)` | `la_voltage` | S | none |
| `power_on(rail, delay?)` | `target_power` | P | none |
| `power_off(rail, delay?)` | `target_power` | P | none |

| `power_status()` | `power_status` | R | reply |
| `target_status()` | `target_status` | R | reply |
| `reset_target(pulse?)` | `nrst` | P | none |
| `set_reset(asserted)` | `nrst` | P | none |
| `analog_path(path, range?)` | `analog_path` | F | none |
| `dac_output(path, volts?)` | `dac_out` | F | none |
| `dac_stop()` | `dac_stop` | F | none |
| `current_out(current)` | `current_out` | F | none |
| `adc_read(source?, range?)` | `adc_read` | R | value |
| `adc_range(range)` | `adc_range` | F | none |
| `can.start(bitrate?, mode?, term?, data_bitrate?)` | `can_start` | B | none |
| `can.write(id, data?, ext?, rtr?, fd?, brs?)` | `can_write` | B | none |
| `can.read(max_frames?)` | `can_read` | R | reply |
| `can.status()` | `can_status` | R | reply |
| `can.term(on)` | `can_term` | F | none |
| `can.respond(match_id, reply_id, reply_data?, match_ext?, reply_ext?)` | `can_respond` | B | none |
| `can.fault(id, action, byte?, xor?, count?, every?, ext?, mask?)` | `can_fault` | B | none |
| `can.fault_remove(id, action, ext?)` | `can_fault` (`"remove":true`) | B | none |
| `can.fault_clear()` | `can_fault` (`"clear":true`) | B | none |
| `can.respond_clear()` | `can_respond` | B | none |
| `can.stop()` | `can_stop` | B | none |
| `spi.start(sck, mosi, miso, cs, clock?, mode?)` | `spi_start` | B | none |
| `spi.stop()` | `spi_stop` | B | none |
| `spi.xfer(tx)` | `spi_xfer` | B | reply |
| `i2c.start(sda, scl, clock?, pullups?)` | `i2c_start` | B | none |
| `i2c.stop()` | `i2c_stop` | B | none |
| `i2c.write(addr, data)` | `i2c_xfer` | B | reply |
| `i2c.read(addr, count)` | `i2c_xfer` | R | reply |
| `i2c.write_read(addr, data, count)` | `i2c_xfer` | R | reply |
| `i2c.scan()` | `i2c_scan` | R | reply |
| `sensor.fault(instance, type, duration?)` | `sensor_fault` | F | none |
| `sensor.set(instance, param, value)` | `sensor_set` | F | none |
| `sensor.stimulus_start(at?)` | `sensor_stimulus_start` | F | none |
| `sensor.stimulus_stop()` | `sensor_stimulus_stop` | F | none |
| `sensor.fault_clear(instance)` | `sensor_fault_clear` | F | none |
| `sensor.stop(instance)` | `sensor_stop` | F | none |
| `ping()` | `ping` | R | none |
| `fpga_image(image)` | `fpga_image` | S | none |
| `calibration()` | `calibrate` | S | reply |

`rail` may also be given as `supply=` (the SDK's and the wiring profile's word); messages call it `supply`.

Not available in a sequence (they take several round trips, stream data or change host state):

| Call | Reason |
|------|--------|
| `flash` | flashing runs for seconds and is a setup task: run it before the sequence |
| `open_uart` | the UART bridge switches the connection into a raw byte stream, which a sequence cannot carry yet |
| `capture_adc` | captures stream their samples; measured runs with a capture come in a later release |
| `capture_la` | captures stream their samples; measured runs with a capture come in a later release |
| `capture_uart` | captures stream their samples; measured runs with a capture come in a later release |
| `replay` | waveform playback streams its samples from the host |
| `generate` | waveform generation has too many parameters for one call yet; start it before the sequence |
| `wait_for_level` | the SDK polls this from the host; on the pod use bp.wait_for(rising(pin), timeout=...) |
| `set_wiring` | the wiring profile is host-side state; load it before the sequence |
| `expansion` | the GPIO expander runs several commands per call; use the pins it exposes before the sequence |
| `measure_power` | power measurements stream samples over the connection |
| `power_profile` | power profiles stream samples over the connection |
| `usb_flash` | flashing runs for seconds and is a setup task: run it before the sequence |
| `prog_flash` | flashing runs for seconds and is a setup task: run it before the sequence |

## Device Identity (Ed25519)

Each unit owns a stable **Ed25519 keypair** that serves as its device identity. The private key is generated on the device the first time it boots (seeded from the STM32 hardware TRNG) and persisted to a dedicated flash sector. It survives firmware updates and `wifi_clear`/`cloud_clear`. The device only ever **signs**; the private key never leaves the unit.

The firmware never replaces the key on its own. The one way to erase it and make a new one is [`identity_wipe`](#identity_wipe--erase-the-device-key-usb-link-only) over the USB link (physical presence), after which the pod must be registered again. Up to firmware 3.10.13 it was the USB console's `identity-wipe <short id>`, and the JSON command was always refused.

Two operations are exposed: fetch the **public key** (the identifier), and produce a **proof of possession** — a signature over a caller-supplied nonce that proves the unit holds the private key matching that public key.

### `identity_wipe` — erase the device key (USB link only)

```json
{"cmd":"identity_wipe","confirm":"a1b2c3"}
→ {"status":"ok","data":{"short_id":"d4e5f6"}}
```

`confirm` is the current short id (the six hex digits of `benchpod-a1b2c3`, from
`identity_public`), or `unknown` when the pod has no identity, so a command meant for another pod
fails. The pod erases the identity sector, makes a new key, replies with the new short id and logs
in to the cloud again; the server needs the pod registered again. It runs only on a connection over
the [USB network adapter](usb-serial-interface.md#usb-network-adapter): Ethernet, Wi-Fi and the
cloud get `BP0043` (`setting_device_only`, setting `identity_wipe`). A wrong token gets
`identity_wipe: <why>` with the token to use.

### Encoding of binary fields

All binary values — the public key, the nonce you send, and the signature returned — are **base64url without padding** (RFC 4648 §5; alphabet `A–Z a–z 0–9 - _`, no `=`).

| Field | Raw size | base64url length |
|---|---|---|
| Public key | 32 bytes | 43 chars |
| Signature | 64 bytes | 86 chars |
| Nonce (input) | 1–128 bytes | up to ~171 chars |

Language notes:

- **Go:** encode/decode with `base64.RawURLEncoding`. Verify a proof of possession with stock `crypto/ed25519` — no extra dependencies — but verify over the domain-separated message, not the bare nonce: `ed25519.Verify(pub, append([]byte("benchpod-pop:v1\x00"), nonce...), sig)`. See [Standard, interoperable Ed25519](#standard-interoperable-ed25519).
- **Python:** `base64.urlsafe_b64encode(...).rstrip(b"=")` to send; to decode a returned value, re-pad to a multiple of 4 with `=` before `base64.urlsafe_b64decode(...)`.

### Standard, interoperable Ed25519

The signature is **RFC 8032 Ed25519 (SHA-512)** — the same scheme Go's `crypto/ed25519` and standard JWT/JOSE `EdDSA` verifiers expect. It is **not** an encrypted blob: Ed25519 cannot encrypt. The "proof of possession" is a detached signature that you verify against the public key. No nonce state is kept on the device — every `identity_pop` is independent, so the caller is responsible for nonce freshness/uniqueness.

**The signed message is domain-separated — verify over the prefixed message, not the bare nonce.** The device signs

```
"benchpod-pop:v1" || 0x00 || <decoded nonce bytes>
```

That is, the ASCII context string, a single NUL byte, then your nonce. The NUL separator keeps the encoding unambiguous. Cloud WebSocket authentication uses the same construction with the context `benchpod-ws-auth:v1`, which is what stops a LAN-obtained proof from being replayed as a cloud login (see [Security model](#security-model)). A verifier that passes the bare nonce to `ed25519.Verify` will always fail.

### `identity_public` — fetch the device public key

No parameters.

#### Request

```json
{"cmd":"identity_public"}
```

#### Response

```json
{"status":"ok","data":{"public":"ue5UfSsOAhQYZ332ELokjOI8-uyjcbrd1ic3Nmypvzk"}}
```

| Field | Type | Description |
|---|---|---|
| `public` | string | The device Ed25519 public key, base64url (43 chars, decodes to 32 bytes) |

The same key is also printed on the UART debug console at boot (`[id] device public key (ed25519): …`).

### `identity_pop` — proof of possession

Sign a caller-supplied nonce with the device private key and return the signature.

#### Request

```json
{"cmd":"identity_pop","nonce":"<base64url-nonce>"}
```

| Field | Type | Required | Description |
|---|---|---|---|
| `nonce` | string | yes | Random challenge, base64url-encoded. Decoded length must be 1–128 bytes. |

#### Response

```json
{"status":"ok","data":{"signature":"hZ8…(86 chars)…Qq"}}
```

| Field | Type | Description |
|---|---|---|
| `signature` | string | Ed25519 signature over `"benchpod-pop:v1" \|\| 0x00 \|\| <decoded nonce>`, base64url (86 chars, decodes to 64 bytes) |

#### Verifying (Go)

```go
pub, _ := base64.RawURLEncoding.DecodeString(publicField)    // 32 bytes
sig, _ := base64.RawURLEncoding.DecodeString(signatureField) // 64 bytes

// The device signs the DOMAIN-SEPARATED message, not the bare nonce:
//     "benchpod-pop:v1" || 0x00 || nonce
msg := append([]byte("benchpod-pop:v1\x00"), nonceBytes...)  // nonceBytes = the raw nonce you sent
ok := ed25519.Verify(pub, msg, sig)
```

#### Error cases

| Condition | Message |
|---|---|
| `nonce` field missing | `"missing nonce"` |
| `nonce` not valid base64url, or decodes to 0 or > 128 bytes | `"invalid nonce"` |
| Identity not initialised (should not occur after boot) | `"identity not available"` |

### SCPI equivalents

The same socket also speaks SCPI (a connection is routed to SCPI when its first byte is not `{`), and from firmware 4.0.8 port `5025`, the usual raw-socket SCPI port, speaks SCPI only (while SCPI is on; mDNS `_scpi-raw._tcp` names it). The identity operations are available as:

| SCPI | Equivalent JSON | Result |
|---|---|---|
| `SYSTem:IDENtity:PUBlic?` | `identity_public` | base64url public key (unquoted token) |
| `SYSTem:IDENtity:POP? "<base64url-nonce>"` | `identity_pop` | base64url signature (unquoted token) |

```
SYSTem:IDENtity:PUBlic?
ue5UfSsOAhQYZ332ELokjOI8-uyjcbrd1ic3Nmypvzk

SYSTem:IDENtity:POP? "Q2hhbGxlbmdlMTIz"
hZ8…(86 chars)…Qq
```

A bad or out-of-range nonce pushes SCPI error `-224 "Illegal parameter value"` (retrievable via `SYSTem:ERRor?`).

`SYSTem:IDENtity:POP?` returns the same domain-separated signature as the JSON `identity_pop` — verify it over `"benchpod-pop:v1" || 0x00 || <nonce>`.

### SCPI capture, replay & trace upload

The capture / replay / waveform-upload features have SCPI equivalents that reuse the standard `SOURce`/`SENSe`/`OUTPut`/`TRACe` subsystems. Bulk samples are returned as ASCII CSV (not a JSON array).

| SCPI | Equivalent JSON | Notes |
|---|---|---|
| `SENSe:SRATe <MHz>` / `?` | `capture` `sample_rate_hz` (SCPI keeps MHz) | ADC capture rate. `0` selects 400 kS/s. Explicit rates up to 444444 S/s require v75. Lower stretches the window (e.g. `0.08` → 80 kS/s → 32768 samples ≈ 410 ms). |
| `SENSe:SWEep:POINts <n>` / `?` | `capture` `samples` | Default acquisition length for `READ?`. |
| `READ? [<n>]` | `capture` | Capture `n` (or the `POINts` default) samples at `SENSe:SRATe` and return CSV. Also loads the replay buffer (its first 2048 samples, the DAC BRAM size). |
| `TRACe[:DATA] <offset>,"<base64url>"` | `load` | Upload one chunk of a replay waveform: 16-bit little-endian samples (2 bytes each, as the JSON `load`), at most 4096 bytes. `offset` is in bytes. Send `offset` 0 first, then successive offsets (≤150 bytes/chunk to fit the 256-byte line). |
| `TRACe:POINts?` | — | Number of 16-bit samples currently loaded for replay. |
| `SOURce:FUNCtion USER` + `OUTPut ON` | `replay` | Play the captured/uploaded buffer out the DAC (loops). Playback rate = `SOURce:SRATe`. |
| `OUTPut OFF` | `dac_stop` | Stop the DAC (a looped replay or any waveform). |

`SOURce:FUNCtion` now accepts `USER` alongside `SINusoid`/`SQUare`/`RAMP`. `OUTPut ON` with `USER` selected and an empty buffer pushes `-200 "Execution error"`.

The replay buffer is the pod's one RAM sample buffer, shared with the JSON commands. A JSON `capture`, `test`, `load` or `load_bin` (to RAM) fills it, after which the SCPI trace is gone: `OUTPut ON` with `USER` pushes `-200` and `TRACe:POINts?` answers `0` until the next `READ?`, `MEASure?` or `TRACe:DATA`. The reverse holds too: after a SCPI capture or upload, a JSON `replay` of a RAM upload answers `nothing to replay`. `TRACe:DATA` takes the same capture lock as `READ?`, so it pushes `-200` while a capture or upload is running.

SCPI gets the same safe-mode, heat and digital-board refusals as the JSON commands: during a [heat shutdown](#heat-shutdown) what drives pushes `-200 "Execution error"` with `BP0128`. In safe mode (the iCE40/PSRAM are off) `OUTPut`, `READ?`, `MEASure?`, `DIAGnostic:CAPture?`, `TRACe:DATA` and `DIGital:*` push `-240 "Hardware error"`; on the digital-only board `OUTPut ON`, `READ?`, `MEASure?`, `TRACe:DATA` and a `DIAGnostic:CAPture?` with ADC samples push `-241 "Hardware missing"`. `SYSTem:ERRor?` carries the same text as the JSON refusal. The `SOURce`/`SENSe` settings, `DIAGnostic:PATTern?`, identity, network and target power keep working. `OUTPut OFF` is refused in safe mode too (it maps to `dac_stop`), but works on the digital-only board.

```
# Record a slow trace, then replay it straight back out the DAC
SENSe:SRATe 0.08
SENSe:SWEep:POINts 4096
READ?                       → 142,139,141,...      (also fills the replay buffer)
SOURce:SRATe 0.08
SOURce:FUNCtion USER
OUTPut ON                   # DAC now loops the recorded trace
OUTPut OFF                  # stop

# Replay a previously saved trace (upload first, in base64url chunks)
TRACe:DATA 0,"<base64url chunk 0>"
TRACe:DATA 150,"<base64url chunk 1>"
TRACe:POINts?               → 150      (300 bytes = 150 samples)
SOURce:FUNCtion USER
OUTPut ON
```

---

## Closed-loop DAC, gateware images and PSRAM

The closed-loop DAC is described in full in [dac-control-loop.md](dac-control-loop.md); the
commands are summarized here. They need the analog front end and the loop gateware image
(feature `dac_control_loop`).

### `dac_control_loop` — arm the closed-loop DAC

The iCE40 reads the ADC every tick, looks the reading up in a 2048-point curve and moves the DAC
toward it. `dac_stop` disarms the loop.

```json
{"cmd":"dac_control_loop","k":32767,"vmin":0,"vmax":65535,"tick_div":64,"curve":"<b64url>","source":"adc"}
```

| Field | Type | Default | Description |
|---|---|---|---|
| `curve` | string (base64url) | the curve already loaded | 16-bit little-endian points; the firmware stretches a short curve to the 2048-entry table |
| `k` | integer | `8192` | Loop gain, Q15 (clamped to 32767) |
| `vmin`, `vmax` | integer 0..65535 | `0`, `65535` | Output clamp in DAC codes; `vmin > vmax` is refused |
| `tick_div` | integer | `64` | Loop tick divider (clamped to at least 8). A tick takes `tick_div` + 11 clocks of 48 MHz: 640 kHz at the default. The DAC takes the output at its full rate whatever the tick; the ADC converts four times a tick, up to 400 kS/s. A slower ADC capture during the loop keeps the ADC at the loop's rate and stores only the readings it needs (gateware v79; before that, the loop got its input at the capture's rate until the capture ended). The rate the capture reports can then differ from the request by up to 1%, and between 200 and 400 kS/s the loop gets its input at the capture's rate |
| `source` | string | `"adc"` | Gateware v29+: `"adc"` (closed loop), `"fixed"` (hold `input`) or `"sweep"` (add `step` every tick) |
| `input`, `step` | integer | `0` | The fixed input and the sweep step for the open-loop sources |
| `in_mv_per_unit`, `in_mv_at_zero`, `in_min`, `in_max`, `in_trip` | number | none | Gateware v30+ input map in engineering units; `in_trip` parks the output at `vmin` past that level |

The reply echoes the effective values: `{"armed":true,"k":..,"vmin":..,"vmax":..,"tick_div":..,"curve_pts":..,"source":"adc","input":0,"step":0}`, plus `in_zero`, `in_gain`, `idx_max` and `trip_idx` when an input map is set.

Errors: `BP0017` (the control loop needs gateware v23, input sources v29, the input map v30),
`"unknown loop input source (use adc, fixed or sweep)"`, `"curve base64 decode failed"`, `"curve
needs at least one 16-bit point"`, the parameter checks (inverted window, zero-step sweep),
`BP0064` (`loop_sweep_with_map`), `BP0058` (`fpga_image_required`: the control loop needs the
`loop` image; `BP0059` on the emulation image) and `"control loop arm failed"`.

### `dac_loop_input` — retarget a running loop

Changes the loop's input source or value without re-arming or re-uploading the curve (gateware v29+).
Fields left out keep their value.

```json
{"cmd":"dac_loop_input","input":32768}
{"cmd":"dac_loop_input","source":"sweep","step":16}
```

Reply: `{"source":"fixed","input":32768,"step":0,"code16":<DAC code at the moment of the write>}` (`v` up to firmware 3.10.13). Poll
`dac_loop_probe` for the settled value. Errors: `"loop input sources need gateware v29+"`,
`"unknown loop input source (use adc, fixed or sweep)"`, the parameter checks, the image refusal
and `"loop input update failed"`.

### `dac_loop_probe` — one live operating point

```json
{"cmd":"dac_loop_probe"}
```

Reply: `{"i":<raw ADC count>,"in":<what the loop indexed with>,"source":"adc","code16":<DAC code>,"tripped":false}` (`v` up to firmware 3.10.13).
Plot against `in`, not `i`: in a fixed or sweep run the ADC is not in the path. `tripped` is the
latched over-range trip (the output then sits at `vmin` until the loop is disarmed). On the
deep-replay image it answers `BP0058` (`fpga_image_required`, image `loop`).

<a id="fpga_image--switch-the-running-gateware-image"></a>
### `fpga_image` — switch the running gateware image

The iCE40 has three images: `0` or `"loop"` (the closed-loop DAC), `1` or `"deep"` (deep DAC
replay from PSRAM) and, from gateware v54, `2` or `"emulation"` (the
[emulated sensors](#emulated-sensors): I2C and SPI targets, the sensor FIFO, UART2). Each lives in
its own W25Q slot (`gw0`, `gw1`, `gw2`). From firmware 4.0.6 the switch loads the image straight
from its slot into the iCE40 (SPI slave configuration: the STM32 starts a read of the slot and
clocks the flash's output into the iCE40) and writes nothing to the configuration flash; it takes
about 80 ms in the pod, about 0.1 s for a client. When that load fails twice (the iCE40 does not
report CDONE, or the bits read back do not match the slot's SHA-256) the switch falls back to the
older way: it writes the image to the iCE40's configuration flash and reconfigures it from there
(2 to 3 seconds, as every switch did up to firmware 4.0.5). The configuration flash then holds the
loop image for good: it is written only on a gateware update (and once, on the first start of
4.0.6, when an older firmware left another image there), so **after a restart or a power cycle the
pod runs the loop image**. Older firmware kept the last image switched to. The pod then announces its new capabilities
to the cloud, and puts an external output stage back on its park level when DAC limits are set.
`sensor_start` loads the emulation image by itself; nothing switches back by itself.

Asking for the image that already runs does nothing (firmware 4.0.6+): no reflash, no reload, the
DAC and anything else the gateware runs keep going, and the reply says `"switched":false`. The pod
still loads it when the iCE40 does not answer, `status.psram_ok` is `false`, or the running
gateware version is not the one the firmware carries (so `benchpod install-blobs` can reload a
stale image). `"force":true` reloads it anyway.

```json
{"cmd":"fpga_image","image":"emulation"}
{"cmd":"fpga_image","image":"loop","force":true}
{"cmd":"fpga_image"}
```

Reply: `{"image":2,"name":"emulation","version":54,"features":4,"switched":true,"fpga_switch":{"switches":3,"skipped":5,"failed":0,"slave_loads":3,"slave_fails":0,"reflashes":0,"erases":0,"last_ms":81}}`;
without `image` it reports the running one (no `switched`). `fpga_switch` is the counter block from
[`status`](#status) (firmware 4.0.6+). `features` are the FPGA_FEATURES bits: 1 control loop, 2 deep replay, 4 emulation,
8 the JTAG master (v61+), 16 the SWIM master (v62 to v64, deep image only), 32 the bus masters
(v65+: SWD, the SPI master and the I2C master; loop and deep images). From gateware v65 the loop
image reports 41 (0x29), the deep image 42 (0x2A) and the emulation image 4.

Images and what each has, from gateware v65:

| Image | Has | Lacks |
|---|---|---|
| loop | closed-loop DAC, SWD, JTAG, SPI and I2C master | deep replay, emulated sensors |
| deep | deep DAC replay, SWD, JTAG, SPI and I2C master | closed loop, emulated sensors |
| emulation | emulated I2C, SPI and UART sensors | closed loop, deep replay, SWD, JTAG, SPI and I2C master |

Captures, the UART proxy, GPIO, `generate`, shallow `replay` and the analog sensors work in every
image. `dap_start`, `spi_start`, `i2c_start` and `prog_flash` `"op":"info"` leave the emulation image
for the loop image by themselves when no I2C, SPI or UART sensor runs (see
[the emulation image](#the-emulation-image)).

Errors: `"image must be 0 (loop), 1 (deep) or 2 (emulation)"`, `BP0017` (the emulation image needs
gateware v54), `"image 2 is not installed on the pod (W25Q slot gw2 is empty): install the
gateware blobs"`, `BP0057` (`image_switch_sensors_running`, args `sensors`: `"env, imu"`), `"image
switch: reflash failed (CDONE never rose)"`, `"image switch: iCE40->PSRAM write inoperable after
retries (reboot the pod: it restarts and reloads the iCE40)"`, `"image switch failed"` and
`BP0047` (`pod_busy`).

### `psram_ping` — check the iCE40 to PSRAM write path

The iCE40 writes a known ramp through the real capture datapath into PSRAM and the STM32 reads it
back. A failure points at the iCE40 to PSRAM write path, not at the analog ADC.

```json
{"cmd":"psram_ping","count":16}
```

`count` is 4..128 (default 16); larger values are capped at 128. Reply: `{"pass":true,"count":16,"first_bad":-1}`.

<a id="reboot--restart-the-pod"></a>
### `reboot` — restart the pod

```json
{"cmd":"reboot"}
{"cmd":"reboot","mode":"soft"}
{"cmd":"reboot","mode":"hard"}
```

| Field | Type | Description |
|---|---|---|
| `mode` | string | Optional. `"soft"` (default): the processor restarts. `"hard"`: the pod switches its own power off and on. Any other value is refused with `"mode must be soft or hard"`. |

**soft.** Replies `{"reboot":"soft"}` at once, then about 0.4 s later stops the DAC and the control
loop, switches the DUT supplies off and restarts. The connection drops after the reply: that is
success. Reconnect and read `status` again. The boot self-test reloads the iCE40 from its config
flash and brings the PSRAM datapath back without a power cycle (the config flash is rewritten only
when the image in it no longer matches a gateware slot, so reboots do not wear it). Over the cloud
the reply may not arrive before the reboot: treat "no reply, the pod reconnects" as success and
check `status.psram_ok` again. `reboot` replaces `psram_recover`, which firmware before this
release has instead.

**hard.** Needs a pod that lists `power_cycle` in `status` `hw` (BenchPod digital v4); every other
pod refuses it with `BP0093` (`reboot_hard_not_on_pod`) and keeps running (unplug its power
instead). Replies `{"reboot":"hard"}`, then about 0.4 s later stops the DAC, the control loop and
the DUT supplies like a soft reboot and switches the pod's own USB-C supply off (PC10 drives the
input eFuse's enable low). The supply stays off for about 0.6 s and the pod boots from power-on:
the boot counter starts fresh and the iCE40 is reloaded. A pod that is still running 2 s later (for
example on the pogo fixture, which feeds the board behind the eFuse) restarts its processor
instead, like a soft reboot. Either way the connection drops after the reply: that is success.

The USB console command `reboot` is the soft reboot.

**The iCE40 recovers by itself.** When the pod is idle the firmware pings the iCE40 every 5 s.
One that answered since boot and stops answering (an ESD hit can hang or unconfigure it) is reloaded
from its config flash (no write) after 10 s, at most 6 times an hour; the DAC outputs are parked as
at boot. A waveform or a held level ends with that, on purpose: without an answer the pod can neither
change nor stop it. A check that fails for less than 10 s changes nothing. That reload starts the loop image; from firmware 4.0.6 the pod then loads the image it was
switched to again from its slot. It never resets the STM32 for this, since that would also power-cycle the DUT. The device
log says what it did. Over the cloud the reply may not arrive before the reboot: treat "no reply, the pod
reconnects" as success and check `status.psram_ok` again.

---

## CAN

Classic CAN and CAN FD on FDCAN1 with the TCAN1044 transceiver, on J1 pins 19 (`CAN+`) and 20
(`CAN−`). Every CAN command is a single reply, so all of them work over the cloud command channel,
and they keep working in safe mode. Frame IDs and data bytes accept decimal or `0x` hex.

**CAN FD** (firmware 3.10.2 and later, capability `can_fd`): give `can_start` a `data_bitrate`.
Frames then carry up to 64 data bytes, and with a `data_bitrate` above `bitrate` their data phase
runs at the faster rate (bit-rate switching). Without `data_bitrate` the bus is classic CAN, as
before.

### `can_start` — bring CAN up

Firmware up to 3.10.13 called it `can_config` (and `can_stop` `can_disable`), like nothing else; 4.0.0 names them as `spi_start`/`spi_stop` and `i2c_start`/`i2c_stop`.

```json
{"cmd":"can_start","bitrate":500000,"mode":"normal","term":true}
```

| Field | Type | Default | Description |
|---|---|---|---|
| `bitrate` | integer | `500000` | Bit rate in bit/s (the arbitration rate on CAN FD); one that has no exact bit timing is refused |
| `data_bitrate` | integer | none | Turns CAN FD on: the data-phase bit rate in bit/s, from `bitrate` up to 8000000. Above `bitrate` frames switch to it after arbitration; equal to `bitrate` gives FD frames without switching. Rates with exact timing work, for example 1, 2, 4, 5 and 8 Mbit/s; 3 or 6 Mbit/s are refused |
| `mode` | string | `"normal"` | `normal`, `listen` (receive only), `internal` (internal loopback) or `external` (loopback through the transceiver); the loopback modes let a single pod test itself |
| `term` | boolean | `false` | Switch the 120 Ω termination on |

```json
{"cmd":"can_start","bitrate":500000,"data_bitrate":2000000,"mode":"normal","term":true}
```

Reply: `{"bitrate":500000,"data_bitrate":0,"fd":false,"mode":"normal","term":true}` (`data_bitrate`
is 0 on classic CAN). Errors: `"mode must be normal|internal|external|listen"`, `"unsupported
bitrate (no exact bit timing)"`, `"unsupported data_bitrate (no exact bit timing at 80 MHz; 1, 2,
4, 5 and 8 Mbit/s work)"`, `"data_bitrate must be from bitrate up to 8000000"`, `"can init
failed"`.

The pod sets the bit timing itself: a sample point of about 87.5 % on classic CAN; on CAN FD 80 %
in the arbitration phase and 80 % (up to 2 Mbit/s) or 75 % (above) in the data phase, with
transmitter delay compensation on, as CiA 601-3 recommends. A CAN FD peer should use the same
sample points.

### `can_write` — send one frame

```json
{"cmd":"can_write","id":291,"ext":false,"rtr":false,"data":[1,2,3]}
```

`id` is required; `ext` selects a 29-bit ID, `rtr` a remote frame, and `data` holds up to 8 bytes
on classic CAN, up to 64 on CAN FD. On a CAN FD bus a frame is an FD frame with bit-rate switching;
`"fd":false` sends a classic frame instead (to talk to a classic node on the same bus), `"brs":false`
keeps an FD frame's data phase at `bitrate`. CAN FD payloads are 0 to 8, 12, 16, 20, 24, 32, 48 or
64 bytes: another length is padded with zeros up to the next one. A remote frame (`rtr`) is always
classic, as CAN FD has none.

Reply: `{"id":291,"ext":false,"dlc":3,"fd":false,"brs":false}`, where `dlc` is the number of data
bytes sent (after padding). A frame a [`can_fault`](#can_fault--fault-injection) rule skipped or corrupted adds
`"faulted":"skip"` or `"faulted":"corrupt"`. Errors: `"missing id"`, `"can not enabled"`, `"bus off"`, `"tx failed
(fifo full?)"`, `"data is longer than 64 bytes"`, `"more than 8 data bytes needs CAN FD (can_start
with data_bitrate)"`, `"more than 8 data bytes needs an FD frame"`, `"rtr needs a classic frame (CAN
FD has no remote frames)"`.

### `can_read` — drain received frames

```json
{"cmd":"can_read","max":8}
```

`max` is 1..8 (default 8). Reply: `{"frames":[{"id":291,"ext":false,"rtr":false,"fd":false,"brs":false,"dlc":3,"data":[1,2,3],"ts_ms":12345}],"overflow":0,"pending":0}`.
`ts_ms` is when the frame arrived, in milliseconds since boot (`ts` up to firmware 3.10.13).
`fd` and `brs` say whether the frame was a CAN FD frame and switched bit rate, `dlc` is the number
of data bytes. `overflow` counts frames dropped because the receive queue was full, `pending` the
frames still queued. A reply holds at most about five 64-byte FD frames (to fit a cloud reply), so
read again while `pending` is above 0. The queue holds about 50 classic frames or 13 64-byte FD
frames.

### `can_status` — state and counters

Reply: `{"enabled":true,"mode":"normal","bitrate":500000,"data_bitrate":0,"fd":false,"term":true,"tec":0,"rec":0,"bus_off":false,"error_passive":false,"rx_pending":0,"rx_overflow":0,"responder_rules":0,"responder_hits":0,"bus_off_recoveries":0,"faults":[]}`.
`faults` lists the [`can_fault`](#can_fault--fault-injection) rules with their counters.

### `can_term` — termination

`{"cmd":"can_term","on":true}` switches the 120 Ω termination, even while CAN is off. Reply
`{"term":true}`. Error: `"missing on"`.

### `can_respond` — automatic replies

Adds a rule so the pod answers a matching frame on its own (an ECU simulation), or clears all rules.
Up to 8 rules.

```json
{"cmd":"can_respond","match_id":2015,"ext":false,"reply_id":2024,"reply_ext":false,"reply_data":[2,80,3]}
{"cmd":"can_respond","clear":true}
```

`reply_rtr` sends a remote frame. `reply_data` holds up to 64 bytes; on a CAN FD bus the reply is an
FD frame with bit-rate switching unless `"reply_fd":false` (classic) or `"reply_brs":false`, as for
[`can_write`](#can_write--send-one-frame). An FD reply is only sent while the bus runs CAN FD.
Reply: `{"rule":0,"rules":1}`, or `{"rules":0}` after a clear. Errors: `"missing match_id"`,
`"missing reply_id"`, `"responder table full"`, `"invalid reply frame"`, and the `can_write` data
errors.

### `can_fault` — fault injection

Skips or corrupts frames the pod sends: automatic replies ([`can_respond`](#can_respond--automatic-replies)),
`can_write`, and `can.write` steps of timed sequences. Use it to test how a DUT handles a missing or
wrong reply (an end-to-end check, a timeout). Up to 4 rules.

```json
{"cmd":"can_fault","id":256,"ext":false,"action":"corrupt","byte":7,"xor":1,"count":3}
{"cmd":"can_fault","id":256,"action":"skip","every":2}
{"cmd":"can_fault","remove":0}
{"cmd":"can_fault","clear":true}
```

| Field | Default | Meaning |
|---|---|---|
| `action` | (required to add) | `skip`: the frame is not sent. `corrupt`: data byte `byte` is XORed with `xor` before sending |
| `id`, `ext` | (required), `false` | the frames the rule applies to |
| `mask` | all bits | a frame matches when its id and `id` agree on the bits of `mask` |
| `byte`, `xor` | 0, 255 | `corrupt` only: the data byte (0 to 63) and the bits to flip (1 to 255). A shorter frame or a remote frame is sent as it is |
| `count` | 0 | apply to this many frames, then the rule is spent (0: no limit) |
| `every` | 1 | apply to every Nth matching frame (2: the 2nd, 4th, ...) |

The CAN controller computes the CRC, so a corrupted frame has a valid CRC and a wrong payload, as a
DUT's end-to-end check sees it. Each rule counts `matched` (matching frames) and `applied` (frames
skipped or corrupted); the first rule that applies to a frame decides. `"remove":N` removes the rule
in slot N (the `rule` that `can_status` lists); `"remove":true` with `id`, `ext` and `action` removes
the newest rule with those, so a rule added before it with the same id stays (`"remove":false` or `null` removes nothing: the rule is added). Rules stay over `can_start`; `can_stop` and
`"clear":true` remove them all.

Reply: the number of rules, `{"rules":1}`. [`can_status`](#can_status--state-and-counters) lists them:
`"faults":[{"rule":0,"id":256,"action":"corrupt","matched":4,"applied":3}]`. Errors: `"action must be
skip or corrupt"`, `"missing id"`, `"byte must be 0 to 63, xor 1 to 255, count 0 or more, every 1 or
more"`, `"fault table full (4 rules): clear it first"`, `"no fault rule in that slot"`.

### `can_stop` — turn CAN off

Stops CAN, switches the 120 Ω termination off and removes the `can_fault` rules, so a closed bus
leaves nothing on the wire.
Reply `{"enabled":false,"term":false}`. Before firmware 3.10.6 the termination stayed as it was
and the reply was `{"enabled":false}`; send `can_term` with `"on":false` as well for those.
`can_term` still switches the termination on with CAN off when you want it.

---

<a id="analog-module-digital-v3r3"></a>
## Analog module (digital v3r3)

From digital v3r3 the BenchPod is two boards: the digital core board and an analog module that
plugs into it over a 24-pin FFC. The module carries the DAC (a DAC8554, as on analog v3r2), the
ADC, the analog switching expander (U58) and a 24C32 EEPROM for its ID and calibration. Its I2C
devices sit on their own bus (the STM32's I2C2). Firmware 3.9.5 and later:

- recognises digital v3r3 at boot by its module-link pins (the revision strap is the v3 one),
- finds the module when it is plugged in (`MOD_PRESENT#` low) and U58 answers on the module bus.
  `status.analog` is then `true` and every analog command works as on analog v3r2, with the
  v3r2 calibration set until the module's own is used. Without a module, digital v3r3 behaves as
  the digital-only board. Detection runs at boot: restart the pod after plugging the module in,
- reads the module EEPROM at boot,
- reports the module and the two rails it switches in `status.module` and `module`.

The one-piece analog boards (analog v3r1, v3r2) and the earlier digital boards are not affected.

<a id="dac-pinout-on-the-flat-cable"></a>
### DAC pinout on the flat cable

The DAC's clock and data lines cross the flat cable. Digital v4 and analog module v4 swapped
them, so the clock sits next to a ground pin:

| Pin | Digital v3r3, analog module 3.4 and earlier | Digital v4+, analog module v4+ |
|---|---|---|
| 7 | DAC data | DAC clock |
| 8 | DAC clock | DAC data |

A digital board and a module from different sides of that change do not work together: the DAC
would get scrambled data. Nothing is damaged (both lines come from the digital board), and from
firmware 4.0.0 on the pod refuses every command that drives the DAC with `BP0080` and
sends the DAC nothing at all. Everything else (ADC, LA, relays, I2C) keeps working.
`status.module.dac_pinout_ok` is `false` on such a pair. The module's revision comes from its
EEPROM header: a module that was never programmed (`eeprom` `"blank"`), or whose header does not
read, counts as an older module.

The commands refused: `generate`, `measure`, `replay`, `dac_set`, `dac_out`,
`dac_control_loop`, `current_out` with `ua`, `calibrate` with `dac` or `adc`, and `adc_range`
with `test`. Anything else that would reach the DAC (an analog sensor, for example) fails as well,
because the firmware blocks the DAC frames themselves.

<a id="module--the-analog-module-and-its-eeprom"></a>
### `module`: the analog module and its EEPROM

```json
{"cmd":"module"}
```

```json
{"status":"ok","data":{"present":true,"analog":true,"power":true,"bridge_power":true,
 "dac_pinout_ok":true,"ana_5v5":"unknown","eeprom":"ok","type":"analog","rev":"1.0","serial":"AM-000123","layout":1,"cal_len":0,"cal_ok":false}}
```

| Field | Type | Meaning |
|---|---|---|
| `present` | boolean | A module is plugged in now (`MOD_PRESENT#`, read live). |
| `analog` | boolean | The module was found at boot and is the pod's analog front end. |
| `power`, `bridge_power` | boolean | The module's 5 V rail and the USB-A bridge port rail are on. See [`module_power`](#module_power--module-and-bridge-port-power). |
| `dac_pinout_ok` | boolean | `false` when the digital board and the module use different [DAC pinouts on the flat cable](#dac-pinout-on-the-flat-cable): the DAC is off (`BP0080`). Firmware 4.0.0 and later. |
| `ana_5v5` | string | The module's +5.5 V analog rail, from its regulator's power-good: `"good"`, `"low"` (out of regulation: analog readings and outputs are not trustworthy), `"off"` (module power is off), or `"unknown"` (a module before revision 4.0 has no power-good signal, or it could not be read). Firmware 4.0.10+. |
| `eeprom` | string | The EEPROM header: `"ok"`, `"blank"` (never written), `"bad magic"`, `"bad crc"`, `"bad length"`, or `"none"` (no EEPROM answered, or no module at boot). |
| `type`, `rev`, `serial` | string | With `eeprom` `"ok"`: the module type (`"analog"`), its hardware revision and serial number. |
| `layout` | integer | The header's layout version (1). |
| `cal_len`, `cal_ok` | integer, boolean | The stored calibration blob's length in bytes (0 = none), and whether its CRC matched when it was last read. |

`status.module` has the first six fields only.

The EEPROM forms need a module plugged in with its power on. Reads are T0, writes T2 (they persist
settings on the module):

| Request | Does |
|---|---|
| `{"cmd":"module","eeprom":"read","addr":256,"len":32}` | Raw read, 1 to 128 bytes. Reply `{"addr":256,"len":32,"data":"<hex>"}`. |
| `{"cmd":"module","eeprom":"write","addr":256,"data":"<hex>"}` | Raw write of 1 to 64 bytes into the calibration area, `0x100` to `0xfff`. Reply `{"addr":256,"len":N}`. |
| `{"cmd":"module","eeprom":"id","type":"analog","rev":"1.0","serial":"AM-000123"}` | Write the ID fields (`type` defaults to `"analog"`, `serial` up to 16 characters) and keep the calibration fields. Replies with the module object. |
| `{"cmd":"module","eeprom":"cal_commit","len":300}` | Record the first `len` bytes of the calibration area as the calibration blob: their length and CRC go into the header (0 clears it). Replies with the module object. |

Errors: `BP0056` (`no_module_link`, args `cmd`) on any other board, and
`module: no module plugged in, or module power is off` for the EEPROM forms.

EEPROM layout, version 1 (little endian):

| Address | Bytes | Content |
|---|---|---|
| `0x000` | 4 | Magic `"BPMD"` |
| `0x004` | 1 | Layout version (1) |
| `0x005` | 1 | Header length (32). A later layout may grow it; the header CRC is always its last two bytes. |
| `0x006` | 1 | Module type (1 = analog) |
| `0x007` | 2 | Hardware revision, major and minor |
| `0x009` | 1 | Reserved (0) |
| `0x00a` | 16 | Serial number, NUL padded |
| `0x01a` | 2 | Calibration length in bytes |
| `0x01c` | 2 | Calibration CRC-16/CCITT-FALSE |
| `0x01e` | 2 | Header CRC-16/CCITT-FALSE over bytes `0x000` to `0x01d` |
| `0x020` | 224 | Reserved |
| `0x100` | up to 3840 | Calibration blob: the module's ADC/DAC calibration (below). Its length and CRC are in the header. |

The calibration blob (firmware 3.10.1+), little endian:

| Offset | Bytes | Content |
|---|---|---|
| 0 | 4 | Magic `"ACAL"` |
| 4 | 2 | Record version (2) |
| 6 | 2 | Record length in bytes (116 for version 2) |
| 8 | 116 | The calibration record, the same bytes the pod keeps in its own flash |

The calibration belongs to the analog front end, so on digital v3r3 it lives on the module:

- every [`calibrate`](#calibrate--calibrate-the-adc-offset-on-the-current_in-input-j8) save (the J8 zero, the DMM-guided DAC
  lines and ADC gains, the frequency-response record, a clear) writes the pod's flash and then the
  module's blob. The header's calibration fields are dropped first, so a write cut short leaves no
  old blob that still checks out. When the module write fails the pod keeps the new calibration and
  `calibrate` answers `calibrate: saved on the pod, but not in the analog module's EEPROM (is the module
  plugged in and powered?)`;
- at boot the module's record is loaded when its blob is valid, so a module moved to another digital
  board brings its calibration along. A module with no blob yet (calibrated with older firmware, or
  never) gets the pod's record copied to it; an unreadable blob or one of another record version is
  left alone and the pod's record is used.

`calibrate` reports where the calibration in use is kept in `stored`.

<a id="module_power--module-and-bridge-port-power"></a>
### `module_power`: module and bridge port power

Digital v3r3 switches two 5 V rails: the analog module's (about 1.45 A limit) and the always-on
USB-A bridge port (about 1 A limit). Both are on from power-up.

```json
{"cmd":"module_power","module":false}
{"cmd":"module_power","bridge":true}
{"cmd":"module_power"}
```

Reply `{"module":true,"bridge":true,"lines_ok":true}`, the state after the change. Refused on other
boards with `BP0056` (`no_module_link`).

**Off** (gateware 69 or later). A line that is high into an unpowered module feeds it through its
input protection, so the pod stops the DAC and the +-14 V supply, sets every FPGA line into the module
low, checks that the FPGA did it, and holds the module's I2C lines low. Only then does it switch
the 5 V off. The FPGA's fixed pull-up on ADC_SDO (11 to 128 uA) still feeds the module a little: its
3.3 V rail stays at about 0.4 V (0.398 V measured on a v3r3 pair), not 0 V. The module stays on, and the reply says why, when:

- a capture or another long command is running (`BP0047`, `pod_busy`), or an emulated analog sensor
  is: stop it first. Nothing has changed.
- the gateware is older than 69, or the FPGA does not answer. Nothing has changed.
- the FPGA does not confirm that the lines are low. The DAC has been stopped: its outputs are
  parked.

**While it is off**, the analog commands (SCPI too, and a `capture_dual` with ADC samples) are
refused with `the analog module's power is off: turn it on with module_power first`, and so is
starting an emulated analog sensor. The logic analyzer, UART and the other digital functions keep
working. An FPGA image load resets the lines to active for a moment; the pod sets them low
again right after every load, and checks them once a second while nothing else uses the FPGA.
`lines_ok` is `false` while the FPGA does not confirm it: the lines may be feeding the module, and
switching it on is safe. With the module on, it is `true`, except after a switch-on whose FPGA lines
did not come back (below): then it is `false` until a retry works.

**On**: the pod switches the 5 V on, lets the module's rails settle, frees the I2C and
FPGA lines, sets up U58 again (relays off), parks the DAC outputs and switches the +-14 V supply
on, as at boot. It then waits for the ADC, which calibrates itself after power-up, so the reply comes
about 0.7 s after the 5 V comes on and analog readings are valid as soon as it arrives. If U58 does not answer, the reply is
`module_power: module power is on, but U58 does not answer`. If the FPGA does not make its lines
active, the module has power but the analog commands stay refused: send `"module":true` again.

The setting is not stored: the module is on again after a restart of the pod.

---

## Network and cloud

The cloud and Wi-Fi settings are T2: on a locked LAN they need the cloud or the USB console. They
work in safe mode, so a pod can always be put back on the network.

### `cloud_status`

Reply: `{"state":"connected","last_error":"","configured":true,"host":"www.embeddedci.com","port":443,"tls":true,"verify":true,"device_id":"<uuid>"}`.
`state` is `disabled`, `waiting-wifi`, `connecting`, `connected` or `backoff`. `waiting-wifi` waits
for an Ethernet or Wi-Fi address, or for the USB network link with a proxy set (the link has no
router, so the cloud rides `benchpod usb-bridge` on the computer).

### `cloud_set` — store the cloud settings

`benchpod register` sends this once; the pod then connects on its own at every boot.

```json
{"cmd":"cloud_set","host":"www.embeddedci.com","port":443,"tls":true,"device_id":"<uuid>","enabled":true}
```

| Field | Type | Default | Description |
|---|---|---|---|
| `host` | string | required | Server host name |
| `device_id` | string | required | The id embeddedci.com gave the pod |
| `port` | integer | `443` with TLS, else `80` | |
| `tls` | boolean | `false` | Release firmware refuses `false` |
| `enabled` | boolean | `true` | |

TLS always verifies the server certificate and host name; a `verify` field is ignored. The pod
reconnects after the reply. Reply: the stored settings. Errors: `"missing host"`, `"host too long"`,
`"missing device_id"`, `"device_id too long"`, `"cloud_set: release firmware needs "tls":true
(plain ws is for development builds)"`, `"config save failed"`.

### `cloud_clear`

Forgets the cloud settings and disconnects. A successful reply contains `"cleared"`.
If storage verification fails, keep the unit on hold even if the configuration appears
empty. Retry the clear locally, reboot and check `cloud_status` for `configured: false`,
an empty host and an empty device ID. Deregistration on the server is a separate step.

### `wifi_status`

Reply: `{"state":"connected","configured":true,"connected":true,"ssid":"lab","xacts":..,"pump_calls":..,"batch":[..],"settle_hit":..,"settle_miss":..,"xact_err":..,"c3_lost_noresp":0,"c3_lost_reboot":0,"c3_restarts":{"total":0,"no_response":0,"rebooted":0,"no_boot":0,"setup":0,"assoc":0,"flash":0,"boots":1},"c3_nvs":"none","rssi_dbm":-61}`. `rssi_dbm` (firmware 4.0.0) is the signal while joined, else `null`, as in the console's `wifi-show`.
`state` is the same as `status.wifi`; the counters describe the link to the ESP32-C3 and how
often it was lost (`c3_lost_*`: since this boot).

`c3_restarts` (firmware 3.10.1+) counts every time the pod restarted the C3 from reset since
power-on, by cause. The counts survive software and watchdog resets and OTA updates; a power-on
or the reset pin sets them to 0, and `boots` counts the boots they cover (1: this boot only).

| Cause | The pod restarted the C3 because |
|---|---|
| `no_response` | it stopped answering while the link was up (3 RSSI requests in a row) |
| `rebooted` | it announced a new boot in the middle of the session (it reset by itself) |
| `no_boot` | it never announced a boot after its reset was released |
| `setup` | a setup step (init, storage, mode, config, start, connect, MAC) failed or timed out |
| `assoc` | the access point did not take the association (wrong password, out of range) |
| `flash` | its automatic flash from the `esp` slot failed or could not be queued |

After the first restart the object adds `last` (the reason, at most 39 characters),
`last_cause`, `last_uptime_s` (the uptime of the boot that did it) and `last_this_boot`. The pod
also sends `c3_restarts` and `c3_restart_last` (the last cause) in the capabilities it sends
embeddedci.com on every connect. `c3_nvs` is the outcome of the last `wifi_clear` since boot on the ESP32-C3's
side (see below): `none` (no `wifi_clear` yet), `pending`, `erased` or `failed`.

### `wifi_scan` — the networks the pod's Wi-Fi sees

For a Wi-Fi picker: the networks in range, to choose the SSID for `wifi_set`. The pod scans with
its own Wi-Fi, or with a Wi-Fi bridge when one is plugged in, and answers in
the same format either way. Pods with the `wifi_scan` feature have it (firmware 3.9.4+).

A scan takes a few seconds, and the pod keeps answering other commands meanwhile, so it is two
steps: start it, then read it with the `id` the first reply gave.

```json
{"cmd":"wifi_scan"}
{"cmd":"wifi_scan","id":3}
```

The first form starts a scan (or joins the one already running) and answers at once:

```json
{"state":"scanning","id":3,"via":"built-in"}
```

The second form answers `"scanning"` again until the scan is over, then:

```json
{"state":"done","id":3,"via":"built-in",
 "networks":[{"ssid":"lab","rssi":-48,"channel":6,"auth":"wpa2/wpa3"},
             {"ssid":"guest","rssi":-71,"channel":11,"auth":"open"}],
 "truncated":false}
```

Read it every half second or so; a scan is normally done within 5 seconds. `networks` is strongest
first, one entry per network (the strongest access point of a network that has several), at most
20; a hidden network has an empty `ssid`. `rssi` is in dBm. `auth` is `open`, `wep`, `wpa`, `wpa2`,
`wpa/wpa2`, `wpa2-ent`, `wpa3`, `wpa2/wpa3`, `wapi`, `owe` or `other`. The list is cut to fit one
cloud reply; `truncated` is `true` when weaker networks were left out for that. With a Wi-Fi bridge,
the first form waits for the bridge and answers `"done"` (`"via":"wifi-bridge"`, `"id":0`) at once.

How the pod scans depends on its Wi-Fi state:

- **Joined:** the Wi-Fi radio scans alongside the connection; the pod stays joined, and traffic
  over Wi-Fi (the cloud link among it) pauses for moments while the radio visits other channels.
- **Not configured, or a failed join:** the radio is switched on for the scan alone and off again
  afterwards. USB networking is not affected.
- **Joining:** the scan waits for the join to finish (up to 30 seconds).

Errors: `"wifi_scan: <why>"`, for example `"wifi_scan: Wi-Fi is still connecting; try the scan
again in a moment"`, `"wifi_scan: the ESP32-C3 is being flashed or erased; try again when that is
done"`, or `"wifi_scan: no scan with that id; start one with {"cmd":"wifi_scan"}"` (an `id` the pod
never gave out, for example after a reboot). On digital v3r3, which has no ESP32-C3, the read form
fails at once with `"wifi_scan: no Wi-Fi: this BenchPod has no built-in Wi-Fi, and no Wi-Fi bridge answers on
ETHERNET (a bridge set up by phone must be reset first)"` (up to firmware 4.2.7 `"no Wi-Fi module:
this BenchPod has no built-in Wi-Fi"`). With a bridge: `"Wi-Fi bridge: <why>"`. Up to firmware 3.10.13 the
[USB console](usb-serial-interface.md) had the same scan as `wifi-scan`.

### `wifi_set` / `wifi_clear`

```json
{"cmd":"wifi_set","ssid":"lab","password":"secret"}
{"cmd":"wifi_clear"}
```

Wired Ethernet stays the primary link; Wi-Fi is the fallback: with both up, `status.ip` is the
Ethernet address and outgoing traffic uses Ethernet. Wi-Fi and the [USB network
adapter](usb-serial-interface.md#usb-network-adapter) are one or the other: `wifi_set` turns USB
networking off (the reply may still go out over it), and `wifi_clear` turns it back on. An empty or
missing `password` is an open network. `wifi_set` replies `{"ssid":"lab"}` and reconnects after the reply; `wifi_clear`
replies `"cleared"` and drops Wi-Fi after the reply. Errors: `"missing ssid"`, `"ssid too long"`,
`"password too long"`, `"config save failed"`.

**Digital v3r3 has no ESP32-C3** (firmware 3.9.5+). `wifi_set` answers the same `"no Wi-Fi: ..."` error
as `wifi_scan` when no bridge answers and saves nothing, `wifi_clear` clears the pod's copy only
(`c3_nvs` stays `none`), USB networking stays on, `status.wifi` is `absent`, and the pod never
drives the C3's pins or tries to flash it. Credentials stored on an older board are ignored. Up to firmware 3.10.13 the
[USB console](usb-serial-interface.md) had the same operations as `wifi-set` / `wifi-clear`; from
4.0.0 its `net-reset` clears the Wi-Fi (and resets Ethernet) when no network reaches the pod.

**Where the credentials are kept.** In one place: the STM32's config store (two flash sectors,
A/B). The ESP32-C3 is put in RAM storage mode (`esp_wifi_set_storage(WIFI_STORAGE_RAM)`) before it
is given the Wi-Fi mode or the credentials, and it is given them again on every bring-up, so it
holds them only while it is powered and out of reset. If the C3 does not confirm RAM storage, the
pod does not send it the credentials and retries.

**What `wifi_clear` does.** Pod firmware up to 3.7.0 ran the C3 in the ESP-IDF default flash
storage mode, which wrote the SSID and password to the C3's own NVS partition as well. NVS only
marks a replaced or deleted entry as erased, so nothing short of erasing the sectors removes old
values. `wifi_clear` therefore wipes both copies:

1. At once, before the reply: the STM32's copy. A tombstone record is written, then the other slot
   and the legacy sector are erased, so a power loss part-way cannot bring an old config back.
2. After the reply has gone out and Wi-Fi is down (the reply may ride the Wi-Fi link): the C3's
   NVS partition (16 KB at `0x9000`, from the partition table of the image the pod last wrote into
   the C3, or of the copy older firmware kept in the W25Q) is
   erased through the C3's ROM loader and read back blank (MD5 of the region computed by the C3).
   This takes about 3 seconds, and like an `esp` install it stops a running DAC waveform (the W25Q
   shares the PSRAM bus). The C3's application is untouched; it recreates an empty NVS on its
   next start. The C3 then stays in reset and Wi-Fi stays off until the next `wifi_set`.

`wifi_status` reports step 2 as `c3_nvs`: `pending`, then `erased`, or `failed` if the C3 did not
answer its ROM loader, the erase did not verify, the pod does not know where the C3 image keeps its
NVS (no `esp` update since firmware that kept a copy, and no copy left), the pod is in safe
mode, or a capture, upload or update held the shared bus for a minute. After `failed`, send
`wifi_clear` again, or install the `esp` image again (`benchpod install-blobs --force --only esp`: it
rewrites the C3's whole image, NVS region included). `wifi_clear` does not touch the device identity key, the cloud configuration
(`cloud_clear`) or calibration data.

**With a Wi-Fi bridge.** BenchPod v4 has no radio; a bridge box on the
Ethernet port carries Wi-Fi ([wifi-bridge/docs/PROTOCOL.md](../wifi-bridge/docs/PROTOCOL.md)).
Built-in Wi-Fi wins: while it is configured, the pod takes no address through a bridge, the
commands here and `wifi_scan` go to the built-in Wi-Fi, and `wifi_status` adds
`"bridge_ignored":true`. This holds even when the built-in Wi-Fi cannot join. Send `wifi_clear`
to use the bridge. Pairing and bridge updates carry on either way. Without built-in Wi-Fi configured, while a bridge says HELLO
on the Ethernet port, `wifi_set` stores the credentials on the bridge (reply
`{"ssid":"lab","via":"wifi-bridge"}`, the pod's own flash, USB networking and the ESP32-C3 are left
alone), `wifi_clear` clears them there (reply `"cleared"`), and `wifi_status` describes the bridge:

```json
{"state":"connected","configured":true,"connected":true,"ssid":"lab","via":"wifi-bridge",
 "bridge":{"mac":"24:0a:c4:00:00:03","fw":"0.1.0","hw":"A","paired":true,"genuine":true,"problem":null,"mode":"pod","update":"idle",
           "rssi_dbm":-58,"channel":6,"identity":"<64 hex>","image":"0.1.3","boot":"power-on","reboots":0,"emc":null,
           "reason":0,"uptime_s":125,"status_age_ms":3200,
           "counters":{"eth_rx":812,"wifi_tx":790,"wifi_tx_err":0,"wifi_rx":1204,"eth_tx":1150,
                       "eth_tx_err":0,"dropped":76}}}
```

`identity` is the bridge's identity key (`null` before bridge firmware 0.1.3), `image` the bridge
firmware the pod holds for it, as the image names itself (`"0.1.3-emc"` for an EMC test build;
up to firmware 4.0.6 the signed version number, so an EMC build showed `"0.0.0"`; `null` when slot
`bridge` is empty), `boot` the bridge's last reset
reason, `reboots` the bridge restarts the pod saw and `emc` the EMC test radio state (`null`
normally); `boot`, `reboots` and `emc` come once the bridge has sent a status (firmware 4.0.0; the
console's `bridge` showed them before).

`mode` (firmware 4.2.9+, bridge firmware 0.1.10+) says what the bridge is for: `pod`, it carries only this
pod's traffic, or `generic`, it serves everything on its Ethernet port and this pod is one of the devices.
The bridge stays paired in both, and the commands here work in both. It is missing with older firmware.
`"setup":true` is there while the bridge's phone setup is open: its Wi-Fi is off and `state` is
`unconfigured`, also when it has a network to go back to. `wifi_set` ends phone setup.

`state` is then the bridge's: `unconfigured`, `wait-pod`, `joining`, `connected`, `auth-failed` or
`no-ap`. The pod pairs with the bridge on first contact; `paired:false` with a `problem` such as
"the bridge is paired with another pod: hold PAIR there for 10 s" means the user has to hold the
PAIR button on the bridge for 10 seconds, which also erases its network. A bridge before 0.1.10 needs a short press, and the text then says so. `genuine` (firmware 3.10.7+) is `true` once the bridge showed a valid identity
certificate and signed the pairing with its identity key; `wifi_set` goes only to a genuine bridge,
else it fails with the `problem` text (`the Wi-Fi bridge has no identity certificate ...` or `the
Wi-Fi bridge's identity check failed ...`). The pod pairs again by itself after that,
or with a replacement bridge. See [USB serial interface, Wi-Fi bridge](usb-serial-interface.md#wi-fi-bridge)
for provisioning a certificate. Errors from the bridge come back as `"Wi-Fi bridge: <code>: <detail>"`.
`bridge.update` says what the pod's automatic bridge firmware update is doing (`"idle"`,
`"updating 0.1.0 to 0.2.0: 45%"`, `"updated to 0.2.0"`, `"update to 0.2.0 failed: ..."`, with the
versions the bridge and the image report, so `"updating 0.1.3 to 0.1.3-emc: starting"`); the
image comes from W25Q blob slot `bridge` (OTA target `bridge`, listed by `blob_status` in
development builds).

> **After updating from 3.7.0 or older:** the update alone does not erase what the older firmware
> stored on the C3. It stays in the C3's NVS (unused) until the first `wifi_clear` or
> `esp` install. To keep Wi-Fi and still remove it: `wifi_clear`, then `wifi_set` again.

### `wifi_bridge` — the Wi-Fi bridge on the Ethernet port

```json
{"cmd":"wifi_bridge","action":"update"}         → {"update":"requested"}
{"cmd":"wifi_bridge","action":"reboot"}         → {"rebooting":true}
{"cmd":"wifi_bridge","action":"factory_reset"}  → {"factory_reset":true}
{"cmd":"wifi_bridge","action":"mode","mode":"generic"} → {"mode":"generic","restarting":true}
{"cmd":"wifi_bridge","action":"cert","part":1,"hex":"<64 hex digits>"} → {"part":1,"parts":1}
```

`update` installs the pod's bridge image now, whatever the versions (`wifi_status`
`bridge.update` follows it); `reboot` restarts the bridge; `factory_reset` makes it forget its
Wi-Fi and its pairing. `mode` (firmware 4.2.9+) switches the bridge between `pod` and `generic` (`mode` in
[`wifi_status`](#wifi_status)); its network, identity and pairing stay. The answer comes before the bridge
restarts, which takes the pod off that network for some seconds. `"restarting":false`: it was in that mode
already. In `pod` mode other devices on the same switch lose their network. Bridge firmware before 0.1.10 is
refused with `BP0125` (`wifi_bridge_no_mode`, args `fw`), and during an update or a trial of new Wi-Fi
settings the bridge answers `busy`. `cert` stores the bridge's identity certificate, 128 bytes in four parts of
32 bytes (64 hex digits each), in any order; with the fourth the pod sends it to the bridge and
replies `"stored":true`, then checks the bridge's identity again (`genuine` in `wifi_status`).
`cert` runs over the USB link only (else `BP0043`). Without a bridge: `wifi_bridge: no Wi-Fi
bridge on the Ethernet port`; the bridge's own refusals come back as `Wi-Fi bridge: <code>: <detail>`.
The bridge's state is in [`wifi_status`](#wifi_status), its networks in
[`wifi_scan`](#wifi_scan--the-networks-the-pods-wi-fi-sees). Up to firmware 3.10.13 this was the USB
console's `bridge`.

### `usb_reattach` — enumerate on USB again

```json
{"cmd":"usb_reattach"}
→ {"status":"ok","data":{"reattach":true}}
```

About 0.4 s after the reply the pod drops off the USB bus for half a second and connects again, so
the computer enumerates the console and the network adapter anew: macOS ignores a network adapter
that appears while the screen is locked. Over the USB link itself the connection then drops;
connect again. Up to firmware 3.10.13 this was the USB console's `usb-reattach`.

### `eth` — wired link control and diagnostics

| Request | Tier | Reply |
|---|---|---|
| `{"cmd":"eth","action":"stats"}` | T0 | `{"phy_ok":true,"link":true,"aneg_done":true,"phy_mode":"100FD","mac_mode":"100FD","rx_good":..,"rx_crc":..,"tx_good":..,...}` |
| `{"cmd":"eth","action":"refclk"}` | T0 | `{"clock_hz":50000012,"ppm":0,"on_hsi":false}`: the PHY's 50 MHz RMII clock against the MCU crystal; drops the link for about 200 ms |
| `{"cmd":"eth","action":"stop"}`, `"start"`, `"restart"` (the default) | T2 | the action name; `start` and `restart` reset the PHY and get a new DHCP lease |
| `{"cmd":"eth","action":"speed","mbit":100,"duplex":"full"}` | T2 | `{"speed":100,"duplex":"full"}`; `mbit` `0` returns to autonegotiation, `duplex` defaults to half |
| `{"cmd":"eth","action":"loopback","mbit":100,"n":200}` | T2 | `{"mbit":100,"sent":200,"received":200,"intact":200,"corrupt":0,"crc":0,"align":0,"tx_fail":0}`: a PHY loopback test, `n` 1..1000 |

Errors: `"eth action must be stop|start|restart|stats|speed|refclk|loopback"`, `"eth speed needs
mbit (0 = autoneg, 10 or 100)"`, `"eth speed mbit must be 0 (autoneg), 10 or 100"`, `"eth loopback
mbit must be 10 or 100"`, `"eth loopback: timed out"`.

### `speedtest` — cloud throughput probe

Used by the server's speed test over a byte tunnel (`POST /api/benchpod/devices/{id}/speedtest`).

```json
{"cmd":"speedtest","dir":"up","bytes":1048576}
```

`bytes` defaults to 1 MiB and is capped at 64 MiB. `up` (the default): the pod sends `bytes`
synthetic bytes, then `{"speedtest":"done","bytes":N}`. `down`: the pod counts and discards the
next `bytes` bytes, acking every 8 KB with `{"speedtest":"ack","bytes":N}` and finishing with
`{"speedtest":"done","bytes":N}`.

---

## Firmware and blob updates (OTA)

An update is staged in PSRAM, checked (SHA-256, signature, fit) and only then written. The
firmware itself goes to the MCU flash; the blob targets go to slots in the W25Q flash: `gw0` and
`gw1` (the two iCE40 images) and `ca` (a company CA, see
[`cloud_ca`](#cloud_ca--cloud_proxy-company-ca-and-http-proxy-for-the-cloud-link)). Over the
cloud the server sends the image as WS `ota.*` frames. `esp`, the ESP32-C3 Wi-Fi image (boards with
the C3 only), is not kept on the pod: it is written from the staging straight into the C3 (see
`ota_commit`). Over the cloud the server sends the image as WS `ota.*` frames; over the LAN the image goes in base64url
`ota_data` chunks, also over the USB network adapter (the USB console's `upload-*` commands are gone
from firmware 3.9.0; see [usb-serial-interface.md](usb-serial-interface.md)). Most clients use `benchpod firmware install`
or the web app instead of these commands.

One transport holds an update session at a time. Every `ota_*` reply carries the session:

```json
{"status":"ok","data":{"state":"receiving","target":"firmware","received":65536,"size":563696,
 "frames_seen":0,"sig":"ok","sig_key":"<key id>","owner":"lan:1","error":""}}
```

`state` is `idle`, `receiving`, `verified`, `error`, `installed` or `applying` (an `esp` image is
being written into the ESP32-C3). `sig` is the signature check of
the last begin: `none`, `ok`, `format`, `unknown-key`, `signature`, `target`, `image` or
`revoked-key` (a key this pod revoked with [`sig_lock`](#sig_lock--lock-the-signature-policy-for-good)). `owner` is
`cloud`, `usb`, `lan:N` or `""`.

**Format 2 manifests** (feature `ota_sig_format2`; [firmware-signing.md](design/firmware-signing.md),
"Format 2"): a `.sig2` is 3,100 bytes, Ed25519 and a post-quantum HSS/LMS signature, and passes
only when both verify. Send its first 128 bytes as `sig` in `ota_begin`, and the other 2,972 bytes as
data right after the image (offset = `size`); `size` and `sha256` stay the image's. The begin
checks the Ed25519 signature, `ota_end` the image and both signatures. `received` then counts the
LMS part too. Format 1 (`.sig`, 128 bytes) is still accepted. The `bridge` target takes format 1
only.

| Command | Fields | What it does |
|---|---|---|
| `ota_begin` | `size`, `sha256` (64 hex), optional `target` (`gw0`, `gw1`, `gw2`, `esp`, `bridge`, `xip`, `xip_prog`, `ca`, `tls`; none = firmware), `version`, `sig` (base64url signed manifest) | Starts a session. The signature is checked here against the [signature policy](#sig_policy--which-firmware-and-blob-updates-the-pod-accepts) (the `ca` and `tls` targets are configuration and are not signed; `bridge`, the Wi-Fi bridge's firmware, always needs a good signature because the bridge checks it again, and so does `esp` from firmware 3.10.7). From firmware 4.0.0 every code image (firmware, gateware, `esp`) needs a good signature on every transport, and a signed firmware below the rollback floor is refused (same section). `xip` is code the pod runs straight from its W25Q (blob `blob-xip.bin`, made by the same build as the firmware): it is listed by `blob_status` and accepted only on boards that can run it, and only the image the running firmware was built with (another one is refused with `ota_begin`'s `error` "this xip image was not built with this firmware"). `xip_prog` is the second such image (the `prog_flash` protocols, `blob-xip_prog.bin`) under the same rules (signing target 10). |
| `ota_data` | `offset`, `data` (base64url) | Writes one chunk at a byte offset. |
| `ota_end` | none | Checks the SHA-256, both signatures of a format 2 manifest (and, for the firmware, that the image fits this MCU's flash and can enforce the policy); `state` becomes `verified` or `error`. |
| `ota_status` | none | The session, from any transport (T0). `fw_boot` is the state of the running firmware in the loader's boot log: `confirmed`, `trial` (new, not yet healthy for 15 s), `pending`, `rolled-back` (the last update did not come up and the previous firmware was put back), `none` (installed by DFU or by an older firmware, no update since: the next update first saves the running firmware in the W25Q as its rollback source) or `no-loader`. `blobs_stale` is true when the W25Q code images (xip, xip_prog) do not match this firmware and could not be restored from the copy kept with its firmware slot: run `install-blobs`. `sig_policy` (feature `sig_lock`) is `pq-required` once [`sig_lock`](#sig_lock--lock-the-signature-policy-for-good) latched format 2, else `format1-allowed`. `loader_version` (feature `loader_update`) is the running loader's version (0: a loader from before 4.0.9), and `loader_update` the last [`loader_update`](#loader_update--replace-the-boot-loader) since boot: `idle`, `done` or `failed`. |
| `ota_abort` | none | Drops the staged image. |
| `ota_selftest` | none | Checks the firmware install path without installing anything: the loader is below the firmware, its boot log reads, and the W25Q can hold both firmware slots. Replies `{"selftest":"pass"}`; the console log says what was found. |
| `ota_commit` | none | Firmware: replies `{"committing":true}`, stores the image in a W25Q firmware slot and resets; the loader installs it and puts the previous firmware back if the new one does not boot healthy three times. A power cut at any point ends with the old or the new firmware running. A blob: writes the slot and replies with the session. `esp`: replies with `state` `applying` and writes the image into the ESP32-C3 in the background (about 2 minutes, Wi-Fi down meanwhile; a commit sent over Wi-Fi may lose its reply), then `state` becomes `installed`, or `error` with the reason (the C3 is then left without a usable image). Poll `ota_status` until then: nothing may begin, abort or overwrite the session meanwhile, and captures and uploads answer busy. |

Refusals:

| Condition | Message |
|---|---|
| `size` or `sha256` missing | `"missing size/sha256"` |
| Unknown `target` | `BP0060` (`ota_unknown_target`) |
| `ca` from Ethernet or Wi-Fi (the USB network adapter may) | `BP0042` (`setting_cloud_or_usb`, setting `cloud_ca`) |
| Another transport holds the session | `BP0051` (`update_in_progress`, args `target`, `holder`). Within the LAN, a second connection is refused while the one holding the session is open; once it closes, the next LAN connection takes the session over. A session with no progress for 30 s may be replaced or aborted from any transport. The ota replies carry `"owner"`: `"cloud"`, `"usb"`, `"lan:N"` or `""` |
| A capture or upload is running | `BP0047` (`pod_busy`) |
| Safe mode turned the PSRAM off | `"safe mode: iCE40/PSRAM are off. Unplug and replug the pod"` (the gate) |
| Size, hash or chunk problems | `"bad size"`, `"bad sha256"`, `"chunk out of range"`, `"incomplete image"`, `"sha256 mismatch"`, `"invalid data"`, `"missing data"` |
| `ota_end` of a format 2 session without the whole LMS part after the image | `"incomplete image: format 2 LMS part missing"` |
| `ota_end` of a format 2 session whose LMS signature does not verify (or names an unknown LMS key) | `"signature: signature (the post-quantum part)"` (`"signature: unknown-key (...)"`) |
| `ota_begin` of `bridge` with a format 2 manifest | `"signature: format (the bridge takes format 1 manifests)"` |
| `ota_begin` with a format 1 manifest after `sig_lock` latched format 2 | `"signature: format (this pod requires format 2: send the .sig2)"` |
| A manifest signed by a revoked key (Ed25519 at the begin, LMS at the end) | `"signature: revoked-key"` (`"signature: revoked-key (the post-quantum part)"`) |
| The policy refuses the signature | `"signature: <result>"` |
| The image could not enforce `required` | `"image cannot enforce signatures (policy required)"` |
| `ota_commit` before a successful `ota_end` | `"no verified image staged"` |
| `ota_end` of firmware without the loader layout (older than the loader) | `"image has no boot loader layout (older than this firmware: install it by DFU)"` |
| `ota_commit` of firmware while the running firmware is on trial | `"the running firmware is not confirmed yet: try again in a minute"` |
| `ota_commit` of unsigned firmware (policy not `required`) | `"the boot loader installs signed firmware only"` |
| `ota_commit` of firmware when the running firmware (installed by DFU or by an older firmware) cannot be saved in the W25Q as the rollback source | `"could not save the running firmware in the W25Q as the rollback source"` |
| Any `ota_*` that would change the session while an `esp` image is written into the C3 | `BP0048` (`storage_bus_busy`) |
| `esp` on a board without the ESP32-C3 | `"this BenchPod has no ESP32-C3: it takes no esp image"` |
| `ota_commit` of `esp` while the `xip` slot is empty or from another build (the ROM-loader code that writes the C3 runs from it) | `"install the xip blob first (benchpod install-blobs)"`; the C3 is not touched. Install `xip` before `esp` (`install-blobs` does) |
| `ota_selftest` while the hardware is busy | `BP0047` (`pod_busy`); a failed test is `"ota selftest failed (see console log)"` |

### `blob_status` — what the W25Q slots hold

Reads the cached slot headers (no bus access).

```json
{"status":"ok","data":{"blobs":[
  {"name":"gw0","state":"ok","present":true,"size":135100,"version":47,"sha256":"<hex>"},
  {"name":"gw1","state":"ok","present":true,"size":135100,"version":47,"sha256":"<hex>"},
  {"name":"esp","state":"outdated","present":true,"size":1048576,"version":3,"sha256":"<hex>"}]}}
```

It lists the release slots: `gw0`, `gw1`, `gw2`, `esp`, `bridge` (the Wi-Fi bridge's firmware, which the pod keeps ready and relays when a bridge is plugged in and runs an older version) and, on boards that can run code from the W25Q, `xip` and `xip_prog` (that code, two images: their `state` is `ok` only for the image built with the running firmware). From this firmware on, every board lists `xip` and `xip_prog`, also pods with the ESP32-C3: they use the W25Q space where older firmware kept a copy of the C3's image (`esp` now goes straight into the C3); the company CA is read with `cloud_ca`.

`state` compares the slot with what this firmware was built with: `ok` (exactly that blob),
`outdated` or `missing` (an installer should send it), or `unknown` (this build expects nothing in
particular).

`esp` is listed only on a board with the ESP32-C3 (digital v3r3 and later have none). It is not a
slot: it describes the image the C3 runs, as recorded when the pod last wrote one into it. On a pod
updated from firmware that kept a copy in the W25Q, that copy is reported until the first `esp`
update. `present` is false, and `state` `missing`, when the last write into the C3 failed, or when
the C3 does not start and the pod has no copy to reinstall it from.

### `usb_hid` — HID interfaces and input reports

Firmware 4.0.3 and later (feature `usb_hid`). With [`usb_host`](#usb_host--usb-host-mode) on and a
board mounted, this lists the board's HID interfaces (the first two of a composite device) with
their report descriptors, and catches the input reports it sends: a keyboard's keys, a mouse, a
gamepad, a custom HID device. The pod keeps the device's default (report) protocol and does not
send anything to it; the reports come from its interrupt IN endpoint.

A capture catches the reports. `capture` true starts it on all HID interfaces at once: every report
goes into one ring of 64 (heap memory, freed when the capture ends), tagged with its interface and the
milliseconds since the capture started, whether or not a `read` is running. `read` drains the ring.
`capture` false stops it and frees the ring. The capture also ends when the board detaches (a board
that resets and enumerates again needs a new `capture` true) and when host mode ends.

```json
{"cmd": "usb_hid"}
{"status": "ok", "data": {"attached": true, "interfaces": [{"instance": 0, "interface": 0,
  "protocol": "keyboard", "descriptor_len": 63, "descriptor_offset": 0, "truncated": false,
  "descriptor": "05010906a101050719e029e715002501750195088102..."}]}}
{"cmd": "usb_hid", "capture": true}
{"status": "ok", "data": {"capturing": true, "buffered": 0, "dropped": 0}}
{"cmd": "usb_hid", "read": true, "count": 8, "timeout_ms": 5000}
{"status": "ok", "data": {"reports": [{"ms": 812, "instance": 0, "data": "0000040000000000"},
  {"ms": 830, "instance": 1, "data": "00010000"}, {"ms": 920, "instance": 0, "data": "0000000000000000"}],
  "count": 3, "dropped": 0, "capturing": true}}
{"cmd": "usb_hid", "capture": false}
{"status": "ok", "data": {"capturing": false, "buffered": 0, "dropped": 0}}
```

| Argument | Description |
|---|---|
| `capture` | `true` starts the capture (nothing happens when it already runs), `false` stops it and frees the ring (works in every state). |
| `read` | `true` returns reports from the ring. Without `capture` or `read` the command lists the interfaces. |
| `count` | With `read`: return at most this many reports, 1 to 32 (default 1). |
| `timeout_ms` | With `read`: when the ring holds no report (of the asked instance), wait up to this long for one, 1 to 10000 (default 2000). A ring that holds a report answers at once. The reply holds what is there, possibly none. |
| `instance` | With `read`: only the reports of this HID interface (0 or 1); the other reports stay in the ring. With the list: only this interface. By default every one. |
| `offset` | With the list: where each report descriptor starts, in bytes (default 0). The descriptors share one reply; a long one is cut (`truncated` true) and read on with `offset`. |

| Field | Description |
|---|---|
| `interfaces[]` | `instance` (the number to pass back), `interface` (the USB interface number), `protocol` (`keyboard`, `mouse` or `none`), `descriptor_len` (0 when the pod could not read it), `descriptor` (hex from `descriptor_offset`) and `truncated`. |
| `reports[]` | `ms` (since the capture started), `instance` and `data` (hex of the report as sent; with several report IDs the first byte is the ID). Reports are cut at 64 bytes. |
| `capturing` | Whether the capture runs. A `read` that comes back with `capturing` false found it ended (the board detached or host mode ended). |
| `buffered`, `dropped` | In the reply of `capture`: the reports waiting in the ring, and the reports that arrived while the ring was full, since the capture started (a full ring drops the newest, so keys pressed while nobody reads are not lost until 64 are waiting). In the reply of `read`, `dropped` is the same running count. |

A `read` while no capture runs starts one and leaves it running (the way it behaved before the
capture existed, but now the reports between two reads are kept); stop it with `capture` false. The
whole command is refused (plain error) when host mode is off, no HID interface is mounted, or a
`usb_flash` or `usb_check` is running; `usb_flash` and `usb_check` are in turn refused while a capture
runs. The pod keeps `usb_host` on only for its own timeout, so renew it for a long capture.

### `usb_flash` — flash a board over USB

Firmware 4.0.3 and later (feature `usb_flash`). The pod flashes a board on its USB host port
([`usb_host`](#usb_host--usb-host-mode)) from a file uploaded with `load_bin` and `"psram": true`,
the way a computer would:

- `uf2`: UF2 bootloaders (Raspberry Pi Pico and Pico 2, Adafruit and Seeed boards, tinyuf2) take
  the UF2 file's blocks on the drive they show.
- `file`: drag-and-drop loaders such as DAPLink (NUCLEO, nRF DK, micro:bit) take a file copied onto
  their drive.
- `dfu`: USB DFU loaders, and ST's DfuSe in every STM32's ROM bootloader (BOOT0 high at reset) and
  boards such as the Black Pill. For DfuSe the pod reads the flash layout from the loader, erases
  the sectors the image covers and writes it at `address`.
- `teensy`: the Teensy loader (Teensy 3.x, 4.0, 4.1, MicroMod; press the button or use the 1200
  baud touch to start it). Blocks of 0xFF are skipped.
- `avr`: the Arduino AVR bootloaders over the board's USB serial port. The pod finds the one the
  board runs: Caterina (Leonardo, Micro, Pro Micro, Feather 32u4; a board running its sketch gets
  the 1200 baud touch first), optiboot and the older Nano bootloader (Uno, Nano, Pro Mini, after a
  DTR reset at 115200 then 57600 baud), and the Mega 2560 bootloader. Every page is read back and
  compared.
- `samd`: the Arduino SAMD bootloader (Zero, MKR, Nano 33 IoT, and the Adafruit and Seeed SAMD
  bootloaders, which answer the same way), after the 1200 baud touch. The pod reads the flash size
  from the chip, erases from `address` to the end, writes, reads back and compares, then resets the
  board. `address` is where the sketch starts: `0x2000` on a SAMD21, `0x4000` on a SAMD51. The
  bootloader below it is refused.
- `esp`: an ESP32 chip's ROM loader over the board's USB: its own USB serial port (C3, C6, S3, H2)
  or the USB-serial chip of a dev kit (CP210x, CH34x, FTDI). The pod resets the chip into its
  loader with DTR and RTS as esptool does, writes the image at `address` (0 for a merged image) and
  checks its MD5 on the chip. A dev kit's chip runs at 460800 baud for the write.
- `picoboot`: a Raspberry Pi Pico (RP2040) or Pico 2 (RP2350) in BOOTSEL (USB ID 2E8A:0003 or
  2E8A:000F), through the vendor PICOBOOT interface next to its UF2 drive. The pod takes exclusive
  access, leaves XIP mode, erases the 4 KB sectors the image covers, writes 256-byte pages, reads
  every page back and compares it with the file, then reboots the board into the new program. Unlike
  `uf2`, a page that did not stick fails the flash (`a page read back different from what was
  written`). Any other board is refused (BP0084).

Serial ports: CDC ACM (a board's own USB), and the FTDI, CP210x and CH34x USB-serial chips.

The image for `dfu`, `teensy`, `avr`, `samd`, `esp` and `picoboot` is a binary with its start `address` (the SDK
converts `.hex` and `.dfu` files). The flash runs in the background; poll `usb_flash` for its
state.

```json
{"cmd": "usb_host", "enabled": true, "port": "usb_a", "timeout_s": 120}
{"cmd": "usb_flash", "mode": "uf2", "len": 204800}
{"cmd": "usb_flash", "mode": "file", "name": "FIRMWARE.BIN", "len": 61440, "check_fail_txt": true}
{"cmd": "usb_flash", "mode": "dfu", "address": "0x08000000", "len": 131072}
{"cmd": "usb_flash", "mode": "teensy", "address": 0, "len": 262144}
{"cmd": "usb_flash", "mode": "avr", "len": 10240}
{"cmd": "usb_flash", "mode": "samd", "address": "0x2000", "len": 51200}
{"cmd": "usb_flash", "mode": "esp", "address": 0, "len": 1048576}
{"cmd": "usb_flash", "mode": "picoboot", "address": "0x10000000", "len": 262144}
{"cmd": "usb_flash"}
{"status": "ok", "data": {"running": false, "have_result": true, "mode": "file", "name": "FIRMWARE.BIN",
  "len": 61440, "address": 0, "protocol": "", "phase": "done", "done": 120, "total": 120, "result": "ok",
  "ok": true, "ms": 1840, "note": ""}}
{"cmd": "usb_flash", "abort": true}
```

| Argument | Description |
|---|---|
| `mode` | `uf2`: the file is a UF2 file; its 512-byte blocks are checked and written to the drive in order. `file`: any file (`.bin`, `.hex`), written to the drive's FAT12, FAT16, FAT32 or exFAT file system as `name`. `dfu`: a binary for a USB DFU or STM32 DfuSe loader. `teensy`: a binary for the Teensy loader. `avr`, `samd`, `esp`: a binary for the board's bootloader on its USB serial port. `picoboot`: a binary for an RP2040 or RP2350 in BOOTSEL. Without `mode` the command reads the state. |
| `address` | `dfu` with a DfuSe loader: the flash address the image starts at (`"0x08000000"` for an STM32's flash). `teensy`: the loader address of the image (0 for a whole image). `avr`: the byte address (0 for a sketch). `samd`: the flash address (`0x2000` on a SAMD21). `esp`: the flash offset (0 for a merged image, `0x10000` for an application). `picoboot`: the flash address (default `0x10000000`, the start of flash), a multiple of 4096 inside the 16 MB window. A number or a `0x` string. |
| `block` | `teensy`: the loader's block size, 1024 (default) or 512 (Teensy LC). |
| `leave` | `dfu`, `teensy`, `avr`, `samd`, `esp`, `picoboot`: `false` keeps the board in its loader at the end (`picoboot`: in BOOTSEL, with its drive writable again); by default it starts the new firmware. Some bootloaders (optiboot, Caterina) start the sketch on their own after a few seconds anyway. |
| `name` | With `mode` `file`: the file name, an 8.3 name such as `FIRMWARE.BIN`. A file of the same name is replaced. |
| `len` | Bytes of the uploaded file to write. |
| `check_fail_txt` | `file`: after the copy, wait up to 10 s for the drive to come back (a DAPLink loader re-enumerates), read `FAIL.TXT` from its root directory and, when it is there, end with the result `the loader reported a failure` and its first line in `note`. If the drive does not come back, the result stays `ok` and `note` says FAIL.TXT was not checked. Off by default. |
| `verify` | `uf2`: after the last block, if the drive is still (or again) the loader, compare each block of the file with the drive's `CURRENT.UF2` (the loader's flash contents; Raspberry Pi RP2040 and RP2350 loaders). Only works when the loader stays in BOOTSEL after the write, as with a UF2 file that keeps it there. If the board left its loader (the normal case) the result stays `ok` and `note` says `verify skipped: the board left its bootloader`. A difference ends with `the drive's flash contents differ from the file` and the block in `note`. Off by default. |
| `time` | `file`: seconds since 1970 (UTC, 2020 to 2099) for the dates and times of the new file's directory entry. The pod has no clock, so the client sends its own; left out, the entry says 2026-01-01 00:00:00. |
| `abort` | `true` stops a running flash. |

| Field | Description |
|---|---|
| `running` | A flash is in progress. While it runs, captures, DAC playback, uploads and updates are refused with BP0048. |
| `protocol` | `avr`: the bootloader found, `avr109`, `stk500v1` or `stk500v2`. `samd`: `sam-ba`. `esp`: the chip, such as `ESP32-S3`. Empty otherwise. |
| `phase` | `uf2` and `file`: `start`, `uf2`, `directory`, `free space`, `data`, `fat`, `entry`, `done` (FAT32 adds `new directory block`, `old file`, `fsinfo`; exFAT adds `new directory block`, `bitmap`, `fat`, `old file`, `entry`; the read-back adds `wait for drive`, `find file`, `read file`, `verify`). `dfu` and `teensy`: `start`, `descriptors`, `layout`, `erase`, `address`, `write`, `leave`, `done`. `picoboot`: `start`, `descriptors`, `erase`, `write`, `verify`, `leave`, `done`. `avr` and `samd`: `start`, `touch`, `reattach`, `reset`, `sync`, `info`, `erase`, `write`, `verify`, `leave`, `done`. `esp`: `reset`, then the ESP32 flasher's phases (`sync`, `data`, `md5`, ...). |
| `note` | What the read-back found: `FAIL.TXT`'s first line, `verified N blocks`, `verify skipped: ...`, or empty. |
| `done`, `total` | Sectors (`uf2`, `file`), blocks (`dfu`, `teensy`, `esp`), steps (`picoboot`: sectors erased, then pages written, then pages read back) or bytes (`avr`, `samd`: written, then verified) of all. |
| `result`, `ok` | The outcome once it ended: `ok`, `aborted`, or what went wrong (the drive did not take a sector, the file is not a UF2 file, no FAT12, FAT16, FAT32 or exFAT file system, no room for the file, the board has no DFU interface, the image does not fit the loader's flash layout, the loader reported an error (for `picoboot` with its status code), the board is not a Teensy in its loader, the board is not an RP2040 or RP2350 in BOOTSEL, a page read back different from what was written, no bootloader answered on the serial port, what the board holds is not the image, the image would overwrite the bootloader, ...). |

The pod keeps `usb_host` on while a flash runs. The flash logic of every mode, `esp` included, runs from
the pod's W25Q (`xip`), so it needs the `xip` blob of the running firmware; `esp` uses the same
flasher as `esp_flash`, and is refused while another ESP32 flash runs. Refusals: BP0084 (`usb_flash_refused`, arg
`why`: host mode off, no drive mounted, device or serial port attached, nothing staged, a bad mode, name or length), BP0083 (the W25Q
code), BP0048 (the storage bus is busy).

### `usb_serial` — USB serial port state

Firmware 4.0.3 and later (feature `uart_usb`). The pod, hosting the board
([`usb_host`](#usb_host--usb-host-mode)), can open the board's USB serial port like a UART: a CDC ACM
port (the board's own USB: ESP32-S3 and C3, Pico, nRF52840, ...), or the FTDI, CP210x or CH34x chip
of a dev kit. A test reads the boot log over the cable the board was flashed through. It is opened
with [`uart_proxy_start`](#uart_proxy_start--transparent-uart-bridge) and `"port":"usb"`, and the
bytes flow over that connection. `usb_serial` only reports the state (read only):

```json
{"cmd": "usb_serial"}
{"status": "ok", "data": {"open": true, "baud": 115200, "frame": "8N1", "dtr": true, "rts": true,
  "bridge": "cdc", "rx_buffered": 0, "rx_dropped": 0, "tx_total": 0, "rx_total": 0, "port_present": true}}
```

`open` is true while a `uart_proxy_start` with `"port":"usb"` session runs. `bridge` is `cdc` (the
board's own USB) or the chip (`ftdi`, `cp210x`, `ch34x`, `pl2303`). `rx_buffered` is what waits in
the 4 KB receive ring (heap memory, freed when the session ends). `rx_dropped` counts bytes lost
because the ring was full, `rx_total` and `tx_total` all bytes received and sent since the open.
`port_present` is true when the board has a serial port the pod can open (while open: while it is
there). DTR and RTS read false when the console is closed.

### `usb_check` — check the board's USB firmware

Firmware 4.0.3 and later (feature `usb_check`). The pod hosts the board on its USB port
([`usb_host`](#usb_host--usb-host-mode)) and, with the board's USB power (VBUS) wired to target-power
eFuse 1 (the internal 5 V rail, `target_power` eFuse 1, switched on), it can measure what a computer
cannot. A check runs in the background; poll `usb_check` for its state and result. Only one check
runs at a time, and `usb_flash` is refused while one runs (and the other way round). The check's
steps run from the pod's W25Q (the `xip` blob of the running firmware) and the check holds that
image for as long as it runs: captures, DAC playback, uploads and updates answer BP0048 meanwhile.

```json
{"cmd": "usb_check", "test": "enumerate", "count": 10, "off_ms": 500}
{"cmd": "usb_check", "test": "power", "duration_ms": 3000}
{"cmd": "usb_check", "test": "suspend", "settle_ms": 200, "duration_ms": 1000}
{"cmd": "usb_check", "test": "reset", "count": 20}
{"cmd": "usb_check", "test": "replug", "count": 10, "off_ms": [5, 20, 100, 500]}
{"cmd": "usb_check"}
{"cmd": "usb_check", "abort": true}
```

| Argument | Description |
|---|---|
| `test` | `enumerate`, `power`, `suspend`, `reset` or `replug` (below). Without `test` the command reads the state. |
| `count` | `enumerate` (default 10) and `reset` (default 20): cycles, 1 to 200. `replug` (default 10): cycles per length, 1 to 100. |
| `off_ms` | `enumerate`: how long eFuse 1 stays off, 50 to 10000, default 500. `replug`: a number or a list of up to 6 dropout lengths in ms, 1 to 5000, default `[5, 20, 100, 500]`. |
| `timeout_ms` | `enumerate`, `reset`, `replug`: how long to wait for the board after each cycle, 500 to 30000, default 5000. |
| `duration_ms` | `power` (default 3000) and `suspend` (default 1000): the measuring time, 200 to 60000. |
| `settle_ms` | `suspend`: the wait after the bus is suspended before measuring, 20 to 5000, default 200. |
| `abort` | `true` stops a running check. eFuse 1 and the bus are put back as they were. |

The tests:

- `enumerate`: power-cycles the board through eFuse 1 (off for `off_ms`) `count` times and times
  power-on to its pull-up on the port (`connect_ms`), to its device descriptor (`descriptor_ms`)
  and to mounted (`mount_ms`), each as `min`, `avg`, `max`. A cycle fails when the board never
  shows its pull-up (`no_connect`), enumeration stalls (`stuck`) or it is not mounted within
  `timeout_ms` (`timeout`). Times have about 2 ms resolution. If the board still sits on the bus
  2.5 s after the rail went off, the check stops with the error `not_powered_by_efuse1`.
- `power`: samples eFuse 1's current for `duration_ms` and compares the average (`avg_ua`) with the
  configuration's `bMaxPower` (`limit_ma`). `verdict`: `ok`, `avg_over` (the average is above the
  limit), `peak_over` (a sample is more than 25 % above it: USB allows a short inrush) or `no_limit`
  (the configuration declares 0 mA). Pass is `ok`. The monitor's resolution is about 0.1 mA.
- `suspend`: stops the SOFs so the board enters suspend, waits `settle_ms`, measures eFuse 1's
  current for `duration_ms` and compares the average with the 2.5 mA a bus-powered device may draw
  suspended (`limit_ua`; `current`: `ok`, `avg_over`, or `skipped` when the board's configuration
  says it is self-powered). Then it resumes the bus and checks the board still answers a
  GET_STATUS request. `suspend_ok` is false when the pod could not suspend the bus (`susprdy` is
  the peripheral's report, `sof_stopped` whether the frame counter really stood still). `resume`
  is `signaling` when resume signaling restarted the bus and `failed` when it did not; then the
  pod resets the bus and `recovered_by_reset` says whether the board came back. Pass needs a
  working suspend, a resume by signaling, a board that answers and the current within the limit.
  However the test ends (pass, fail, `abort`), the pod puts the bus back first: it clears the
  suspend and resume bits and checks that the frame counter counts again, and when the bus does
  not come back, or the board still does not answer after a bus reset, it re-initializes the port
  (host mode stops and starts again, like `usb_host` off and on) and says so: `port_reinit` true,
  and `reinit_ok` whether the board enumerated and answered afterwards. When host mode ends during
  the test, the role switch itself resets the port.
- `reset`: issues `count` port resets to the mounted board and times each until it is mounted
  again (`reenumerate_ms`). Failures are `timeout` and `stuck`. `identity_changed` counts boards
  that came back with another vendor or product ID, which also fails the check.
- `replug`: for each length in `off_ms`, switches eFuse 1 off for that long `count` times. Each
  cycle ends `reenumerated` (the board dropped off the bus and enumerated again), `stayed` (it never
  left the bus and still answers a GET_STATUS request: its capacitance carried it through) or
  `failed` (not back within `timeout_ms`, stuck, or mounted for the host but not answering). Pass
  needs no `failed`. Dropout lengths have about 2 ms of jitter.

The reply (about 1 KB at most) is the same for every test:

| Field | Description |
|---|---|
| `running`, `have_result` | A check is in progress; the last one has ended. Neither before the first check. |
| `test`, `phase`, `done`, `total`, `ms` | The test, its phase (`power_off`, `power_on`, `gap`, `reset`, `sample`, `suspend`, `settle`, `measure`, `resume`, `check`, `recover`, `done`), progress (cycles, or ms for `power` and `suspend`) and the time so far. |
| `pass`, `error` | When it ended: the verdict, and why it stopped early: `aborted`, `host_stopped`, `not_powered_by_efuse1`, `no_device`, `monitor_error`, `efuse_error`, `bus_busy`, `bus_timeout`. Empty when the check ran to its end. |
| `result` | The numbers of the test (above), with the board's `vid` and `pid`. |

Currents are in uA, the eFuse 1 monitor's reading (the board's own draw, not the pod's). Suspend
uses the peripheral's own suspend and resume registers, which TinyUSB's host driver does not use;
the bus is resumed at the end of every check. eFuse 1 is put back on if the check turned it off.

Refusals: BP0087 (`usb_check_refused`, arg `why`: bad argument, host mode off, no board enumerated,
a USB flash, another check or a power profile running), BP0088 (`usb_check_no_efuse_power`: eFuse 1
is off, for every test but `reset`), BP0083 (`xip_unavailable`: the `xip` blob is missing or from
another build; install the blobs).

### `xip` — code that runs from the W25Q

Install all three code blobs from the same build as the firmware, including after a development
DFU update. A mismatched blob prevents the affected operations from running (BP0083).

| Blob | Operations |
|---|---|
| `xip` | USB flash and checks, ESP ROM loader and C3 flash. At offset 64 KiB, a separate maintenance image handles LAN certificate creation and, in RAM builds, calibration writes. |
| `xip_prog` | Pin programmers and sensor definition compilation |
| `xip_seq` | Timed sequence compilation, planning, timeline operations and results |

The default build checks and copies one image at a time into a shared 64 KiB RAM buffer.
Maintenance uses only the upper 56 KiB, preserving the first 8 KiB for replay. Loading
other images can discard a waveform saved in that buffer. Finish playback and capture before
starting a self-test. The slot and the selected image have separate integrity checks.

```json
{"cmd": "xip"}
{"status": "ok", "data": {"supported": true, "mode": "mapped", "image": {"size": 124, "slot": "ok"},
  "prog_image": {"size": 98, "slot": "ok"}}}
{"cmd": "xip", "selftest": true}
{"status": "ok", "data": {"supported": true, "mode": "mapped", "image": {"size": 124, "slot": "ok"},
  "prog_image": {"size": 98, "slot": "ok"},
  "selftest": {"ok": true, "result": 2871906233, "expected": 2871906233, "begin_us": 412, "call_us": 38}}}
```

| Field | Description |
|---|---|
| `supported` | The build and board support running W25Q code. |
| `mode` | `mapped` (the CPU runs it in place), `ram` (copies the selected image to RAM first, the default) or `none`. |
| `image.size` | Expected size of the complete `xip` blob in bytes. |
| `image.slot` | The `xip` blob slot against that image: `ok`, `outdated`, `missing` or `unknown` (as `blob_status`). |
| `prog_image` | The same for the `xip_prog` image (`size`, `slot`). |
| `selftest` | Set `"selftest":true` and select `"image":"usb"` (default), `"maint"` or `"prog"`. Check the returned `selftest.image` and `ok`. Older firmware can silently test USB for an unknown name. Times are in microseconds for loading and calling the image. |

Refusals: BP0083 (`xip_unavailable`, arg `why`) when the board or the slot cannot run the image,
BP0048 while something else holds the storage bus.

### Wiring profiles: `wiring_list`, `wiring_get`, `wiring_put`, `wiring_delete`, `wiring_default`

The pod keeps its wiring profiles (which board signal is on which LA channel, the I/O voltage, the
power rail) itself, so every connection sees the same ones: LAN, USB and the cloud, from any
computer (firmware 3.10.8 and later). Up to 16 named profiles of at most 4096 bytes of JSON each, 16 KB in all. At most one
is active as the default (the one a tool uses when it names none). Names are 1 to 40 characters: lowercase
letters, digits and dashes, not starting with a dash. The SDK, CLI, MCP server and apps read and
write them for you (`bp.load_wiring`, `bp.save_wiring`, `benchpod wiring`); this is the protocol
underneath.

Saving a new profile leaves it inactive, including the first save. Activating a profile
applies the saved settings immediately and at each normal boot, including profiles saved
before an upgrade. Editing active electrical settings applies them on save. Deactivate to
clear the boot selection without deleting anything. Explicit commands can override idle settings.

When `wiring_list` reports `j1_profiles: true`, firmware owns boot restoration.
Clients must not reapply a cached voltage on connection. A failed storage write after
an electrical change leaves outputs passive. The previous selection remains stored for
the next normal boot. Read back the selection before reconnecting a DUT.

On v4 and later, `j1_3v3` (17), `j1_1v8` (18) and `can_enabled` (19–20 transceiver ready)
are optional booleans, initially false. Setting both `j1_3v3` and `j1_1v8` is also what allows both
outputs to be on at the same time (`BP0122` otherwise). CAN start wakes the transceiver. Set `la_mv` to 1800,
3300 or 5000 to drive REF (21) and enable digital I/O. Pulls need a voltage. Pin assignments
alone do not drive signals. Pin 22 is released except during reset. Only v4.1 has hardware
for REF off, signal isolation and CAN standby. Never connect a DUT supply to REF.
Activation leaves main DUT power unchanged. Each save increments the profile revision.

The supply is the profile's `supply` key: `"5v"`, `"external"`, and on a pod that switches them
(hw fact `supply_3v3_1v8`) `"3v3"` and `"1v8"` (see [Target power supplies](#target-power-supplies)).
Tools that switch power without naming a supply use the profile's. Profiles saved before 4.0.7
have the older `efuse` key (`1` or `2`): it is still read, and a profile may have both keys as long
as they name the same supply. Any other value, a `"3v3"` or `"1v8"` on a pod without them, and
`supply` and `efuse` that disagree, are refused at save time with `BP0089`.

```json
{"cmd":"wiring_list"}
-> {"status":"ok","data":{"default":"k66","profiles":[{"name":"k66","rev":3,"bytes":812},
    {"name":"nrf52840-dk","rev":1,"bytes":640}],"max_profiles":16,"max_bytes":4096,"free_bytes":14920}}
```

`wiring_get` and `wiring_put` move a profile in pieces of at most 600 bytes (base64url, no padding),
so a piece always fits the cloud command channel. Read from `offset` 0 until `offset` plus the
piece's length reaches `total`; when `rev` changes between pieces, start again.

```json
{"cmd":"wiring_get","name":"k66","offset":0}
-> {"status":"ok","data":{"name":"k66","rev":3,"total":812,"offset":0,"data_b64":"eyJ2ZXJz..."}}

{"cmd":"wiring_put","name":"k66","offset":0,"total":812,"data_b64":"eyJ2ZXJz...","if_revision":3}
-> {"status":"ok","data":{"name":"k66","received":600,"total":812}}
{"cmd":"wiring_put","name":"k66","offset":600,"total":812,"data_b64":"..."}
-> {"status":"ok","data":{"name":"k66","rev":4,"default":true}}
```

Send the pieces in order, starting at `offset` 0; the save happens with the last one. One upload
runs at a time for the whole pod: a new piece at offset 0 replaces an unfinished upload.
`if_revision` (optional, on the first piece) is the revision you loaded, or 0 for a new name: when
the pod's copy moved on since then the save is refused with `BP0009` instead of overwriting someone
else's change. The first save leaves the default unset.

```json
{"cmd":"wiring_delete","name":"nrf52840-dk"}  -> {"status":"ok","data":{"name":"nrf52840-dk","deleted":true}}
{"cmd":"wiring_default","clear":true}           -> {"status":"ok","data":{"default":null}}
{"cmd":"wiring_default"}                       -> {"status":"ok","data":{"default":"k66"}}
{"cmd":"wiring_default","name":"nrf52840-dk"}  -> {"status":"ok","data":{"default":"nrf52840-dk"}}
```

The default profile cannot be deleted (`BP0013`): deactivate or choose another first. Reading never
touches the pod's flash bus. Saving, deleting and changing the default do, so they are refused with
`BP0016` while the DAC runs or a capture holds the bus; stop the DAC first. A save survives a power
loss: the pod keeps two copies and writes the older one. Refusals: `BP0006` (a missing value),
`BP0007` (no such profile), `BP0008` (bad name), `BP0009` (revision conflict), `BP0010` (full),
`BP0011` (too large), `BP0012` (not a JSON object), `BP0089` (a supply this pod does not have), `BP0014` (piece out of order), `BP0015`
(storage failed), see [error codes](https://embeddedci.com/docs/errors).

### `emi_log` — the EMI test build's run log

Only in the EMI test build (`make EMI_TEST=1`, never released); other builds answer `"unknown cmd"`.
That build keeps every run (one power-on) in the W25Q at `0x280000`-`0x2EE000`, unused space in the
retired ESP slot (440 KB, 7,040 records of 64 bytes; no blob slot uses it, and the host tests fail if
one is added there). EMI builds up to firmware 4.0.6 kept it at `0x192000`-`0x200000`, where it
overwrote the gw2 gateware slot (sensor emulation) and could reach the wiring profiles: a
`START` record at boot (firmware version, reset cause, core clock, DAC mode, gateware version), an
`EVENT` on every change (the status LED's state, the Ethernet link lost or back, the activity
started or stopped, a recovery step with its result, an ESP32-C3 restart with its cause) and a `CHECK` with the counters (captures, errors, frames sent and dropped, link
losses, the longest DAC gap a log write caused, 0 normally). A `CHECK` is written when a value that
shows trouble changed (errors, dropped frames, link losses, the LED, the link, the DAC gap, lost
records), at most every 10 s, and once a minute when nothing changed. A quiet hour takes about 60
records, an hour with trouble all the time at most 360. 16 sectors (1,024 records) are kept erased
ahead of the write position, erased at boot before the loop starts, so a lab day never erases flash
while it runs (unless it has trouble for more than about 2.8 hours in all); the ring keeps about
6,000 records of history, about 100 quiet hours.

```json
{"cmd":"emi_log"}
{"cmd":"emi_log","offset":0,"count":16}
{"cmd":"emi_log","after":345,"count":16}
```

Without `count` it answers the log's state and the loop's (`emi_test`, the full object; `status`
carries a short one); with `count` (at most `max_count`: 16, or 12 over the cloud, so the reply fits
a connection's 2 KB send buffer) it returns that many raw 64-byte slots from slot `offset` on,
base64url without padding, in slot order, instead of `emi_test`. With `after` (a sequence number)
in place of `offset`, the read starts at the first record newer than it, and `count` is cut to the
records there are (0 when there are none): a viewer that keeps a copy asks for `after` its newest
`seq` until `count` is 0. An `after` older than the oldest record starts at the oldest. `offset` in
the reply says where the read started; `uptime_ms` is the pod's uptime, to turn a record's
`uptime_ms` in this run into a time of day. Without `count` the reply also carries `last_error` (the
loop's last failure, empty when none) and `fw`:

```json
{"status":"ok","data":{"base":2621440,"record":64,"slots":7040,"valid":345,"run":12,
  "next_seq":346,"write_slot":345,"oldest_slot":512,"queued":0,"lost":0,"written":18,"erases":4,
  "write_errors":0,"session_us_last":273,"session_us_max":2969,"glitch_us_last":0,"glitch_us_max":0,
  "dac_stops":0,"max_count":16,"uptime_ms":4821930,"offset":0,"count":16,
  "data":"RUwBAg..."}}
```

`run` is this boot's run number; `queued` records wait in RAM for the next write, `lost` found no
room there. A slot is empty (all `0xFF`) or a record: `u16 magic 0x4C45` ("EL"), `u8 type` (1
START, 2 EVENT, 3 CHECK, 4 SUM), `u8 led` (1 starting, 2 green, 3 red, 4 blue, 5 blue recovering), `u32 seq` (grows across
runs: sort by it), `u32 run`, `u32 uptime_ms`, 44 bytes of payload, and a CRC-32 (zlib's) of the
first 60 bytes; the payloads are in `stm32h563/src/emi_log.c`. `stm32h563/tools/emi/emi_log_dump.py`
reads the whole log and prints it with a summary per run.

The W25Q shares its bus with the PSRAM: a read with `count` while the EMI loop runs waits for no
capture to be in flight (else `"busy: an EMI capture is using the bus, retry in a moment"`; the loop
then holds its next capture back for 1.5 s, so a retry finds the bus free). Log writes and reads do
not interrupt the outputs: the sine plays from the gateware's BRAM table and the 0-5 V DC and
4-20 mA outputs are held by the quad DAC, none of which use the bus, so the DAC keeps running
through a W25Q session. Only a deep DAC replay (from PSRAM) would be stopped and started again;
no EMI mode plays one. A session delays the loop's next capture instead: `session_us_last`
and `session_us_max` are its time (measured on an analog v3r2 pod: 0.3 to 0.4 ms for one record,
about 3 ms for a batch of 14, about 60 ms when a sector erase comes with it (the W25Q's worst case
is 400 ms), which happens only once the 1,024 records erased at boot are used up). `glitch_us_last` and `glitch_us_max` are the
time the DAC was found stopped after a session (0 normally) and `dac_stops` how many sessions did.
The whole log (7,040 slots) downloads in about 10 s over the LAN while the loop runs.

**The LED's verdict.** The color is the verdict for a test lab: green passes every test; blue
passes criterion B (blue, fast blink: a function fails now and the pod is getting itself running
again; blue, 1 s blink: it runs again after a failure or restart); red, fast blink, fails: a
function has been failing for 60 s without a break, or the recovery below ran out of steps. Red is
not latched: a pod that comes back after a long burst test turns blue, so the lab reads the LED
60 s after each test. An eFuse trip or an iCE40 that dropped out go through this too (no red at
once), and `emi_test` and the `emi` line name the state (`led`: `green`, `blue (recovering)`,
`blue`, `red`).

**Recovery.** While the loop runs, the EMI build gets itself running again when it stays stuck
(`stm32h563/src/recovery.h`): captures of any kind (LA, ADC) that keep failing for 10 s (or one that has not finished
after 10 s) reload the iCE40 from its config flash (no write), a second time 10 s later, and when
that does not help, the STM32 resets (10 s after the last reload, 30 s after the failure began);
after that reset the loop starts 2 s into the boot instead of 10 s, so the pod runs again well
inside a minute. The last step, on a pod that can switch its own power off (`power_cycle` in
`status`'s `hw`, digital v4), is a power cycle, which also frees a chip that latched up: when captures still fail
5 s after that boot's start (or, if they worked in between, after another reload), once. Such a pod takes one reload, not two,
so its STM32 reset comes at 20 s. Other pods reset the STM32 a second time.
The [heat shutdown](#heat-shutdown) stops the loop, and its recovery with it: no restart or power cycle follows, and
`emi start` starts it again once the pod has cooled down.
An Ethernet link that stays down for 20 s, or stays up while frames keep failing
to go out, gets a PHY reset and a new DHCP request, at most every 25 s and 10 times an hour (one that helped does not count). An eFuse that trips is
a failure (blue recovering, then blue) and its supply is turned off and on again 2 s later, at most 6 times an
hour that did not help (`eFuse 1 tripped: power retry`); past that the output stays off and counts as failing (`eFuse 1 tripped: off (retry limit)`), so the LED turns red 60 s later, until `emi stop` or a power cycle. A trip is FLT held for 30 ms (3 samples 10 ms apart), so a glitch on the FLT line does not count. The EMI build never goes to safe mode after crashed boots. Limits: 6 iCE40 reloads an hour, 2 restarts (STM32 reset, power cycle; the count survives the resets), 10 PHY
resets an hour. A step that helped does not count: after 10 s without a failure (5 s for the reloads) each limit starts
afresh, so a row of hits gets its steps every time. Past a limit the LED is red while the failure lasts. Each step is an `EVENT` (kind 6, `recovery`) whose text
says what it did and how it went, e.g. `iCE40 reload ok v51`, `STM32 reset (1 of 2)` or `power cycle (2 of 2)`; the next
run's `START` then has the reset cause `recovery reset` or `recovery power`. After the recovery's power cycle
the LED is blue, not green, as after any recovery.

On a board with the built-in Wi-Fi (ESP32-C3, v3 boards) a C3 restart while the activity runs is a
failure too (blue recovering for 5 s, then blue): the pod restarts the C3 when it stops answering, reboots by
itself or fails a setup step (see [`wifi_status`](#wifi_status)), so an ESD hit that resets it
shows. Each one is an `EVENT` (kind 7, `ESP32-C3 restart`) whose text has the cause, e.g.
`C3 restart: rebooted`, and `emi_test` counts them (`c3_restarts`).

**The mode.** The loop runs an operating mode (`emi mode`, see the console's `emi` command): `ci`
(the lab's, the default), `interactive`, `sensor` or `stress`. Every start and every change is an
`EVENT` (kind 9, `mode`) whose text is the mode, e.g. `mode ci`. `emi_test` carries it as `mode`,
with `busy_permille` (the share of the last minute a capture or its read-back was in flight, in
tenths of a percent; -1 until a minute has run) and `overdue` (captures that went out 10 s or more
after they were due, this run). A capture that late counts as failing for the LED while it waits,
so a stalled loop never shows green. The short `emi_test` in `status` carries `mode` too.

**The A/B switches.** To tell which block emits, the console's `emi` switches turn blocks off one
at a time, and `emi_test` records each one: `cap` (`both`, `la`, `adc` or `off`: which captures
run), `readback` (false: captures stay in the PSRAM, the STM32 does not read them back; the
loop's capture reply is then `{"adc_samples":N,"la_samples":M,"read_back":false}` and
`capture_read` cannot resume it), `adc_clock` (`fast` or `slow`: the ADC's free-running
conversions at 400 kS/s or 400 S/s; `adc_clock_set` is false while the capture that sets it is
still to run), `power` (target power), `dac_rate_hz` (`emi dac rate`: the 1 kHz sine's sample
rate, 0 = the generator's own choice) with `dac_rate_played_hz` (the rate it plays at, 0 when no
sine plays), with `dac`, `uart_la` and `net_mbit`. The switches survive a mode change, except the
DAC choice (`emi dac`), which the mode sets; `emi defaults` gives the mode's back, except
`emi dac rate`, which only `emi dac rate auto` resets.

Things the pod counts that the LED does not show are `EVENT`s too (kind 8, `health`), checked once
a second and logged at most once per item every 10 s (eFuse reverse blocking: every 60 s) with the
count since the last one: an I2C bus clear, a capture read-back from the PSRAM that needed a retry
or failed, a CAN bus-off recovery, eFuse reverse-current blocking (`eFuse1 rev block +31`, see
`target_status`), the iCE40 losing its configuration (CDONE low) and the LA supply switching source
(the TPS2116's status pin). They do not change the LED.

The cloud link is not under test (a lab network may have no internet), so it never changes the
LED, and a drop that reconnects is only counted. A cloud link that is set up but stays down for
2 minutes is a `health` event (`cloud down 2 min: idle timeout (no pong)`), and so is its return
(`cloud back after 7 min`): the shared lab view stops updating meanwhile.

Every 10 minutes while the loop runs, also when nothing went wrong, a `SUM` record (type 4) keeps
the totals, so after a failure the log shows which one started climbing first: cloud drops and
the seconds the cloud was down this run, ESP32-C3 restarts, I2C bus clears, CAN bus-off
recoveries, PSRAM read-back retries and failures, iCE40 configuration losses this run, eFuse
reverse blocks per eFuse, Ethernet frames received with a CRC or alignment error and frames
missed for want of a receive buffer, and the Wi-Fi bridge's failed Wi-Fi transmits (its own
count). Layout after the common header: `u16` cloud drops, C3 restarts, I2C clears, CAN bus-off,
PSRAM fails, iCE40 losses at bytes 16-27, then `u32` PSRAM retries, eFuse 1 and 2 reverse blocks,
Ethernet CRC, Ethernet missed, bridge transmit errors and cloud-down seconds at bytes 28-55,
then `u16` Wi-Fi bridge restarts and silences this run at bytes 56-59.

With a Wi-Fi bridge on the Ethernet port (the lab's configuration 2: the bridge's EMC test build
puts the pod's frames on the air), the bridge is part of the equipment under test: once the pod
has seen one this run, its failures are the pod's, as `health` events and on the LED (blue
recovering, red after 60 s): a restart (`bridge restart: brownout`, the reason from the bridge's
next STATUS), no HELLO for 10 s (`bridge silent 10 s`, then `bridge back after 14 s`), and its radio
reporting that it is not transmitting (`bridge radio not transmitting`, then `bridge radio back`).
`wifi_status` `bridge` shows the bridge's last boot (`boot`), the reboots the pod saw (`reboots`) and the EMC radio (`emc`). A restart because the access
point refused the association is left out: that is the network, not the pod. The digital v3r3
and the v4 boards have no C3. A hang of the STM32 itself is the watchdog's
(about 30 s). A build with `FAULT_INJECTION=1` can make such
failures on purpose to test it (console `fault`, [docs/usb-serial-interface.md](usb-serial-interface.md#fault-injection-development-builds-only)).

**The lab page.** The EMI build also answers HTTP on port 80 of every interface it has an address
on: `http://<the pod's address>/` is a page for a test lab that shows the loop's state live (the
LED's meaning, the counters, the last error) and keeps a copy of the run log in the browser. It
fetches the newest 500 records the first time (all of them with "Load full history"), then only
what is new every 5 s, also after the network or the pod was down, and stamps records of the
running boot with the laptop's clock; "Download CSV" and "Download all (JSON)" save the copy, the
JSON with a status sample every 5 s. The page is built in from `stm32h563/tools/emi/lab_page.html`
and uses nothing from the internet. Besides `GET /` there are only two read-only paths, the two
calls the page makes: `GET /api/status` (`{"cmd":"emi_log"}`) and `GET /api/log?after=<seq>`
(`{"cmd":"emi_log","after":<seq>,"count":16}`); each answers that command's reply line as JSON.
Anything else is refused (404, or 405 for a method other than GET). HTTP/1.0, one request per
connection; a request takes one of the pod's 5 LAN connection slots while it runs.

---

<a id="scpi-reference"></a>
## SCPI reference

**Off by default from firmware 4.0.0.** Switch it on with `{"cmd":"lan_tls","scpi":true}` (over
USB or from the cloud) or `lan-tls scpi on` on the USB console; see
[`lan_tls`](#lan_tls--the-lan-api-over-tls). While it is off, a connection that starts with a
SCPI line gets one line, `SCPI is off on this BenchPod: ...`, and is closed, and mDNS has no
`_scpi-raw._tcp`. The cloud byte tunnels are not affected. Up to 3.10.13 it was always on.

Port `5025` (firmware 4.0.8, the usual raw-socket SCPI port: `TCPIP::<host>::5025::SOCKET`) speaks only SCPI, and is closed while SCPI is off. Port `8080` also speaks SCPI (IEEE 488.2, on libscpi): a connection whose first byte is not `{`
is a SCPI connection for its whole life. It stays on port `8080`, plaintext: with SCPI on, `8080`
also takes connections from Ethernet and Wi-Fi under HTTPS-only, for SCPI only (a JSON line there
gets `BP0075`). `8443` speaks it too, wrapped in TLS. Lines end with `\n`, are at most 255 bytes, and several
commands can share a line with `;`. Queries answer one line; bulk samples come as comma-separated
ASCII. Errors go to the error queue (16 deep): read them with `SYSTem:ERRor?`. The instrument
state (`SOURce`, `SENSe`, the trace) is shared by every SCPI connection. Upper-case letters are
the short form; `[...]` is optional; `#` is a number in the header (`OUTPut:POWer1`).

**VISA.** The pod is a raw socket instrument. Its VISA resource string is
`TCPIP::<address>::8080::SOCKET`: the LAN address, the pod's USB network address over USB
(`TCPIP::10.237.x.y::8080::SOCKET`, from `status.usb.ip`), or its mDNS host name
(`TCPIP::benchpod-a1b2c3.local::8080::SOCKET`). Set the termination character to `\n` for reads and
writes. From firmware 3.9.0 the pod also advertises `_scpi-raw._tcp` over mDNS on each interface (from 4.0.0 only while SCPI is on),
so VISA and LXI discovery tools list it. SCPI follows the same rules as the JSON API there: the
external LAN policy applies on Ethernet and Wi-Fi, not on the USB link.

### IEEE 488.2 common commands

| Command | Description |
|---|---|
| `*IDN?` | `EmbeddedCI,BenchPod,0,<firmware version>`, for example `EmbeddedCI,BenchPod,0,3.7.0` (the same version as JSON `status`) |
| `*RST` | Stop the DAC and restore the `SOURce`/`SENSe` defaults (sine, 1 kHz, amplitude 127, offset 128, 256 points, maximum rates) and empty the trace |
| `*CLS`, `*ESE`, `*ESE?`, `*ESR?`, `*OPC`, `*OPC?`, `*SRE`, `*SRE?`, `*STB?`, `*TST?`, `*WAI` | Standard status and synchronization commands (libscpi core) |

### System

| Command | Description |
|---|---|
| `SYSTem:ERRor[:NEXT]?` | Next error: `<code>,"<text>"`, or `0,"No error"` |
| `SYSTem:ERRor:COUNt?` | Errors in the queue |
| `SYSTem:VERSion?` | SCPI version |
| `SYSTem:PING?` | `PONG` |
| `SYSTem:WIFI:STATe?` | `READY` when an interface has an address, else `DISCONNECTED` |
| `SYSTem:WIFI:RSSI?` | Always pushes `-200` on this firmware (no RSSI) |
| `SYSTem:COMMunicate:LAN:IPADdress?` | The pod's IP |
| `SYSTem:IDENtity:PUBlic?`, `SYSTem:IDENtity:POP? "<nonce>"` | Device identity, see [SCPI equivalents](#scpi-equivalents) |

### Signal generator (DAC)

| Command | Parameter | Description |
|---|---|---|
| `[SOURce]:FUNCtion[:SHAPe] <shape>` / `?` | `SINusoid`, `SQUare`, `RAMP` or `USER` | Waveform; `USER` replays the trace |
| `[SOURce]:FREQuency <Hz>` / `?` | > 0, `HZ`, `KHZ` or `MHZ` suffix allowed; `MIN` 1, `MAX` 1e6, `DEF` 1000 | Frequency |
| `[SOURce]:VOLTage[:AMPLitude] <0-255>` / `?` | 8-bit half-scale amplitude | A level, not volts (the JSON `generate` takes volts from firmware 4.0.0; SCPI keeps the 8-bit level) |
| `[SOURce]:VOLTage:OFFSet <0-255>` / `?` | 8-bit offset | A level, as `AMPLitude` |
| `[SOURce]:SRATe <MHz>` / `?` | ≥ 0; `0` = auto | DAC sample clock, also the `USER` replay rate |
| `[SOURce]:DURation <ms>` / `?` | ≥ 0; `0` = until stopped | Output duration |
| `OUTPut[:STATe] <ON\|OFF>` / `?` | | `ON` starts the selected waveform (as `generate`, or `replay` for `USER`); `OFF` stops the DAC |

### Acquisition (ADC and LA)

| Command | Parameter | Description |
|---|---|---|
| `SENSe:SWEep:POINts <n>` / `?` | 1..4096 | Default `READ?` and `MEASure?` length |
| `SENSe:SRATe <MHz>` / `?` | ≥ 0; `0` = maximum (about 0.4) | ADC sample clock for `READ?` |
| `READ? [<n>]` | 1..4096 | Capture `n` ADC samples and return them as CSV; also fills the trace (first 2048 samples) |
| `MEASure?` | | Play one period of the `SOURce` waveform across a `POINts`-long capture (as `measure`) and return the ADC samples; also fills the trace |
| `DIAGnostic:CAPture? [<adc_n>][,<la_n>]` | each 0..128, not both 0; default 16,16 | One-trigger ADC + LA capture (ADC 100 kS/s, LA 1 MS/s): `adc_n` ADC counts, then `la_n` LA words, as CSV. Each LA word holds LA1..LA14 in its low 14 bits (bit 0 = LA1). |
| `DIAGnostic:PATTern? <pattern>[,<value>[,<n>]]` | `SINusoid`, `COUNter`, `RAMP` or `CONStant`; value 0..255 (for `CONStant`, default 255); n 1..4096 (default 256) | An 8-bit synthetic pattern as CSV (no hardware) |
| `TRACe[:DATA] <offset>,"<base64url>"` | byte offset 0..4096 | Upload one chunk of a replay trace (16-bit little-endian samples, at most 4096 bytes in total) |
| `TRACe:POINts?` | | Samples in the trace (bytes ÷ 2) |

### Digital (LA pins)

| Command | Parameter | Description |
|---|---|---|
| `DIGital:OUTPut <la>,<0\|1>` | LA 1..14 | Make the pin a gpio output at that level (the JSON `gpio` table applies) |
| `DIGital:STEP <la>,<steps>,<delay_us>[,<dir_la>[,<dir>]]` | as the JSON [`la_step`](#step-a-pulse-train) | Start a step pulse train (non-blocking) |
| `DIGital:STEP:BUSY?` | | `1` while a step train runs, else `0` |

### Target power

| Command | Description |
|---|---|
| `OUTPut:POWer<n>[:STATe] <ON\|OFF>` / `?` | eFuse `n` (1 = internal 5 V, 2 = external) on or off |
| `OUTPut:POWer<n>:FAULt?` | `1` when the eFuse reports a fault |
| `OUTPut:POWer<n>:VALid?` | `1` when the eFuse's input is valid |

### SCPI errors

| Code | When |
|---|---|
| `-200 Execution error` | The hardware is busy (a JSON capture or upload holds it), a capture or waveform failed, `OUTPut ON` with `USER` and an empty trace, `SYSTem:WIFI:RSSI?`, or a setter while a cloud job holds the pod (queries still answer) |
| `-221 Settings conflict` | DAC limits are set (`OUTPut ON`, `MEASure?`), or an LA pin belongs to another function (`DIGital:*`) |
| `-222 Data out of range` | A parameter outside the ranges above, or an eFuse other than 1 or 2 |
| `-224 Illegal parameter value` | Bad base64url (`TRACe:DATA`, `SYSTem:IDENtity:POP?`) or a bad `FREQuency` keyword |
| `-240 Hardware error` | Safe mode: the iCE40/PSRAM are off this boot, so `OUTPut`, `READ?`, `MEASure?`, `DIAG:CAP?`, `TRACe:DATA` and `DIGital:*` are refused (the error text is the JSON refusal) |
| `-241 Hardware missing` | The digital-only board has no analog front end: the analog commands are refused (`DIAG:CAP?` for the LA alone still works) |
| `-300 Device specific error` | `DIGital:STEP` while a step train is running |
| `-310 System error` | The device identity is not available |
| Other libscpi codes | Malformed input, for example `-113 Undefined header` |

After firmware 4.3.0 the parser follows IEEE 488.2 more strictly (libscpi 3.0):

- Syntax errors have specific codes, for example `-103 Invalid separator` or `-121 Invalid character in number`,
  where most were `-101` or `-102` before.
- Whole-number parameters are rounded instead of cut off (`2.6` is 3) and take an exponent (`1e2` is 100). A number
  too big for its type is `-222`.
- A unit that is not a frequency (`FREQ 5 V`) is `-131 Invalid suffix`. It was ignored before.
- An empty command (`;;`, or a `;` at the start or end of the line) is `-102 Syntax error`.
- Replies with decimals (`FREQ?`, `SRATe?`, `SENSe:SRATe?`) have their number. Up to 4.3.0 they were empty.
- Exponents in replies have a capital `E`. Replies still end with CR LF.

---

## Signal Parameters Reference

### Waveform types

| `waveform` | Description |
|---|---|
| `"sine"` | Sinusoidal. Smooth output, good for frequency response testing |
| `"square"` | 50% duty-cycle square wave. Useful for rise/fall time and bandwidth tests |
| `"sawtooth"` | Linear ramp from `offset - amplitude` to `offset + amplitude` per period |

### Amplitude / offset levels (`measure` and SCPI)

`measure` and the SCPI `SOURce:VOLTage` commands take 8-bit levels: `amplitude` 0-127 and `offset`
0-255, played in the DAC's high byte with no calibration. `generate` takes volts or microamps
instead (firmware 4.0.0).

| Goal | `amplitude` | `offset` |
|---|---|---|
| Full-scale, centred | `127` | `128` |
| Half-scale, centred | `64` | `128` |
| Low-side only (0–127) | `64` | `63` |
| High-side only (128–255) | `64` | `192` |
| Minimum swing | `1` | any |

### ADC sample values

ADC samples are raw 16-bit counts (0–65535) from the MCP33131 ADC, with no calibration or
scaling applied. The front end in front of the ADC input SMA is bipolar and divides by about 12,
so the count is not a simple fraction of a reference. To convert, use the affine fit the pod
announces (`adc_cal_a_uv`, `adc_cal_b_nv`, `adc_cal_unwrap`, see
[Capabilities frame](#capabilities-frame--adc-calibration-fields)):

```
if adc_cal_unwrap and count < 32768: count += 65536
V = (adc_cal_a_uv + adc_cal_b_nv / 1000 × count) / 1e6
```

For a single calibrated reading of any source, use [`adc_read`](#adc_read--route-a-source-and-return-a-calibrated-reading).

---

## Error Reference

Coded refusals (firmware 4.0.0) carry `code` and `args` only; the message, cause and fix of each
are in [`errors/ERRORS.md`](../errors/ERRORS.md) and [`errors/errors.json`](../errors/errors.json).
The ones the commands above name:

| Code | Name | Args | Raised by |
|---|---|---|---|
| `BP0001` | `la_voltage_not_set` | | an LA command before the I/O voltage is set |
| `BP0002` | `unknown_command` | `cmd` | a `cmd` the firmware does not know |
| `BP0003`, `BP0004` | `i2c_session_open`, `spi_session_open` | | `i2c_start` / `spi_start` while a session is open |
| `BP0005` | `bus_engine_busy` | `want` | SWD, SPI or I2C while another of them runs |
| `BP0017` | `gateware_too_old` | `feature`, `min` | a feature the running gateware is too old for |
| `BP0025` | `lease_busy` | `holder`, `purpose`, `left_s` | a command while someone else holds the pod's lease (a cloud job: holder `a cloud job`) |
| `BP0030` | `client_too_old` | `client_api`, `min_client_api`, `api` | a client below `min_client_api` (it also carries a `message`) |
| `BP0031` | `la_pin_in_use` | `la`, `owner`, `function`, `instance` | claiming an LA pin another function holds ([pin ownership](#la-pin-ownership)) |
| `BP0032`, `BP0033` | `la_pull_down_engaged`, `la_pull_down_conflict` | `la`, `ohms`, `function`, `reason` | a function and an engaged pull-down that cannot share a line |
| `BP0034`, `BP0035` | `la_dut_output`, `la_driven_pin` | `la`, `function` | driving a pin `la_dir` marks as a DUT output, or marking a driven pin |
| `BP0036` | `la_not_gpio_output` | `la`, `function` | writing a level or a gpio send on a pin that is not a GPIO output |
| `BP0037` | `la_voltage_pins_in_use` | `pins` | `la_voltage` while pins are in use |
| `BP0038`, `BP0039` | `trigger_timeout`, `sensor_trigger_timeout` | `la`, `edge` or `instance`, `timeout_ms` | a [capture trigger](#capture-triggers) that never fired |
| `BP0040` | `lan_locked` | `cmd` | a T2 or T3 command on a locked LAN |
| `BP0041` to `BP0044` | `policy_not_from_lan`, `setting_cloud_or_usb`, `setting_device_only`, `policy_loosen_usb_only` | `setting` (and `now`) | a [pod policy](#pod-policies) or a trust setting changed from the wrong place |
| `BP0045` | `role_required` | `cmd` | a cloud tunnel without the role a command needs |
| `BP0046` | `no_analog_front_end` | `cmd` | an analog command on the digital board |
| `BP0047` | `pod_busy` | | a capture, measurement, upload or update while another one runs |
| `BP0048` | `storage_bus_busy` | `what` | a storage write while the shared bus is in use |
| `BP0049`, `BP0050` | `uart_session_open`, `swd_session_open` | | `uart_proxy_start` / `dap_start` while one runs |
| `BP0051` | `update_in_progress` | `target`, `holder` | an `ota_*` command while another transport holds the update |
| `BP0052` | `cloud_command_busy` | | a cloud command while the previous one runs |
| `BP0053`, `BP0054` | `reply_too_large`, `cloud_reply_too_large` | (`bytes`, `limit`) | a reply larger than the pod (or the cloud channel) can send |
| `BP0055` | `sensor_instance_unknown` | `instance` | a `sensor_*` command naming an instance that is not there |
| `BP0056` | `no_module_link` | `cmd` | `module` / `module_power` on a board without the module link |
| `BP0057` to `BP0059` | `image_switch_sensors_running`, `fpga_image_required`, `fpga_image_sensors_first` | `sensors` / `feature`, `image` | the [gateware images](#closed-loop-dac-gateware-images-and-psram) |
| `BP0060` | `ota_unknown_target` | `target` | an `ota_begin` target this firmware does not know |
| `BP0061` to `BP0063` | `i2c_needs_pullups`, `i2c_session_not_open`, `i2c_engine_reset` | (`la`) | the [I2C master](#i2c-master) |
| `BP0064` | `loop_sweep_with_map` | | `dac_control_loop` sweep with an input map |
| `BP0065` | `output_used_by_sensor` | `output`, `instance` | a DAC or current command while an analog emulated sensor plays that output |
| `BP0066` | `step_busy` | | an `la_step` train while one runs |
| `BP0067` | `samples_out_of_range` | `max` | `capture`, `capture_read`, `la_capture` and the others with `samples` outside 1 to `max` |
| `BP0068`, `BP0069` | `la_rate_above_ceiling`, `la_rate_too_deep` | `rate_mhz`, `fit_mhz`, `samples` (and `max_mhz` / `max_samples`) | an explicit raw LA rate the capture cannot run: the rates are strings with one decimal ("3.0"), in MS/s |
| `BP0070` | `capture_dual_too_deep` | `la_max`, `adc_max`, `la_capture_max` | `capture_dual` asking for more than a stream's region |
| `BP0071` | `capture_overflowed` | `la_ksps`, `adc_ksps` | a capture whose streams the PSRAM could not keep up with |
| `BP0072`, `BP0073` | `psram_too_small`, `psram_bandwidth` | | `capture_dual` whose regions do not fit the PSRAM, or whose rates overrun its bus |
| `BP0080` | `dac_pinout_mismatch` | `cmd`, `digital`, `module` | a command that drives the DAC on a digital board and an analog module with different [flat-cable pinouts](#dac-pinout-on-the-flat-cable) |

Refusals without a code keep `{"status":"error","message":...}`; the common ones:

| Message | Cause |
|---|---|
| `"missing cmd"` | Request JSON has no `"cmd"` field |
| `"command too long"` | A JSON line longer than 1279 bytes |
| `"command not supported over cloud channel"` | A streaming command on the single-reply cloud command channel (see [Commands](#commands)) |
| `"safe mode: ..."` | The safe-mode [gate](#gates-that-apply-to-every-command) |
| `"unknown waveform"` | `generate` `waveform` value not `sine`, `square`, or `sawtooth` |
| `"generate failed"` | Invalid `freq_hz` (<= 0) |
| `"capture failed"` | The capture did not arm or did not complete |
| `"invalid swd la channel"`, `"invalid uart args"` | a channel outside 1..14, or two equal channels |
| `"invalid definition: <path>: <message>"` | `sensor_define` whose definition does not compile (see [Emulated sensors](#emulated-sensors)) |
| `"capture data was overwritten by <what>; run the capture again"` | `capture_read` after something wrote over the capture's PSRAM regions |
| `"safe mode: the PSRAM is off this boot, so an update cannot be staged; ..."` | an update begin in a safe mode that turned the iCE40/PSRAM off |
| `BP0043` (`setting_device_only`) | `identity_wipe`, `sig_policy` `clear_floor` or `wifi_bridge` `cert` off the USB link |

Over SCPI the same refusals arrive in the error queue (`SYSTem:ERRor?`) with their text, for a
person: safe mode as `-240 Hardware error` and the digital-only board as `-241 Hardware missing`;
a pin conflict, a busy capture lock, or a trace that a JSON command replaced, as `-200 Execution
error`; and the DAC limits as `-221 Settings conflict` with the limits' reason. The USB console
prints its own text too.

---

## Session Example

```
$ nc 192.168.1.220 8080

{"cmd":"ping"}
{"status":"ok","data":"pong"}

{"cmd":"la_voltage","mv":3300}
{"status":"ok","data":{"mv":3300,"st":1,"readback_mv":3297}}

{"cmd":"target_power","supply":"5v","enabled":true}
{"status":"ok","data":{"supply":"5v","efuse":1,"enabled":true,"delay_ms":0}}

{"cmd":"generate","waveform":"sine","freq_hz":1000,"path":"3v3","amplitude_v":1.2,"offset_v":1.65}
{"status":"ok","data":null}

{"cmd":"capture","samples":512}
{"status":"ok","bits":16,"data":[32768,33170,33571,...],"more":true}
{"status":"chunk","data":[...],"more":false}

{"cmd":"dac_stop"}
{"status":"ok","data":null}

{"cmd":"la_pull","la":1,"pull":"up"}
{"status":"ok","data":{"la":1,"state":"up","dirs":["up"],"pullups_available":true}}

{"cmd":"la_step","la":1,"steps":200,"delay_us":500}
{"status":"ok","data":{"la":1,"steps":200,"delay_us":500,"status":"started"}}

{"cmd":"identity_public"}
{"status":"ok","data":{"public":"ue5UfSsOAhQYZ332ELokjOI8-uyjcbrd1ic3Nmypvzk"}}

{"cmd":"cloud_set","host":"www.embeddedci.com","device_id":"<uuid>","tls":true}
{"status":"error","code":"BP0040","args":{"cmd":"cloud_set"}}
```

The last reply is what a pod with the LAN policy `locked` answers; on an `open` LAN it stores the
settings.

---

## Pod policies

See `docs/design/policy-commands.md` for the full rules.

### `sig_policy` — which firmware and blob updates the pod accepts

```json
{"cmd":"sig_policy"}
{"cmd":"sig_policy","set":"required"}
```

```json
{"status":"ok","data":{"policy":"required","enforces":true,"keys":3,"rollback_floor":null}}
```

**Firmware 4.0.0 and later install only signed images, and nothing turns that off.** The policy
is always `required`: an update of the firmware, the gateware (`gw0`, `gw1`, `gw2`) or the
ESP32-C3 image without a good signature from a key the firmware trusts is refused at
`ota_begin` with `signature: <result>`, on every path: Ethernet and Wi-Fi, the USB network
adapter and the cloud (WS `ota.begin`). Every published release and its blobs are signed, so
`benchpod flash-self --network` and the web app's install are not affected. A development build
(not `RELEASE=1`) also trusts the developer key, so a dev-signed image (`tools/fwsign.py`) goes in
over the network on a bench pod running a dev build; a release build trusts the release keys
only. `keys` counts the keys this build trusts. The `ca` and `tls` targets are configuration,
not code, and are not signed.

`"set":"required"` is accepted from every source (a server pushing it keeps working);
`"set":"audit"` or `"permissive"` is refused from every source, the USB console included, with
`BP0074` (`signatures_always_required`, args `setting` `sig_policy` and `want`). So is
`"lan_unsigned":true`, the 3.10.7 to 3.10.13 opt-out for Ethernet and Wi-Fi (setting
`lan_unsigned`); the reply has no `lan_unsigned` field any more. A pod updated from 3.10.x reads
its stored `audit` or `permissive` as `required` and stores `required` with the next policy save,
so a rollback to 3.10.x keeps it.

**Firmware you built yourself goes in over USB DFU**: `benchpod flash-self` (without
`--network`), which reboots the pod into the MCU's ROM bootloader with the console's `dfu`
command, or BOOT held while tapping RESET. The ROM bootloader writes any image; it needs the pod
on a USB cable. (3.10.7 to 3.10.13 refused `dfu` under `required`.)

Up to 3.10.13: `audit` (the default) accepted every update and reported its check, `permissive`
refused a bad signature, the cloud could only tighten the policy and the USB console set any
value; from 3.10.7 an update over Ethernet or Wi-Fi needed a good signature unless
`lan_unsigned` was on.

**ESP32-C3 images are always signed** (firmware 3.10.7+), like the Wi-Fi bridge's firmware: the
C3 sees the Wi-Fi password and every Wi-Fi frame. An `esp` image without a good signature gets
`signature: none (esp images must be signed)` from every transport.

**Rollback floor** (firmware 3.10.7+). `rollback_floor` is the oldest release (`"3.10.7"`, or
`null` for none, the default) whose signed firmware the pod still takes: a signed firmware image
older than that gets `rollback: <its release> is below this pod's floor <floor>`. The floor only
goes up, when a signed release marked as a floor release (a flag in its signed manifest) is
installed, so an older release with a known security problem cannot be put back later. No
published release sets it yet. `{"cmd":"sig_policy","clear_floor":true}` over the USB link lowers it
to none (Ethernet, Wi-Fi and the cloud get `BP0043`, setting `rollback_floor`); up to firmware
3.10.13 that was the USB console's `rollback-floor clear`.

### `sig_lock` — lock the signature policy for good

Feature `sig_lock`. Two locks that **no command over the network can undo**: the pod keeps them
in the loader's boot log, and the loader and the firmware both enforce them. only the USB console clears them: `sig-lock clear confirm` (the USB serial console, so someone at
the pod; never Ethernet, Wi-Fi, the USB network API or the cloud). It rewrites the boot log like a
compaction, keeping the install state, and a power cut leaves the locks either all there or gone.
A USB DFU install does **not** clear them: the MCU's ROM DFU maps bank 1 only
(`@Internal Flash /0x08000000/128*08Kg`), and the boot log is in bank 2. A chip erase would, but
it also wipes the device identity, certificates and calibration there. The console clear adds no
hole: someone at the pod can already install an unsigned app by DFU, which could erase the log.

```json
{"cmd":"sig_lock"}
{"cmd":"sig_lock","require_pq":true,"confirm":"require-pq"}
{"cmd":"sig_lock","require_pq":true,"confirm":"require-pq","force":true}
{"cmd":"sig_lock","revoke":"<key id, 16 hex>","kind":"ed25519|lms|lms-release","confirm":"revoke-key"}
```

```json
{"status":"ok","data":{"sig_policy":"pq-required","keys":[
 {"kind":"ed25519","key_id":"<key id>","revoked":false,"in_loader":true},
 {"kind":"lms","key_id":"b8941b336ef346a2","revoked":false,"in_loader":true}],"revoked_release_keys":[],
 "loader_version":1}}
```

`in_loader` (feature `loader_update`) says whether the running boot loader trusts that key too
(`null`: no loader below the firmware); the loader checks every install and rollback with its own
keys, so a key with `false` signs nothing the pod can install until
[`loader_update`](#loader_update--replace-the-boot-loader) brings a loader that has it.
`loader_version` is the running loader's version.

On current firmware `ota_status` includes `log_free`, the number of remaining 16-byte boot records
including the rollback reserve, and `log_service`. Older builds omit both. Treat missing values as unknown.
A compactable log can reclaim space. For a locked log, `ok` means at least 35 records remain,
`low` means schedule service, and `required` means there is insufficient room for another update
(16 records plus three when backup is needed). Hold updates on `unformatted` or `no-loader`
and inspect the installation. Do not clear signing restrictions to reclaim space. These fields
describe storage capacity only and never authorize an update.

- **`require_pq`**: from now on only format 2 manifests (`.sig2`, Ed25519 and LMS,
  [firmware-signing.md](design/firmware-signing.md)) are accepted: an OTA with a format 1
  manifest gets `signature: format (this pod requires format 2: send the .sig2)`, and the loader
  no longer installs or rolls back to a format 1 image (the copy of the running firmware the pod
  saved itself before an update stays a rollback source). The Wi-Fi bridge's images and
  identity certificates have no format 2 and stay format 1. To keep a pod from locking itself out
  of updates, it is refused unless the running firmware was installed from a format 2 manifest
  that still verifies (an OTA with the `.sig2`); `"force":true` sets it anyway and the reply
  carries a `warning`.
- **`revoke`**: a manifest whose Ed25519 key (`kind` `ed25519`, the manifest's `key_id`), HSS
  root key (`kind` `lms`) or HSS release key (`kind` `lms-release`; an LMS key id is the first 8
  bytes of the SHA-256 of its public key) is revoked gets `signature: revoked-key`, at
  `ota_begin` (Ed25519) or `ota_end` (LMS), and the loader does not install or restore it. An
  `ed25519` or `lms` key must be built into this firmware (listed in `keys`) and never the last
  one of its kind that is not revoked; an `lms-release` key is not built in (the root signs it), so
  any id goes, listed in `revoked_release_keys`. At most 8 in all.
- Both need the `confirm` word, and a loader that reads the policy (the one from the same
  release; an older loader: `the boot loader is too old to enforce it`). They come from the
  USB link, a paired LAN computer or the cloud (tier T3: an organization owner or admin);
  an unpaired LAN computer gets `BP0081` (`lan_not_paired`). The USB console has
  [`sig-lock`](usb-serial-interface.md). Repeating one that is already set is a no-op.
- A refusal is `sig_lock: <why>`.

A power cut in the middle of the boot log's compaction (every few hundred updates, while the
sector is erased and rewritten) is the one moment the locks can be lost: the latch only during
the erase and its first write, a revocation during the next five writes too (well under a
millisecond after the erase). `sig_lock` shows what the pod enforces; set it again if it is gone.

### `loader_update` — replace the boot loader

Feature `loader_update`. The release file is the boot loader plus the firmware, and its signed
manifest covers both, but an update over the air installs only the firmware: the loader stays
as it was. `loader_update` writes the loader part of the **running** release over the running
loader, so a loader with new keys (a new HSS root) or fixes gets onto a pod without USB DFU.

```json
{"cmd":"loader_update"}
{"cmd":"loader_update","confirm":"update-loader"}
```

```json
{"status":"ok","data":{"result":"would-update","loader_version":1,"release_loader_version":2}}
{"status":"ok","data":{"result":"done","loader_version":2,"release_loader_version":2,"sectors":3,"us":91000}}
{"status":"ok","data":{"result":"same","loader_version":2,"release_loader_version":2,
 "reason":"the running loader is the one in this firmware's release file already"}}
```

Without `confirm` it only checks: `result` is `would-update`, or why not (`same`, `not-confirmed`,
`unsigned`, `need-format2`, `bad-image`, `no-policy`, `downgrade`, `missing-key`, `low-supply`,
`busy`, `no-loader`) with a `reason`. With `"confirm":"update-loader"` it writes, and a refusal
is an error `loader_update: <why>`. The loader runs from the next reset (`reboot`).

The pod writes a loader only when all of these hold:

- the running firmware is **confirmed** (not on trial or pending) and is the image in its W25Q
  slot: a firmware installed by USB DFU has no signed copy on the pod and is refused;
- the slot is hashed again and its manifest verifies **now** (revoked keys refused); with the
  format 2 latch ([`sig_lock`](#sig_lock--lock-the-signature-policy-for-good)) the manifest must
  be format 2. The loader comes from that slot, so these are the bytes the release signed;
- the new loader is a loader (fw_info, vectors), enforces signatures, reads the boot log's
  signature locks, and its version is not below the running loader's;
- it trusts every signing key this firmware trusts and has not revoked (a loader that lacks one
  could not install the next release);
- the supply is good (the MCU's voltage detector) and nothing holds the W25Q/PSRAM bus or the
  flash (an update being staged, a capture, a flash job: `busy`).

The write takes the three loader sectors in one pass with interrupts off: erase, program and read
back each, then a CRC of the whole loader against the one taken before. `us` is how long that was.
**A power cut during it leaves no working loader**: the pod then needs USB DFU
(`benchpod flash-self`, or BOOT0 and DFU). The window is that `us` (about 0.1 s; see
[ota-fallback.md](design/ota-fallback.md#loader-update)). A write that fails without a cut
reports `loader_update: the loader write failed ...`: do not reset, run it again.

Tier T3 (an organization owner or admin from the cloud), the USB link, or a paired LAN computer
(an unpaired one gets `BP0081`, `lan_not_paired`). The USB console has `loader-update [confirm]`.

### `lan_policy` — what the external LAN may do

```json
{"cmd":"lan_policy"}
{"cmd":"lan_policy","set":"locked"}
{"cmd":"lan_policy","pairing":false}
```

```json
{"status":"ok","data":{"policy":"locked","pairing":true}}
```

`pairing` (firmware 4.0.1+, default `true`): computers on the external LAN must be
[paired](#lan_clients--paired-computers). The policy below then applies to paired computers; an
unpaired one only reads status. Changed over USB (the console's `lan-pairing on|off`, or the USB
link) or from the cloud, never from Ethernet or Wi-Fi: `BP0041`.

The policy covers the **external LAN**: Ethernet and Wi-Fi. `open` (default), `locked` (a T2/T3
command there gets `BP0040`, `lan_locked`) or `off` (connections to
8080 over Ethernet or Wi-Fi are refused and open ones closed, no mDNS there). The [USB network
adapter](usb-serial-interface.md#usb-network-adapter) stays on and open under every policy: it
means physical presence. It is still LAN tier, so changing `lan_policy` stays off it too; the
exceptions are what needs someone at the pod: the company CA and the cloud proxy (see `cloud_ca` /
`cloud_proxy`), `identity_wipe`, the rollback floor and a Wi-Fi bridge certificate. The wire
values and the field name are unchanged. Set from the cloud or the USB console (`lan-policy
<value>`), never from the LAN or the USB network.

### `usb_network` — the USB network adapter on or off

```json
{"cmd":"usb_network"}
{"cmd":"usb_network","enabled":false}
```

```json
{"status":"ok","data":{"enabled":false}}
```

Firmware up to 3.10.13 took `"set":"on"|"off"` and replied `"setting":"on"|"off"`.

Whether the pod's USB port is also a [USB network
adapter](usb-serial-interface.md#usb-network-adapter) (default `on`). With `off` the pod
re-enumerates as its USB console only: the computer sees no network adapter at all. The setting is
stored, separate from `lan_policy` (which covers Ethernet and Wi-Fi), and survives a reboot and a
firmware update. Only the device changes it: the USB console (`usb-network on|off`, the way back
on) or a connection over the USB link itself (which can turn it off). Ethernet, Wi-Fi and the cloud
get `BP0043` (`setting_device_only`, setting `usb_network`); reading works
everywhere. The reply comes first; the pod re-enumerates about 0.4 s later. Stored Wi-Fi
credentials also turn the adapter off (status `usb.off_reason`).

### `log` — the recent log

Firmware 4.3.0+ (feature `pod_log`).

```json
{"cmd":"log"}
{"cmd":"log","from":768}
{"cmd":"log","boot":"prev"}
```

```json
{"status":"ok","data":{"from":0,"next":768,"end":2110,"uptime_s":86,"prev":false,
 "text":"0.0 ========================================\n0.0   bench-pod-firmware v4.2.9\n..."}}
```

The last 3 KB or so of what the pod logged since it started, for a support question without a
serial console. A newer line pushes the oldest out. Each message starts with the pod's uptime
in seconds, which the USB console does not show; a message of several lines has it once. The [log level](#log_level--the-console-log-level)
decides what is logged.

| Field | Description |
|---|---|
| `text` | One page, up to 768 bytes. A page can end inside a line: join the pages. |
| `from`, `next`, `end` | Positions in bytes logged since the pod started: where this page starts, where the next one does, and the end of the log. Ask again with `from` set to `next` until `next` equals `end`. |
| `uptime_s` | The pod's uptime now, to turn the line times into clock times. |
| `prev` | The pod crashed or its watchdog restarted it, and the log from before that is still there. |

- `from`: a position. One that is already pushed out, or past the end (the pod restarted since),
  starts at the oldest line; `from` in the reply says where it did.
- `boot`: `"prev"` reads the log of the boot before the crash, with positions of its own from 0.
  Empty when `prev` is `false`. It is in RAM: a power cut or a clean reboot drops it.

It reads only (T0), works in safe mode and during a capture, and does not log itself. Over the LAN
it needs a [paired computer](#lan_clients--paired-computers) (`BP0081`); USB and the cloud do not.

**What the log contains.** Versions, self-test results, IP addresses, the cloud host and device ID,
the pod's public key, the fingerprint of its TLS certificate, the MAC address of a Wi-Fi bridge,
wiring profile names, the analog module's serial number, and errors. It never has Wi-Fi names, passwords, the
proxy's address or login, tokens, private keys, or the text of commands and replies.

### `log_level` — the console log level

Firmware 3.10.13+ (feature `log_level`).

```json
{"cmd":"log_level"}
{"cmd":"log_level","set":"debug"}
```

```json
{"status":"ok","data":{"level":"debug"}}
```

How much the pod prints on its USB console (and its USART2 pins): `error`, `warn`, `info` (the
default) or `debug`. The levels and what each prints are in [Log
levels](usb-serial-interface.md#log-levels); `debug` adds the per-command trace (`[cmd] <- ...`,
`[cmd] -> ok ...`) and the retry detail of the cloud, Wi-Fi and DHCP loops. Errors always print.
The setting is stored on the pod (it survives a reboot and a firmware update) and is the same one
as the console's `log` command. It changes only console output and what [`log`](#log--the-recent-log) keeps, so every connection may read and
set it (T0). Another value gets `log_level: set must be error, warn, info or debug`.

### `lan_clients` — paired computers

Firmware 4.0.1+. See `docs/design/lan-pairing.md`.

```json
{"cmd":"lan_clients"}
{"cmd":"lan_clients","offset":12}
{"cmd":"lan_clients","add":"ci-runner-1","spki_sha256":"3f0c…64 hex digits"}
{"cmd":"lan_clients","remove":"ci-runner-1"}
{"cmd":"lan_clients","remove":"3f0c9a1e"}
{"cmd":"lan_clients","clear":true}
```

```json
{"status":"ok","data":{"pairing":true,"count":2,"max":32,"offset":0,
 "clients":[{"name":"laptop","spki_sha256":"3f0c…"},{"name":"ci-runner-1","spki_sha256":"9b2e…"}]}}
```

A computer is known by `spki_sha256`: the SHA-256 of the DER SubjectPublicKeyInfo of the
certificate it presents on port `8443` (any self-signed certificate; the pod has no CA). It may
renew its certificate with the same key. Port `8443` asks every client for a certificate; one
without a certificate still connects, unpaired. mbedTLS checks the client's CertificateVerify, so a
client that sends a certificate holds its key.

- `add`: a name (1 to 23 printable characters, no quotes or backslashes) and the key hash. A key
  already paired gets the new name. Full: `BP0082` (`lan_clients_full`, args `max`).
- `remove`: every computer with that name, or the one key that starts with 8 or more hex digits
  (two matches remove neither).
- `clear`: forget them all.
- The list comes back after a change, 12 at a time (`offset` for the next 12; `count` is the total).
  `max` is 32, fewer when a large user certificate fills the record they share.

Changes come over the USB link or from the cloud (the console has `lan-clients remove` and
`lan-clients clear`), never from Ethernet or Wi-Fi, paired or not: `BP0041`. The list is stored with
the TLS certificate, so regenerating or replacing the certificate keeps it. Rolled back to firmware
4.0.0, the pod keeps its certificate (clients' pins stay valid) and forgets the list.

### `lan_tls` — the LAN API over TLS

Firmware 3.9.3+. See `docs/design/lan-tls.md`.

```json
{"cmd":"lan_tls"}
{"cmd":"lan_tls","https_only":false}
{"cmd":"lan_tls","scpi":true}
{"cmd":"lan_tls","post_quantum":true}
{"cmd":"lan_tls","regenerate":true}
```

```json
{"status":"ok","data":{"port":8443,"https_only":true,"scpi":false,"sessions":1,"post_quantum":false,"origin":"generated",
 "key":"EC P-256","subject":"CN=benchpod-baea06","san":["benchpod-baea06","benchpod-baea06.local"],
 "not_after":"9999-12-31","sha256":"3f1c...e9"}}
```

The pod also serves this API on TCP `8443` with TLS 1.3 only (from firmware 4.0.8; up to 4.0.7 it was
TLS 1.2). TLS 1.2 is a build option (`BENCHPOD_TLS12`), off by default. A full handshake takes the pod
about 0.46 s with its EC key (about 1.1 s with an RSA 2048 one). A TLS 1.3 resumption repeats the key
exchange and saves little, so clients that open a connection per command should keep the connection. On
the first boot of firmware with LAN TLS it generates an ECDSA P-256 key and a self-signed
certificate for `benchpod-xxxxxx` and `benchpod-xxxxxx.local` (its mDNS name), valid to 9999 (the
pod has no clock), and keeps both in its internal config flash. `sha256` is the SHA-256 of the
certificate (DER), the value clients pin. `origin` is `generated` or `user`. `sessions` is the
number of TLS connections open now: at most 3 at once (each needs about 22 KB of RAM), a fourth is
refused at connect, and so is one the pod has no room for; plaintext connections do not count.
Firmware 3.9.3 to 3.9.6 allowed 2, so a UART session, a capture and one more command over TLS
could not run together there. When there is no certificate the reply has
`error` instead of the certificate fields.

| Field | Effect |
|---|---|
| `https_only` | `true`: plaintext connections to `8080` over Ethernet and Wi-Fi are refused and open ones closed, so only `8443` answers there. `8080` keeps answering on the [USB network adapter](usb-serial-interface.md#usb-network-adapter). Default `true` from firmware 4.0.0 (a pod updated from 3.10.x gets it too, whatever it had); `false` before. `false` turns plaintext JSON on `8080` on for the LAN again. Stored; survives reboots and updates. |
| `scpi` | `true`: SCPI answers on the pod's TCP connections (`8080` from every interface, for SCPI only on the LAN under HTTPS-only, and `8443`), and mDNS advertises `_scpi-raw._tcp`. Default `false` (firmware 4.0.0; always on before). `false` closes the plaintext LAN connections (under HTTPS-only) and ends open SCPI sessions at their next line. Stored. |
| `post_quantum` | Experimental, firmware 4.3.0+. `true`: new TLS connections, on port `8443` and to the cloud, prefer the hybrid post-quantum key exchange X25519MLKEM768, which protects recorded traffic against a future quantum computer. A peer without it still connects. Default `false`. Builds without it leave the field out and refuse the option. |
| `regenerate` | `true`: a new key and self-signed certificate. New connections get it; open ones keep the old one. Clients that pinned the old one must trust the new one (`benchpod lan-tls trust`). |

**Your own certificate.** Upload a PEM bundle, the certificate (optionally followed by its chain)
and its unencrypted private key (EC P-256/P-384 or RSA 2048-4096), with the upload path as target
`tls`: `ota_begin` with `"target":"tls"` and the bundle's `size` and `sha256`, `ota_data` chunks,
`ota_end` (the pod checks that both parse and that the key matches the certificate) and
`ota_commit` (stored and used for new connections; the reply's `state` is `installed`). At most
7.6 KB. `benchpod lan-tls set-cert --cert pod.pem --key pod.key` does all of it.

**Who may change it.** Reading works from anywhere. Changing `https_only` (on or off), `scpi`,
`post_quantum`, `regenerate` and the upload need the USB console (`lan-tls https-only on|off`, `lan-tls scpi
on|off`), the USB network adapter (`--connection usb`) or the cloud, the way the LAN policy is
changed (the cloud needs an organization owner or admin: T2).
The external LAN (Ethernet, Wi-Fi) gets `BP0042` (`setting_cloud_or_usb`, setting `lan_tls`), over
plaintext and over TLS alike: port `8443` has no client authentication, so a TLS connection does
not show who is on the other end. Firmware 3.9.3 to 3.10.6 let a LAN connection over TLS make all
of these changes and let plaintext LAN turn `https_only` on. Reading is T0; the changes
are T2 (so `locked` keeps them off the external LAN). mDNS: the `_benchpod._tcp` TXT record carries
`id`, `host`, `port=8080` (the plaintext port, which answers on the USB link), `tls=8443`,
`https_only=0|1` (`1`, the 4.0.0 default: the LAN takes only TLS) and `api=<n>` (the
[client API level](#client-compatibility), firmware 4.0.0). The SRV record stays on `8080`, so a
client that reads it tries `8443` first the way `benchpod` and the SDK do for `8080`.

**Pinning needs no user action.** The certificate is generated once and kept across reboots and
updates (and across a rollback to 3.10.x), so a client that pinned it on first use keeps
connecting. Firmware 4.0.0 does not change the certificate or how it is made. Only `regenerate`,
an uploaded certificate or a damaged stored one (the pod makes a new one at boot) replace it;
then a pinned client
refuses the pod until the user trusts the new one (`benchpod lan-tls trust`). Clients pin per
address (host:8443).

**Raw sockets and VISA.** `8443` speaks the same SCPI as `8080`, wrapped in TLS. VISA's raw socket
resource (`TCPIP::<host>::8080::SOCKET`) has no TLS: with SCPI on it answers on `8080` from the LAN too, or run a local TLS
wrapper and point VISA at it, for example with the pod's certificate from
`benchpod lan-tls show --pem > pod.pem`:

```bash
socat TCP-LISTEN:5025,reuseaddr,fork OPENSSL:benchpod-baea06.local:8443,cafile=pod.pem
```

then use `TCPIP::127.0.0.1::5025::SOCKET`.

### `cloud_ca` / `cloud_proxy`: company CA and HTTP proxy for the cloud link

See `docs/design/cloud-hardening.md` section 3.

```json
{"cmd":"cloud_ca"}
{"cmd":"cloud_ca","clear":true}
{"cmd":"cloud_proxy"}
{"cmd":"cloud_proxy","set":"proxy.corp:3128","user":"u","password":"p"}
{"cmd":"cloud_proxy","clear":true}
```

`cloud_ca` replies `{"present":true,"certs":[{"subject":"...","sha256":"<hex>"}]}`. A company CA is
installed with the upload path as target `ca` (`ota_begin` with `"target":"ca"` from the cloud, WS
`ota.begin`, `ota_begin` over the USB network adapter, or the USB console's `upload-begin ca` on
firmware before 3.9.0; `benchpod cloud ca set corp.pem` picks the way); it
must parse as X.509 and is trusted in addition to the built-in roots. From firmware 4.0.10 the
built-in roots alone are ECDSA only (EC P-256/P-384 certificates, no RSA); a config with a company CA
installed also accepts RSA certificates and RSA signatures, so a proxy that re-signs with an RSA
company CA keeps working. Without a company CA, a server (or proxy) that presents an RSA certificate
is refused, and `status` shows `last_error` `server sent an RSA certificate: pod trusts ECDSA only`;
install the proxy's CA to allow it. A self-hosted cloud server (`cloud_set` with its own `host`) must
present an ECDSA chain that ends at a built-in root, or at a company CA you installed.
`cloud_proxy` replies `{"host":"...","port":3128,"auth":true}` or `{}`; the password is never shown.
The pod sends `CONNECT <server>:443` with the server's host name and, when set, Basic proxy auth.
Setting or clearing either reconnects the cloud. Reading is T0; setting and clearing are T2.

**Never from the external LAN.** Installing or clearing the CA and setting or clearing the proxy are
refused on an Ethernet or Wi-Fi TCP connection whatever the LAN policy (even `open`), with
`BP0042` (`setting_cloud_or_usb`, setting `cloud_ca` or `cloud_proxy`). Reading both (`{"cmd":"cloud_ca"}`,
`{"cmd":"cloud_proxy"}`) still works on the LAN. The reason: a LAN attacker who could install their
own CA and point the pod at their own proxy could terminate the pod's TLS with a certificate for the
real server name and relay the host-bound (v2) login, which defeats it.

**Allowed over the USB network adapter** (firmware 3.9.0+). A connection on the USB link is
physical presence, like the USB console (anything on that computer can open the console anyway),
so it may install or clear the CA and set or clear the proxy. This is how `benchpod cloud ca` and
`cloud proxy` (and `usb-bridge`) change them over USB. From firmware 4.0.0 the console has no CA or
proxy commands: the USB link and the cloud are the ways. Everything else on the USB link stays LAN
tier.

### While a cloud job holds the pod

When a cloud consumer (a CI run, the web app, the SDK) holds the pod's lease, LAN connections get
only light reads (`status`, `ping`, the `*_status` reads, policy reads) and
[pod administration](#pod-administration-passes-a-lease); everything else gets
`busy: a cloud job holds this pod (<holder>, <N> s left)`, and SCPI setters get -200. The pod ends
the lease itself at the announced expiry or when the cloud link drops. `status` shows
`"lease":{"held":...,"holder":"...","left_s":...}`.

<a id="pod-lease"></a>
## Pod lease

A client takes the pod for a while (a CI run, an SDK session) with `lease_acquire`, on any
transport: LAN, the USB network adapter, the USB console or the cloud. The pod keeps one lease in
RAM: an id, a holder label, a purpose and a deadline. A restart clears it. Feature `lease` in the
[features table](#features-table).

While the lease is held, only its **owners** drive the pod. An owner is a connection that sent
`lease_acquire` with the held id; other processes of the same run join by sending `lease_acquire`
with the same id. Every other connection, on any transport, gets light reads only (the T0
commands that do not use the capture hardware, see [Gates](#gates-that-apply-to-every-command));
anything else is refused with `BP0025`, and SCPI setters get -200. A connection that closes is no
longer an owner; the lease itself stays until it is released, runs out or is stopped.

**The `lease` field on any command.** A client that opens a connection per command proves
ownership on each command instead of joining first: any JSON command may carry
`"lease":"<id>"`.

```json
{"cmd":"la_dir","lease":"L-6f1c..."}
```

With the held id, the command runs as the owner's (and its connection becomes an owner). Another
id, or an id while nothing is held, counts as no id: refused with `BP0025` while a lease is held,
run as usual when the pod is free. A command never moves the deadline; only `lease_acquire`
with the held id and `lease_renew` do. Commands without the field work as before. The check runs
before the command starts, so the commands that switch the connection to raw bytes or chunks
(`dap_start`, `uart_proxy_start`, `load_bin`, the captures) take it on their start line; the bytes
that follow belong to that session. `status` with the held id reports `local_lease.mine: true`.

The `lease_*` commands always reach the pod's lease, whoever holds it, so a busy pod answers
with its holder.

<a id="pod-administration-passes-a-lease"></a>
**Pod administration passes a lease** (firmware 4.0.2+). The commands that say who may reach the
pod over the LAN do not drive the hardware, so they run while someone else holds the pod's lease
or a cloud job holds the pod: the owner at the USB cable, or over the cloud, can unpair a computer
that keeps a session open, pair a new one, or change the LAN policy. Every other gate still
applies: an unpaired LAN computer gets `BP0081`, a locked LAN `BP0040`, a cloud tunnel its user's
tier (`BP0045`), and the writes still come only from USB or the cloud (see each command). Before
4.0.2 their write forms got `BP0025` like any other command.

Commands that pass a lease: `lan_clients`, `lan_policy` and `lan_tls`.

`sig_policy` is not among them: it only matters for a firmware update, which needs the lease
anyway.

### `lease_acquire`

```json
{"cmd":"lease_acquire","id":"L-6f1c...","holder":"benchpod ci: ward","purpose":"process-node-hil","ttl_s":300}
```

| Parameter | Type | Required | Description |
|---|---|---|---|
| `id` | string | yes | 1 to 64 printable characters, no spaces, quotes or backslashes. The token that makes a connection an owner: keep it to the processes of the run. |
| `holder` | string | no | Who holds it, as people should see it (40 characters; quotes and backslashes become `?`). Default `unnamed`. |
| `purpose` | string | no | What it is for (64 characters). |
| `ttl_s` | integer | no | Seconds until it runs out, 10 to 1800 (clamped). Default 120. |

Free, or held with the same id: the pod takes it (or pushes its deadline) and this connection
becomes an owner. The holder and purpose stay those of the first `lease_acquire`.

```json
{"status":"ok","data":{"lease":{"id":"L-6f1c...","holder":"benchpod ci: ward","purpose":"process-node-hil","left_s":300,"source":"local"}}}
```

Held with another id, or a cloud job holds the pod (the server's lease, `status` `lease`; then
`purpose` is `cloud`):

```json
{"status":"error","code":"BP0025","args":{"holder":"benchpod ci: ward","purpose":"process-node-hil","left_s":245}}
```

A missing or malformed `id` is `BP0006` (`args.arg` `id`).

### `lease_renew`

```json
{"cmd":"lease_renew","id":"L-6f1c...","ttl_s":300}
```

Pushes the deadline of the held lease with this id to `ttl_s` (10 to 1800, default 120) from now
and answers like `lease_acquire`. It does not make the connection an owner. Another id while held:
`BP0025`. Nothing held (it ran out, was released, or the pod restarted): `BP0027`
(`args.id`). A stopped lease's id: `BP0026` (see below). Renew well before the deadline: a client that crashed loses the lease when it runs out.

### `lease_release`

```json
{"cmd":"lease_release","id":"L-6f1c..."}
```

Frees the held lease with this id at once: `{"status":"ok","data":{"released":true}}`. Nothing
held: `{"status":"ok","data":{"released":false}}`. Another id while held: `BP0025`.

### Stopped from the web app or the cloud

The server can stop the lease (frame `{"type":"lease.break","by":"<name>"}` on the cloud link).
Each connection that owned it then gets, for its next command only, instead of running it:

```json
{"status":"error","code":"BP0026","args":{"by":"<name>"}}
```

A stopped lease stays stopped: for 30 minutes after the stop, `lease_acquire`, `lease_renew` and
any command whose `lease` field carries its id get the same `BP0026` (a light read too), instead
of a new lease or `BP0027`. The pod remembers the last stopped id only. Other ids, and commands
without one, see a free pod. A lease that ran out without being stopped is not remembered: the
same id may be acquired again.

### In `status` and on the cloud link

`status` with `"caps":false` has `"local_lease":{"held":true,"holder":"...","purpose":"...","left_s":N,"mine":true}`
(`mine`: this connection owns it), or `"local_lease":{"held":false}`. It never shows the id.

While the cloud link is up, the pod tells the server about its lease on every change, when the
link comes up, and every 30 s while it is held:

```json
{"type":"lease.local","held":true,"holder":"benchpod ci: ward","purpose":"process-node-hil","expires_in_s":245}
{"type":"lease.local","held":false}
```

The cloud command channel is one connection for every cloud request, so a `lease_acquire` sent
there makes that channel an owner until the lease ends; the cloud byte tunnels are separate
connections, each an owner only while it is open.

---

## Implementation Notes

- **JSON parser limitations:** The firmware uses a minimal flat-JSON parser. Nested objects are not supported, except the `trigger` object of the captures; arrays only where a command documents one (`data` of `can_write`, `reply_data` of `can_respond`). Fields must be at the top level of the JSON object, and unknown fields are ignored.
- **Pairing, not login:** From firmware 4.0.1 a LAN client must be paired (on by default) before it gets more than a few read commands; a paired client, or any client on the USB network adapter or with pairing turned off, has the full command set (target power, SWD access to an attached target, and pod OTA) unless the LAN policy is `locked` or `off`. Restrict access at the firewall/VLAN level. The cloud channel is unaffected (TLS + Ed25519 device auth). See [Security model](#security-model).
- **Concurrent commands:** Up to 5 LAN connections are served at once. Commands run one at a time on one worker task, and the commands that use the capture hardware take turns: a second one gets `BP0047` (`pod_busy`) until the first one's reply is complete.
- **DAC runs until stopped:** A `generate` with `duration_ms` 0 runs the DAC until `dac_stop`, the next `generate`, `measure` or `replay`, or `OUTPut OFF` over SCPI.
- **Separate DAC and ADC sample-clock domains:** the DAC8551 engine runs on the 48 MHz `clk48` domain (SPI-limited) while the MCP33131 ADC runs in the 24 MHz domain with a minimum capture divider of 54 from v75 (60 previously). Synchronized DAC/ADC measurement keeps its minimum divider of 60. Each is selected per command via `sample_rate_hz`; the firmware snaps to the nearest achievable divider and logs the actual rate.
