#ifndef CMD_GATE_H
#define CMD_GATE_H

/*
 * cmd_gate — the checks dispatch_line() runs before a JSON command reaches its handler, as pure
 * functions of the command and a snapshot of the pod's state, so they are host-tested
 * (test_cmd_gate.c).  command_handler.c fills the snapshot (policy source, LAN policy, lease,
 * tunnel max tier, safe mode, board variant) and sends the refusal this returns.
 *
 * Before these, cmd_gate_client_api: a command from a client older than the firmware's
 * min_client_api is refused with BP0030 client_too_old (features.toml), on every JSON transport.
 *
 * Order, first refusal wins (docs/design/policy-commands.md):
 *   1. tier: a LAN connection under a locked LAN policy gets T0/T1 only
 *   2. lease: while a cloud job holds the pod, a LAN connection gets light reads and pod
 *      administration (CMD_F_ADMIN) only
 *   3. tunnel: a cloud tunnel never goes above the tier the server allowed its user
 *   4. heat: shut down for heat (heat_off.h), only what drives and heats nothing (cmd_cool_of)
 *   5. safe mode: with the iCE40/PSRAM off, only the commands that need neither
 *   6. board: the digital-only board refuses analog commands (an ADC capture_dual included), and
 *      so does a pod whose analog module is switched off
 *
 * The DAC output limits (dac_limits_check_command) run after these, in dispatch_line.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmd_table.h"   /* cmd_desc_t */
#include "cmd_tier.h"
#include "pod_policy.h"

typedef struct {
    policy_src_t     src;              /* where the command came from */
    pod_lan_policy_t lan_policy;       /* pod_policy_lan(): the external LAN (Ethernet, Wi-Fi) */
    bool             usb_link;         /* a LAN connection on the USB network adapter: physical
                                          presence, so the LAN policy does not apply to it (it
                                          stays LAN tier: what the LAN never may, it never may) */
    bool             lan_pairing;      /* pod_policy_lan_pairing(): LAN computers must be paired */
    bool             lan_paired;       /* this connection is TLS with a paired client key
                                          (net_conn_lan_paired); false on plaintext */
    bool             lease_active;     /* lease_gate_active(); only looked at for POLICY_SRC_LAN */
    uint32_t         lease_left_s;     /* seconds left on that lease */
    const char      *lease_holder;     /* lease_gate_holder() ("" or NULL = "cloud") */
    int              tunnel_max_tier;  /* a cloud tunnel's max tier, -1 = not a tunnel */
    bool             skip_hw;          /* boot_guard_skip_hw(): safe mode */
    bool             has_analog;       /* board_caps()->analog.present */
    bool             module_off;       /* module_is_off(): the analog module is switched off */
    bool             hot;              /* heat_off_active(): shut down for heat */
    int              temp_c;           /* the die temperature the refusal names */
    int              resume_c;         /* HEAT_ON_C, named too */
    bool             seq_step;         /* a step of a running sequence (seq_cmd.h): it passed checks
                                          1-3 as its origin when the run was prepared, so only 4-6
                                          apply. The origin's connection may be gone by then (a
                                          dropped link trips the run): its safe_state and finally
                                          steps must still run */
} cmd_gate_ctx_t;

/* A cloud job holding the pod is refused as lease_busy (BP0025) with this holder and the cloud
   holder as its purpose. */
#define CMD_GATE_CLOUD_LEASE_HOLDER "a cloud job"

/* NULL = `cmd` (its row `d` from cmd_find, NULL for an unknown verb, with its full JSON line
   `json`, already classified as `tier`) may run; else the refusal to send, either a constant or
   written into why[why_cap].  `cmd` is only the name the refusals quote. */
const char *cmd_gate_check(const cmd_desc_t *d, const char *cmd, const char *json, cmd_tier_t tier,
                           const cmd_gate_ctx_t *ctx, char *why, size_t why_cap);

/* The client API check (features.toml `min_client_api`): true = `json` (row `d`, NULL = unknown
   verb) may run for a firmware that takes client_api >= min_api. *sent is the command's
   "client_api" (top level; absent, negative or not a number = 0, a value past INT32_MAX is
   INT32_MAX). The rows with CMD_F_ANY_CLIENT (ping, status, diag, lease_release, and the update
   commands identity_public, ota_status, ota_begin, ota_data, ota_end, ota_commit, ota_abort,
   ota_selftest and blob_status) always run. The
   firmware passes BP_MIN_CLIENT_API; tests pass any minimum. */
bool cmd_gate_client_api(const cmd_desc_t *d, const char *json, uint32_t min_api, int32_t *sent);

/* Check 4 alone (BP0128, written into why), for SCPI too. NULL = may run. */
const char *cmd_gate_heat(const cmd_desc_t *d, const char *json, bool hot, int temp_c, int resume_c,
                          char *why, size_t why_cap);
/* Checks 5 and 6 alone (safe mode, the digital-only board), for the transports that have no
   tier, lease or tunnel of their own: SCPI asks with the JSON verb its command stands for
   (command_handler_device_gate). NULL = may run, else the refusal (a constant). */
const char *cmd_gate_device(const char *cmd, const char *json, bool skip_hw, bool has_analog,
                            bool module_off);
/* The same for a row already looked up (NULL = unknown verb). */
const char *cmd_gate_device_row(const cmd_desc_t *d, const char *json, bool skip_hw, bool has_analog,
                                bool module_off);

/* Commands that run with the iCE40/PSRAM off (safe mode). */
bool cmd_gate_ok_without_hw(const char *cmd);
/* Commands that need the analog front end. */
bool cmd_gate_needs_analog(const char *cmd);

/* A SCPI line with any non-query part (every ';'-separated part must hold a '?' to be a read).
   A LAN SCPI line like that is refused while a cloud job holds the pod. */
bool cmd_gate_scpi_line_writes(const char *line);

#endif /* CMD_GATE_H */
