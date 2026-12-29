// What is on the Ethernet port: one device on a direct cable, or a switch with several. Only an
// unconfigured bridge asks (main/autopair.c). In pod mode the bridge carries one MAC, so on a switch
// it would cut off every other device.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// A cable counts as direct only after this long since the link-up, and this long since the first frame.
// A switch port can start forwarding seconds after its link is up, and silence until then says nothing.
// The first frame can be the pod's PAIR itself: then the pod has to ask again.
#define CABLE_LISTEN_US 5000000LL
#define CABLE_QUIET_US 3000000LL
#define CABLE_PING_LEN 62

typedef enum { CABLE_DOWN, CABLE_LISTENING, CABLE_DIRECT, CABLE_SHARED } cable_verdict_t;

typedef struct {
    bool link, shared;
    bool switch_frame;     // shared because of STP or LLDP, not because of a second device
    bool have[2];
    uint8_t mac[2][6];     // the first device, and the one that made it shared
    int64_t up_us, first_us;  // the link-up, and the first device's first frame
    int64_t ping_us;       // when the next ping is due
} cable_t;

// `shared`: a restart keeps an earlier verdict until the link drops.
void cable_init(cable_t *c, bool shared);
// A link-down forgets everything: the next cable may go elsewhere.
void cable_link(cable_t *c, bool up, int64_t now_us);
// Every frame received. `own` is the bridge's MAC.
void cable_rx(cable_t *c, const uint8_t own[6], const uint8_t *f, size_t len, int64_t now_us);
cable_verdict_t cable_verdict(const cable_t *c, int64_t now_us);

// Hosts that happen to be silent: an IPv6 echo request to all nodes (ff02::1) from our link-local
// address. Every IPv6 host on the segment sends a neighbor solicitation or an answer, which shows its
// MAC. True when one is due: every 1.5 seconds while listening, because a switch loses the early ones.
bool cable_ping_due(cable_t *c, int64_t now_us);
void cable_build_ping(const uint8_t own[6], uint8_t out[CABLE_PING_LEN]);
