/* Run only on the hardware worker, after FPGA initialization. */
#include "j1_profile.h"
#include "board_caps.h"
#include "can_bus.h"
#include "dut_supply.h"
#include "heat_off.h"
#include "nrst_ctrl.h"
#include "la_io.h"
#include "la_pins.h"
#include "la_pull.h"
#include "signal_engine.h"
#include "wiring_store.h"
#include "boot_guard.h"
#include "bp_log.h"

bool j1_profile_idle(void)
{
    if (!board_caps()->supply_3v3_1v8) return true;
    /* Don't disconnect an active bus or step generator underneath its owner. */
    if (la_pins_owned_mask() & ~la_pins_mask_fn(LA_FN_GPIO)) return false;
    for (unsigned i = 1; i <= LA_PINS_COUNT; ++i)
        if (la_pins_owner(i)) return false;
    /* release_pins() disables CAN and drops its termination: never under an open CAN session. */
    if (can_is_enabled()) return false;
    return true;
}

static bool release_pins(const j1_profile_t *next)
{
    can_disable();
    can_set_term(false);
    nrst_ctrl_assert(false);
    la_pull_all_off();
    la_vccio_init();
    /* Both J1 supplies may be on only under a profile that enables both. */
    dut_supply_allow_both(next && next->aux_3v3 && next->aux_1v8);
    /* Cancel delayed requests too, even if the current state is already off. */
    /* Keep requested rails powered across edits. Rewriting the same state cancels timers. */
    dut_supply_set(DUT_SUPPLY_3V3, next && next->aux_3v3 && dut_supply_get(DUT_SUPPLY_3V3));
    dut_supply_set(DUT_SUPPLY_1V8, next && next->aux_1v8 && dut_supply_get(DUT_SUPPLY_1V8));
    uint16_t mask = la_pins_mask_fn(LA_FN_GPIO);
    bool ok = true;
    for (unsigned i = 1; i <= LA_PINS_COUNT; ++i) {
        if (!(mask & (1u << (i-1)))) continue;
        if (fpga_la_set(i, 2) != 0) ok = false;
        else la_pins_release(i);
    }
    return ok;
}

bool j1_profile_apply(const j1_profile_t *pins)
{
    if (!board_caps()->supply_3v3_1v8) return true;
    if (!j1_profile_idle()) return false;
    if (!release_pins(pins)) goto fail;
    if (!pins) return true;
    if (dut_supply_set(DUT_SUPPLY_3V3, pins->aux_3v3) != 0 ||
        dut_supply_set(DUT_SUPPLY_1V8, pins->aux_1v8) != 0) goto fail;
    if (pins->mv && la_vccio_set_mv(pins->mv) != 0) goto fail;
    for (unsigned i = 1; i <= LA_PINS_COUNT; ++i) {
        uint16_t bit = 1u << (i-1);
        if (!((pins->up | pins->down) & bit)) continue;
        if (la_pull_set(i, pins->up & bit ? LA_PULL_UP : LA_PULL_DOWN, PULL_STR_NONE) != 0)
            goto fail;
    }
    can_transceiver_set(pins->can);
    return true;
fail:
    release_pins(NULL);
    return false;
}

void j1_profile_boot(void)
{
    if (!board_caps()->supply_3v3_1v8 || boot_guard_safe_mode()) return;
    if (heat_off_active()) return;   /* restarted while hot: nothing goes on by itself */
    const wiring_index_t *idx = wiring_store_index();
    if (idx->def >= idx->count) return;
    const wiring_entry_t *e = &idx->e[idx->def];
    j1_profile_t pins;
    if (!j1_profile_parse(wiring_store_doc()+e->off, e->len, &pins) ||
        !j1_profile_apply(&pins))
        LOG_W("[J1] failed to restore wiring %s\n", e->name);
}
