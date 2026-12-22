#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "j1_profile.h"
#include "board_caps.h"
#include "board_rev.h"
#include "can_bus.h"
#include "dut_supply.h"
#include "nrst_ctrl.h"
#include "la_io.h"
#include "la_pins.h"
#include "la_pull.h"
#include "signal_engine.h"
#include "wiring_store.h"
#include "boot_guard.h"

static bool a,b,can,reset,term,safe,fail_pull,busy,fail_mv;
static int voltage;
static unsigned up,down,gpio;
static wiring_index_t idx;
static const char *doc;
bool boot_guard_safe_mode(void){return safe;}
const wiring_index_t *wiring_store_index(void){return &idx;}
const uint8_t *wiring_store_doc(void){return (const uint8_t *)doc;}
uint16_t la_pins_owned_mask(void){return gpio | (busy ? 8 : 0);}
uint16_t la_pins_mask_fn(la_fn_t fn){assert(fn==LA_FN_GPIO);return gpio;}
uint8_t la_pins_owner(unsigned i){(void)i;return 0;}
void la_pins_release(unsigned i){gpio &= ~(1u<<(i-1));}
int fpga_la_set(unsigned i,int mode){assert(mode==2 && (gpio & (1u<<(i-1))));return 0;}
void la_pull_all_off(void){up=down=0;}
int la_pull_set(unsigned i,la_pull_dir_t d,pull_str_t s){
    assert(voltage && s==PULL_STR_NONE);
    if (fail_pull) return -1;
    if (d==LA_PULL_UP) up |= 1u<<(i-1); else down |= 1u<<(i-1);
    return 0;
}
static bool can_open;
void can_disable(void){can=false;}
bool can_is_enabled(void){return can_open;}
void can_transceiver_set(bool on){can=on;}
int can_set_term(bool on){term=on;return 0;}
void nrst_ctrl_assert(bool on){reset=on;}
bool dut_supply_get(dut_supply_t r){return r==DUT_SUPPLY_3V3 ? a:b;}
int dut_supply_set(dut_supply_t r,bool on){
    if (r==DUT_SUPPLY_3V3) a=on; else b=on;
    return 0;
}
void la_vccio_init(void){voltage=0;}
int la_vccio_set_mv(int mv){voltage=mv;return fail_mv ? -1:0;}
static void off(void){assert(!a && !b && !voltage && !up && !down && !can && !term && !reset && !gpio);}
int main(void){
    board_caps_init(BOARD_REV_V4R1);
    idx.def=WIRING_NO_DEFAULT;
    j1_profile_boot();off();
    doc="{\"la_mv\":3300,\"j1_1v8\":true,\"pulls\":[1,7],\"can_enabled\":true}";
    idx.count=1;idx.def=0;idx.e[0].len=strlen(doc);
    safe=true;j1_profile_boot();off();
    safe=false;j1_profile_boot();
    assert(!a && b && can && voltage==3300 && up==65 && down==0);
    j1_profile_t next={.mv=1800,.aux_3v3=true,.up=2};
    busy=true;assert(!j1_profile_apply(&next) && b && can && voltage==3300);
    busy=false;
    can_open=true;assert(!j1_profile_idle() && !j1_profile_apply(&next) && b && can && voltage==3300);
    can_open=false;assert(j1_profile_idle());
    gpio=1;term=reset=true;
    assert(j1_profile_apply(&next) && !gpio && a && !b && !can && voltage==1800 && up==2 && !down && !term && !reset);
    assert(j1_profile_apply(NULL));off();
    fail_pull=true;assert(!j1_profile_apply(&next));off();
    fail_pull=false;fail_mv=true;assert(!j1_profile_apply(&next));off();
    fail_mv=false;board_caps_init(BOARD_REV_V3);j1_profile_boot();off();
    board_caps_init(BOARD_REV_V4);j1_profile_boot();assert(voltage==3300 && b && !a);
    puts("test_j1: all passed");
}
