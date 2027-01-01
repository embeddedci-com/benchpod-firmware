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
#include "stm32h5xx_hal.h"
#include "board_pins.h"

#define a dut_supply_get(DUT_SUPPLY_3V3)
#define b dut_supply_get(DUT_SUPPLY_1V8)
static bool can,reset,term,safe,fail_pull,busy,fail_mv;
static int voltage;
static unsigned up,down,gpio;
static wiring_index_t idx;
static const char *doc;
bool boot_guard_safe_mode(void){return safe;}
static bool hot;
bool heat_off_active(void){return hot;}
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
/* dut_supply.c itself runs on the fake pins of shim_dut. */
GPIO_TypeDef shim_gpiob,shim_gpioc,shim_gpioe;
static uint32_t tick;
static bool both_seen;    /* the two enables were high together at some moment */
static uint32_t level;
static unsigned drops3,drops1;   /* how often each enable went low while it was high */
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint32_t pin,GPIO_PinState s){
    (void)port;
    if (s!=GPIO_PIN_SET) { drops3 += (level & pin & DUT_3V3_EN_PIN)!=0; drops1 += (level & pin & DUT_1V8_EN_PIN)!=0; }
    if (s==GPIO_PIN_SET) level |= pin; else level &= ~pin;
    if ((level & DUT_3V3_EN_PIN) && (level & DUT_1V8_EN_PIN)) both_seen=true;
}
void HAL_GPIO_Init(GPIO_TypeDef *port,GPIO_InitTypeDef *init){(void)port;(void)init;}
uint32_t HAL_GetTick(void){return tick;}
void la_vccio_init(void){voltage=0;}
int la_vccio_set_mv(int mv){voltage=mv;return fail_mv ? -1:0;}
static void off(void){assert(!a && !b && !voltage && !up && !down && !can && !term && !reset && !gpio);}
/* The J1 supply interlock across profiles. */
static void interlock(void){
    j1_profile_t none={.mv=3300},only3={.mv=3300,.aux_3v3=true},only1={.mv=1800,.aux_1v8=true};
    j1_profile_t both={.mv=3300,.aux_3v3=true,.aux_1v8=true};
    both_seen=false;
    /* No profile, or one that enables one or none: the second output is refused. */
    assert(j1_profile_apply(NULL));
    assert(!dut_supply_set(DUT_SUPPLY_3V3,true) && dut_supply_set(DUT_SUPPLY_1V8,true)==DUT_SUPPLY_BLOCKED && a && !b);
    assert(j1_profile_apply(&none) && !a && !b);
    assert(!dut_supply_set(DUT_SUPPLY_1V8,true) && dut_supply_set(DUT_SUPPLY_3V3,true)==DUT_SUPPLY_BLOCKED && !a && b);
    /* A profile's own output replaces the other one a command left on, without overlap. */
    assert(j1_profile_apply(&only3) && a && !b);
    assert(dut_supply_set(DUT_SUPPLY_1V8,true)==DUT_SUPPLY_BLOCKED && a && !b);
    assert(j1_profile_apply(&only1) && !a && b);
    assert(j1_profile_apply(&only3) && a && !b && !both_seen);
    /* Both enabled: on with the profile, and by a later command. */
    assert(j1_profile_apply(&both) && a && b && both_seen);
    assert(!dut_supply_set(DUT_SUPPLY_3V3,false) && !a && b);
    assert(!dut_supply_set(DUT_SUPPLY_3V3,true) && a && b);
    /* A refused switch (a CAN session is open) leaves the profile and its permission in place. */
    can_open=true;assert(!j1_profile_apply(&only3) && a && b);can_open=false;
    assert(!dut_supply_set(DUT_SUPPLY_1V8,false) && !dut_supply_set(DUT_SUPPLY_1V8,true) && a && b);
    /* Leaving it, with a delayed switch-on pending: one output, and the delayed one never fires. */
    assert(!dut_supply_set(DUT_SUPPLY_1V8,false) && !dut_supply_schedule(DUT_SUPPLY_1V8,true,100));
    assert(j1_profile_apply(&only3) && a && !b);
    tick+=200;dut_supply_poll();assert(a && !b);
    assert(dut_supply_set(DUT_SUPPLY_1V8,true)==DUT_SUPPLY_BLOCKED);
    assert(j1_profile_apply(&both) && a && b && j1_profile_apply(&only1) && !a && b);
    assert(j1_profile_apply(&both) && a && b && j1_profile_apply(&none) && !a && !b);
    /* From both on, the output the next profile keeps stays powered: it never goes low. */
    assert(j1_profile_apply(&both) && a && b);drops3=drops1=0;
    assert(j1_profile_apply(&only3) && a && !b && drops3==0 && drops1==1);
    assert(j1_profile_apply(&both) && a && b);drops3=drops1=0;
    assert(j1_profile_apply(&only1) && !a && b && drops3==1 && drops1==0);
    /* A profile that fails to apply grants nothing. */
    fail_mv=true;assert(!j1_profile_apply(&both) && !a && !b);fail_mv=false;
    assert(!dut_supply_set(DUT_SUPPLY_3V3,true) && dut_supply_set(DUT_SUPPLY_1V8,true)==DUT_SUPPLY_BLOCKED);
    assert(j1_profile_apply(NULL));off();
    /* At boot, from the stored profile. */
    const char *was=doc;
    doc="{\"la_mv\":3300,\"j1_3v3\":true,\"j1_1v8\":true}";idx.e[0].len=strlen(doc);
    j1_profile_boot();assert(a && b);
    assert(!dut_supply_set(DUT_SUPPLY_1V8,false) && !dut_supply_set(DUT_SUPPLY_1V8,true) && a && b);
    assert(j1_profile_apply(NULL));off();
    doc=was;idx.e[0].len=strlen(doc);
}
int main(void){
    board_caps_init(BOARD_REV_V4R1);
    dut_supply_init();
    idx.def=WIRING_NO_DEFAULT;
    j1_profile_boot();off();
    doc="{\"la_mv\":3300,\"j1_1v8\":true,\"pulls\":[1,7],\"can_enabled\":true}";
    idx.count=1;idx.def=0;idx.e[0].len=strlen(doc);
    safe=true;j1_profile_boot();off();
    safe=false;
    /* restarted while shut down for heat: the stored profile's supplies stay off, and refused */
    hot=true;dut_supply_hold_off(true);j1_profile_boot();off();
    assert(dut_supply_set(DUT_SUPPLY_3V3,true)==DUT_SUPPLY_BLOCKED && dut_supply_schedule(DUT_SUPPLY_1V8,true,5)==DUT_SUPPLY_BLOCKED);
    assert(!dut_supply_set(DUT_SUPPLY_3V3,false));off();
    hot=false;dut_supply_hold_off(false);j1_profile_boot();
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
    fail_mv=false;interlock();board_caps_init(BOARD_REV_V3);j1_profile_boot();off();
    board_caps_init(BOARD_REV_V4);j1_profile_boot();assert(voltage==3300 && b && !a);
    puts("test_j1: all passed");
}
