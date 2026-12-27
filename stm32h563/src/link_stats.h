/*
 * link_stats.h: failures inside the pod since it started, for `diag`. Each counter lives in the file that counts.
 */
#ifndef LINK_STATS_H
#define LINK_STATS_H

#include <stdint.h>

extern uint32_t g_fpga_spi_failed;      /* signal_engine.c: SPI transfers to the FPGA that failed or timed out */
extern uint32_t g_dac_stop_retries;     /* signal_engine.c: DAC stops sent again because the last one did not land */
extern uint32_t g_i2c_bus_failed;       /* i2c_bus.c: transfers that ended in a bus error or a timeout */
extern uint32_t g_i2c_no_answer;        /* i2c_bus.c: transfers no chip acknowledged */
extern uint32_t g_supply_off_retries;   /* target_power.c: delayed switch-offs sent again */

#endif /* LINK_STATS_H */
