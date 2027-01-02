/* cap_crc.h: does a capture read back from the PSRAM match what the FPGA wrote there?
 *
 * The gateware (CAPTURE_CRC_MIN_GW) keeps a CRC-16 of each region's bytes as it writes them, from
 * the arm on.  The read-back keeps its own over the bytes it hands out, in order from offset 0, and
 * compares the two at the region's end.  A read-back that resumes in the middle first feeds the region's
 * bytes before the offset (bulk_check_skipped).  Without the FPGA's value (older gateware), or when the
 * bytes did not all pass in order, nothing is compared. */
#ifndef CAP_CRC_H
#define CAP_CRC_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { CAP_CRC_ADC = 0, CAP_CRC_LA = 1 } cap_crc_region_t;

uint16_t cap_crc16(uint16_t crc, const uint8_t *p, uint32_t n);   /* CCITT: 0x1021, from 0xFFFF, MSB first */

/* A capture into these regions starts: their values are not known until it ends. The other region keeps
   its value with its data (capture_read can still send an older capture of it). */
void cap_crc_arm(bool adc, bool la);
void cap_crc_set(uint16_t adc, uint16_t la);             /* it ended: the FPGA's values, for the armed regions */
void cap_crc_feed(cap_crc_region_t r, uint32_t offset, const void *p, uint32_t n);  /* offset 0 starts over */
bool cap_crc_known(cap_crc_region_t r);   /* the FPGA gave a value for the data that is there */
bool cap_crc_bad(cap_crc_region_t r, uint32_t total);    /* all `total` bytes passed and they are not the FPGA's */
#endif
