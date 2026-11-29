/*
 * loader_update_hw.h: internal flash sectors 0..2 for loader_update (loader_update_hw.c).
 */
#ifndef LOADER_UPDATE_HW_H
#define LOADER_UPDATE_HW_H

#include "loader_update.h"

/* lu_write over the real flash, interrupts and the ICACHE off for the whole of it. `cycles` gets
   the CPU cycles it took (DWT). */
lu_write_t lu_hw_write(const uint32_t *img, uint32_t crc, unsigned *written, uint32_t *cycles);
/* lu_read_fn over the running loader (ECC-checked reads; offsets 0..LU_SIZE). */
int lu_hw_read(void *ctx, uint32_t off, uint8_t *dst, uint32_t n);

#endif /* LOADER_UPDATE_HW_H */
