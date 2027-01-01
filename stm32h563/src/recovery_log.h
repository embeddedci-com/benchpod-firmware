#ifndef RECOVERY_LOG_H
#define RECOVERY_LOG_H

#include "bp_errors.h"
#include "bp_log.h"

/* A recovery step in the log: BP0127 (self_recovery) and its args, no text (errors/catalog.toml).
   part: fpga, ethernet, usb. result: started, ok, failed. */
static inline void log_self_recovery(const char *part, const char *result) {
    LOG_W("BP%04u part=%s result=%s\n", (unsigned)BP_E_SELF_RECOVERY, part, result);
}

#endif /* RECOVERY_LOG_H */
