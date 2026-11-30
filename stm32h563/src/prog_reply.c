/* prog_reply.c — the prog_flash reply builders and the data-line pull-up warning (prog_reply.h). */
#include "prog_reply.h"
#include "bp_errors.h"

#include <stdio.h>
#include <string.h>

#define HINT_TAIL "the data line floats when released. Use a channel with a pull-up for data " \
                  "(la_pins shows them) or add a 10k pull-up on the target."

const char *prog_rc_str(int rc)
{
    switch (rc) {
    case PROG_OK:            return "ok";
    case PROG_E_NO_ANSWER:   return "no answer (wiring, power or I/O voltage)";
    case PROG_E_WRONG_CHIP:  return "wrong chip (the ID is not expect_id)";
    case PROG_E_LOCKED:      return "locked (erase the chip to unlock it)";
    case PROG_E_VERIFY:      return "verify failed";
    case PROG_E_TIMEOUT:     return "timeout (the chip stayed busy)";
    case PROG_E_PROTOCOL:    return "protocol error (an answer the protocol does not allow)";
    case PROG_E_ARGS:        return "memory, address, length or page size not valid here";
    case PROG_E_SRC:         return "could not read the staged image";
    case PROG_E_ABORTED:     return "aborted";
    case PROG_E_UNSUPPORTED: return "not supported (this chip, memory or protocol)";
    default:                 return "error";
    }
}

prog_pull_t prog_pull_decide(bool held, bool can_up, bool can_down)
{
    if (held) return PROG_PULL_OK;
    if (can_up) return PROG_PULL_FAILED;
    return can_down ? PROG_PULL_DOWN_ONLY : PROG_PULL_NONE;
}

size_t prog_pull_warning(char *buf, size_t cap, prog_pull_t kind, unsigned la)
{
    if (!buf || !cap) return 0;
    buf[0] = '\0';
    int n = 0;
    switch (kind) {
    case PROG_PULL_NONE:
        n = snprintf(buf, cap, "LA%u has no pull-up resistor on this board: " HINT_TAIL, la);
        break;
    case PROG_PULL_DOWN_ONLY:
        n = snprintf(buf, cap, "LA%u can only pull down on this board: " HINT_TAIL, la);
        break;
    case PROG_PULL_FAILED:
        n = snprintf(buf, cap, "LA%u pull-up is not on (no I/O voltage or pull supply yet): "
                     HINT_TAIL, la);
        break;
    default:
        return 0;
    }
    if (n < 0 || (size_t)n >= cap) { buf[0] = '\0'; return 0; }
    return (size_t)n;
}

/* ",\"warning\":\"...\",\"warning_code\":\"BP0095\"" or nothing; false when it does not fit. */
static bool put_warning(char *p, size_t cap, size_t *n, const prog_status_t *st)
{
    if (st->pull_kind == PROG_PULL_OK) return true;
    char w[PROG_PULL_WARN_MAX];
    if (!prog_pull_warning(w, sizeof(w), (prog_pull_t)st->pull_kind, st->pull_la)) return true;
    int k = snprintf(p + *n, cap - *n, ",\"warning\":\"%s\",\"warning_code\":\"BP%04u\"", w,
                     (unsigned)BP_E_PROG_DATA_NO_PULL);
    if (k < 0 || (size_t)k >= cap - *n) return false;
    *n += (size_t)k;
    return true;
}

size_t prog_reply_started(char *buf, size_t cap, const prog_status_t *st)
{
    int n = snprintf(buf, cap, "{\"started\":true,\"op\":\"%s\",\"proto\":\"%s\"",
                     st->op ? st->op : "", st->proto ? st->proto : "");
    if (n < 0 || (size_t)n >= cap) return 0;
    size_t len = (size_t)n;
    if (!put_warning(buf, cap, &len, st)) return 0;
    if (len + 2u > cap) return 0;
    buf[len++] = '}';
    buf[len] = '\0';
    return len;
}

size_t prog_reply_status(char *buf, size_t cap, const prog_status_t *st)
{
    char id[20] = {0};
    for (uint8_t i = 0; i < st->id_len && i < 8; i++) snprintf(id + 2 * i, 3, "%02x", st->id[i]);
    int n = snprintf(buf, cap,
        "{\"running\":%s,\"op\":\"%s\",\"proto\":\"%s\",\"phase\":\"%s\",\"done\":%lu,\"total\":%lu,"
        "\"id\":\"%s\",\"ms\":%lu,\"protos\":[",
        st->running ? "true" : "false", st->op ? st->op : "", st->proto ? st->proto : "",
        st->phase ? st->phase : "", (unsigned long)st->done, (unsigned long)st->total, id,
        (unsigned long)st->ms);
    for (size_t i = 0; i < prog_proto_count() && n > 0 && (size_t)n < cap; i++)
        n += snprintf(buf + n, cap - (size_t)n, "%s\"%s\"", i ? "," : "", prog_proto_at(i)->name);
    if (n > 0 && (size_t)n < cap) {
        if (st->rc == PROG_E_VERIFY && st->at_vals)
            n += snprintf(buf + n, cap - (size_t)n,
                          "],\"at_addr\":%lu,\"at_read\":\"0x%lx\",\"at_expected\":\"0x%lx\",\"result\":",
                          (unsigned long)st->at_addr, (unsigned long)st->at_read, (unsigned long)st->at_expected);
        else if (st->rc == PROG_E_VERIFY)
            n += snprintf(buf + n, cap - (size_t)n, "],\"at_addr\":%lu,\"result\":", (unsigned long)st->at_addr);
        else
            n += snprintf(buf + n, cap - (size_t)n, "],\"result\":");
    }
    if (n < 0 || (size_t)n >= cap) return 0;
    bool res = st->have_result && !st->running && st->result;
    if (res) {
        /* A failure that a floating data line can cause carries the hint after the old text, so a
           client that tests startswith("no answer") still matches. */
        bool hint = (st->rc == PROG_E_NO_ANSWER || st->rc == PROG_E_PROTOCOL) && st->pull_kind != PROG_PULL_OK;
        char w[PROG_PULL_WARN_MAX] = "";
        if (hint && !prog_pull_warning(w, sizeof(w), (prog_pull_t)st->pull_kind, st->pull_la)) hint = false;
        n += snprintf(buf + n, cap - (size_t)n, hint ? "\"%s; %s\"" : "\"%s\"", st->result, hint ? w : "");
    } else {
        n += snprintf(buf + n, cap - (size_t)n, "null");
    }
    if (n < 0 || (size_t)n >= cap) return 0;
    size_t len = (size_t)n;
    if (!put_warning(buf, cap, &len, st)) return 0;
    if (len + 2u > cap) return 0;
    buf[len++] = '}';
    buf[len] = '\0';
    return len;
}
