/* console_seq_guard.c: see console_seq_guard.h. */
#include "console_seq_guard.h"

#include <string.h>

bool console_seq_refused(const char *cmd, char *word, size_t cap)
{
    static const char *const ok[] = { "help", "status", "ping", "identity", "uid", "wifi-show", "lan-clients", "log", 0 };
    if (!cap) return false;
    cmd += strspn(cmd, " \t");
    size_t n = strcspn(cmd, " \t\r\n");
    if (n >= cap) n = cap - 1u;
    memcpy(word, cmd, n);
    word[n] = '\0';
    if (!n) return false;
    for (const char *const *o = ok; *o; o++) if (!strcmp(*o, word)) return false;
    return true;
}
