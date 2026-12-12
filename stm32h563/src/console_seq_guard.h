/*
 * console_seq_guard.h: which USB console commands answer while a sequence runs (async, a timeline).
 * Only the commands that read do, as JSON commands get seq_running (BP0105). Pure C, host-tested
 * (test/test_console_seq_guard.c); console_exec_hw (console.c) asks it before any parsing.
 */
#ifndef CONSOLE_SEQ_GUARD_H
#define CONSOLE_SEQ_GUARD_H

#include <stdbool.h>
#include <stddef.h>

/* The command line's first word (leading blanks skipped) into word[cap] (cut to fit). true when that
   command must be refused while a sequence runs; an empty line is never refused. */
bool console_seq_refused(const char *cmd, char *word, size_t cap);

#endif
