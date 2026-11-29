#pragma once

/* SCPI (IEEE-488.2) command interface served over the same TCP socket as the
   JSON protocol.  command_handler routes a connection here when its first
   non-whitespace byte is not '{'.  Lines are newline-terminated; responses are
   newline-terminated, with bulk sample data returned as ASCII CSV.  Maps onto
   the same underlying actions as the JSON commands (signal_engine, target_power,
   wifi_manager). */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Dispatch one complete, NUL-terminated SCPI command line (no trailing CR/LF)
   received on conn_id.  Sends any response via at_send_data(conn_id, ...), paced
   against at_send_avail(): what the connection's TX ring cannot take now is kept
   and sent by scpi_poll(), and is abandoned with a log line and a close if the
   ring makes no progress for SCPI_SEND_STALL_MS. */
void scpi_dispatch_line(int conn_id, const char *line);
/* Worker loop: send more of a reply that is still waiting. */
void scpi_poll(void);
/* A reply is waiting in the sample pool (adc_pool_users_busy). */
bool scpi_out_busy(void);
/* Input for conn_id while its reply still waits: kept (true) and run once the reply is out.
   false: nothing waits on conn_id, process the bytes now. */
bool scpi_out_hold(int conn_id, const uint8_t *buf, size_t len);
/* Queue -200 "Execution error" (a setter refused while a cloud job holds the pod). */
void scpi_push_execution_error(void);

/* Notify the SCPI layer that a TCP connection has closed: a reply still waiting
   for it is dropped (SCPI state itself is device-wide). */
void scpi_conn_closed(int conn_id);
