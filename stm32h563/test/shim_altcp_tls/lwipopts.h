/* lwIP for test_altcp_tls_config: only what our altcp_tls_mbedtls_bp.c needs to compile. */
#define NO_SYS 1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_SOCKET 0
#define LWIP_NETCONN 0
#define LWIP_ALTCP 1
#define LWIP_ALTCP_TLS 1
#define LWIP_ALTCP_TLS_MBEDTLS 1
#define ALTCP_MBEDTLS_USE_SESSION_TICKETS 1
#define ALTCP_MBEDTLS_SESSION_TICKET_TIMEOUT_SECONDS 3600
#define ALTCP_MBEDTLS_USE_SESSION_CACHE 0
#define TCP_MSS 1460
#define TCP_WND (8 * TCP_MSS)
#define TCP_SND_BUF (8 * TCP_MSS)
#define MEMP_NUM_TCP_SEG TCP_SND_QUEUELEN
#define MEM_LIBC_MALLOC 1
#define LWIP_DONT_PROVIDE_BYTEORDER_FUNCTIONS 1   /* the host libc has htons etc. */
