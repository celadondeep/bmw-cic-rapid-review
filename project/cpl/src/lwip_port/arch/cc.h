/* lwIP compiler/platform glue for Linux and QNX 6.3.2 (SH4, gcc 3.3.5). */
#ifndef CP_LWIP_ARCH_CC_H
#define CP_LWIP_ARCH_CC_H

#include <stddef.h>
#include <stdint.h>
/* The system's struct timeval (lwIP's own would clash with <sys/time.h>). */
#define LWIP_TIMEVAL_PRIVATE 0
#include <sys/time.h>

/* errno values and the thread's errno are the system's, so callers of the
 * lwip_* socket calls read them as usual. */
#define LWIP_ERRNO_STDINCLUDE 1

#if defined(__BIG_ENDIAN__) || (defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
#error "this lwIP port assumes a little-endian CPU (x86, SH4 -ml)"
#endif
#ifndef BYTE_ORDER
#define BYTE_ORDER LITTLE_ENDIAN
#endif

typedef int sys_prot_t;

/* lwIP prints size_t with PRIuPTR, which QNX 6.3's <inttypes.h> gives as
 * "llu" although pointers and size_t are 32 bits on SH4. */
#ifdef __QNX__
#define SZT_F "u"
#endif

/* Diagnostics go to cp_log (sys_arch.c). x is a parenthesised printf list. */
void cp_lwip_diag(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void cp_lwip_assert(const char *msg, const char *file, int line);
#define LWIP_PLATFORM_DIAG(x) do { cp_lwip_diag x; } while (0)
#define LWIP_PLATFORM_ASSERT(x) cp_lwip_assert((x), __FILE__, __LINE__)

/* Random numbers for TCP initial sequence numbers, local ports and ND
 * timers (not for anything secret). */
unsigned int cp_lwip_rand(void);
#define LWIP_RAND() cp_lwip_rand()

#endif
