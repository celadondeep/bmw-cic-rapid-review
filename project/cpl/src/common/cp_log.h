/* Logging. One line per call, timestamped, to stderr or cp_log_sink.
 *
 * No line may hold what the phone says about its owner (streets and destinations, callers, what is playing),
 * names, serial numbers, MAC and IPv6 addresses, pairing identifiers, a key or a password. */
#ifndef CP_LOG_H
#define CP_LOG_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* CP_LOG_OFF is a threshold only (no line has it): nothing is formatted. */
enum cp_log_level { CP_LOG_OFF = -1, CP_LOG_ERROR, CP_LOG_WARN, CP_LOG_INFO, CP_LOG_DEBUG, CP_LOG_TRACE };

extern enum cp_log_level cp_log_threshold;
/* Whether a line at this level would be written at all (cp_log returns at once otherwise).
 * Hot paths keep statistics that only feed a log line under it, so with logging off they
 * cost nothing. */
#define CP_LOG_ON(level) ((int)(level) <= (int)cp_log_threshold)
/* When set, each finished line (no newline) goes here instead of stderr.
 * Called with the log lock held: do not log from it. The CIC build sets it,
 * since libcarplay runs inside HmiMain there and stderr is not ours. */
extern void (*cp_log_sink)(const char *line);

void cp_log(enum cp_log_level level, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
/* Logs "label (n bytes): xx xx ..." at the given level, truncated to max bytes. */
void cp_log_hex(enum cp_log_level level, const char *tag, const char *label,
                const uint8_t *data, size_t len, size_t max);

/* The length of a text that must not be logged itself; 0 also for NULL. */
static inline unsigned cp_log_len(const char *text)
{
    return text ? (unsigned)strlen(text) : 0;
}

#define LOGE(tag, ...) cp_log(CP_LOG_ERROR, tag, __VA_ARGS__)
#define LOGW(tag, ...) cp_log(CP_LOG_WARN, tag, __VA_ARGS__)
#define LOGI(tag, ...) cp_log(CP_LOG_INFO, tag, __VA_ARGS__)
#define LOGD(tag, ...) cp_log(CP_LOG_DEBUG, tag, __VA_ARGS__)
#define LOGT(tag, ...) cp_log(CP_LOG_TRACE, tag, __VA_ARGS__)

#endif
