#include "cp_log.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <time.h>

enum cp_log_level cp_log_threshold = CP_LOG_INFO;
void (*cp_log_sink)(const char *line) = NULL;

static pthread_mutex_t log_lock = PTHREAD_MUTEX_INITIALIZER;
static const char LEVEL_CHAR[] = {'E', 'W', 'I', 'D', 'T'};

/* Lines are built whole, then go to the sink or stderr: one write per line. */
static size_t prefix(char *line, size_t size, enum cp_log_level level, const char *tag)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    int n = snprintf(line, size, "%6ld.%03ld %c %-8s ", (long)ts.tv_sec, ts.tv_nsec / 1000000,
                     LEVEL_CHAR[level], tag);
    return n < 0 ? 0 : (size_t)n < size ? (size_t)n : size - 1;
}

static void emit(const char *line)
{
    if (cp_log_sink)
        cp_log_sink(line);
    else
        fprintf(stderr, "%s\n", line);
}

void cp_log(enum cp_log_level level, const char *tag, const char *fmt, ...)
{
    if (level > cp_log_threshold)
        return;
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    pthread_mutex_lock(&log_lock);
    size_t n = prefix(line, sizeof(line), level, tag);
    vsnprintf(line + n, sizeof(line) - n, fmt, ap);
    emit(line);
    pthread_mutex_unlock(&log_lock);
    va_end(ap);
}

void cp_log_hex(enum cp_log_level level, const char *tag, const char *label,
                const uint8_t *data, size_t len, size_t max)
{
    if (level > cp_log_threshold)
        return;
    char line[1024];
    pthread_mutex_lock(&log_lock);
    size_t n = prefix(line, sizeof(line), level, tag);
    n += (size_t)snprintf(line + n, sizeof(line) - n, "%s (%lu bytes):", label, (unsigned long)len);
    for (size_t i = 0; i < len && i < max && n + 4 < sizeof(line); i++)
        n += (size_t)snprintf(line + n, sizeof(line) - n, " %02x", data[i]);
    if (len > max && n + 5 < sizeof(line))
        snprintf(line + n, sizeof(line) - n, " ...");
    emit(line);
    pthread_mutex_unlock(&log_lock);
}
