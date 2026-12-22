#include "cpl_name.h"

#include <stdio.h>
#include <string.h>

int cpl_name_read(const char *path, const char *fallback, char *out, size_t size)
{
    char line[128];
    size_t n, a = 0, i;
    FILE *f = fopen(path, "r");
    strncpy(out, fallback, size - 1);
    out[size - 1] = 0;
    if (!f)
        return 0;
    if (!fgets(line, sizeof(line), f))
        line[0] = 0;
    fclose(f);
    n = strcspn(line, "\r\n");
    while (a < n && line[a] == ' ')
        a++;
    while (n > a && line[n - 1] == ' ')
        n--;
    n -= a;
    if (n < 1 || n >= size || n >= CPL_NAME_MAX)
        return 0;
    for (i = 0; i < n; i++)
        if (line[a + i] < 0x20 || line[a + i] > 0x7e)
            return 0;
    memcpy(out, line + a, n);
    out[n] = 0;
    return 1;
}
