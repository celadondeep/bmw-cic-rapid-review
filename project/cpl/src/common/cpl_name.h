/* The car's name as the phone shows it: CPL_NAME, or the first line of CPL_NAME_TXT ("My BMW"), which
 * a stick's CPLSET/name.txt puts on the car. */
#ifndef CPL_NAME_H
#define CPL_NAME_H
#include <stddef.h>

#define CPL_NAME_MAX 32                /* with the final 0 */
/* Reads path into out (the first line, outer blanks and CR cut). 1 if it is a usable name: 1..31 printable
 * ASCII characters; else 0 and out holds fallback. A missing file is not an error. */
int cpl_name_read(const char *path, const char *fallback, char *out, size_t size);
#endif
