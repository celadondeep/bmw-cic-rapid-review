/* Flags shared between threads. gcc 3.3.5 (QNX 6.3.2, SH4) has neither
 * <stdatomic.h> nor __sync builtins.
 *
 * The CIC's SH4 is a single core, and an aligned 32-bit load or store is one
 * instruction, so load and store are plain volatile accesses; exchange (a
 * read-modify-write) goes through one mutex. No memory ordering beyond that:
 * use a mutex for anything that hands data over. Not together with the real
 * <stdatomic.h> in one file (same names). */
#ifndef CP_ATOMIC_H
#define CP_ATOMIC_H

typedef volatile int atomic_bool;
typedef volatile int atomic_int;

#define atomic_load(p) (*(p))
#define atomic_store(p, v) ((void)(*(p) = (v)))
#define atomic_exchange(p, v) cp_atomic_exchange((p), (int)(v))

int cp_atomic_exchange(volatile int *p, int v);

#endif
