#include "cp_atomic.h"

#include <pthread.h>

static pthread_mutex_t exchange_lock = PTHREAD_MUTEX_INITIALIZER;

int cp_atomic_exchange(volatile int *p, int v)
{
    int old;
    pthread_mutex_lock(&exchange_lock);
    old = *p;
    *p = v;
    pthread_mutex_unlock(&exchange_lock);
    return old;
}
