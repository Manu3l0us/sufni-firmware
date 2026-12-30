#pragma once
#include <pthread.h>

typedef pthread_mutex_t critical_section_t;
static inline void critical_section_init(critical_section_t *lock) { pthread_mutex_init(lock, NULL); }
static inline void critical_section_enter_blocking(critical_section_t *lock) { pthread_mutex_lock(lock); }
static inline void critical_section_exit(critical_section_t *lock) { pthread_mutex_unlock(lock); }
