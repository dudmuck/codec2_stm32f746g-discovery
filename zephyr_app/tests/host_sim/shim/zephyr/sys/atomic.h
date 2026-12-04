#ifndef SIM_ATOMIC_H
#define SIM_ATOMIC_H
typedef long atomic_t;
static inline long atomic_get(const atomic_t *t) { return __atomic_load_n(t, __ATOMIC_SEQ_CST); }
static inline long atomic_set(atomic_t *t, long v) { return __atomic_exchange_n(t, v, __ATOMIC_SEQ_CST); }
#endif
