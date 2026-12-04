/* Host stand-in for the parts of <zephyr/kernel.h> the application uses. */
#ifndef SIM_ZEPHYR_KERNEL_H
#define SIM_ZEPHYR_KERNEL_H
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define ARG_UNUSED(x) (void)(x)
#define BIT(n) (1UL << (n))
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#define CLAMP(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))

typedef struct { int64_t ms; } k_timeout_t;      /* < 0: forever */
#define K_MSEC(x)  ((k_timeout_t){ (x) })
#define K_NO_WAIT  ((k_timeout_t){ 0 })
#define K_FOREVER  ((k_timeout_t){ -1 })

struct k_sem { pthread_mutex_t m; pthread_cond_t c; unsigned count, limit; };
#define K_SEM_DEFINE(name, init, lim) \
	struct k_sem name = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, init, lim }
void k_sem_give(struct k_sem *s);
int k_sem_take(struct k_sem *s, k_timeout_t t);

struct k_msgq { pthread_mutex_t m; uint8_t buf[64]; unsigned head, count; };
#define K_MSGQ_DEFINE(name, size, max, align) struct k_msgq name = { PTHREAD_MUTEX_INITIALIZER }
int k_msgq_put(struct k_msgq *q, const void *d, k_timeout_t t);
int k_msgq_get(struct k_msgq *q, void *d, k_timeout_t t);

#define K_PRIO_PREEMPT(x) (x)
#define K_FP_REGS 0
void sim_thread_register(void (*fn)(void *, void *, void *), const char *name);
#define K_THREAD_DEFINE(name, stack, fn, p1, p2, p3, prio, opts, delay) \
	__attribute__((constructor)) static void name##_reg(void) { sim_thread_register(fn, #name); }

uint32_t k_uptime_get_32(void);
int64_t k_uptime_get(void);
void k_msleep(int ms);
void k_busy_wait(unsigned us);
uint64_t sim_now_us(void);
void sim_sleep_until_us(uint64_t t);
void sim_abstime(struct timespec *ts, int64_t ms_from_now);
#endif
