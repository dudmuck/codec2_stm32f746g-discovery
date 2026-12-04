/* pthread implementations of the kernel shim, running in real time. */
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <zephyr/kernel.h>

static uint64_t t_boot;

uint64_t sim_now_us(void)
{
	struct timespec ts;
	uint64_t t;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	t = (uint64_t)ts.tv_sec * 1000000u + ts.tv_nsec / 1000;
	if (!t_boot) {
		t_boot = t - 1000;
	}
	return t - t_boot;
}

void sim_sleep_until_us(uint64_t t)
{
	uint64_t now = sim_now_us();

	if (t > now) {
		usleep(t - now);
	}
}

uint32_t k_uptime_get_32(void) { return (uint32_t)(sim_now_us() / 1000); }
int64_t k_uptime_get(void) { return (int64_t)(sim_now_us() / 1000); }
void k_msleep(int ms) { if (ms > 0) usleep(ms * 1000); }
void k_busy_wait(unsigned us) { usleep(us); }

void sim_abstime(struct timespec *ts, int64_t ms)
{
	clock_gettime(CLOCK_REALTIME, ts);
	ts->tv_sec += ms / 1000;
	ts->tv_nsec += (ms % 1000) * 1000000;
	if (ts->tv_nsec >= 1000000000) {
		ts->tv_sec++;
		ts->tv_nsec -= 1000000000;
	}
}

void k_sem_give(struct k_sem *s)
{
	pthread_mutex_lock(&s->m);
	if (s->count < s->limit) {
		s->count++;
	}
	pthread_cond_signal(&s->c);
	pthread_mutex_unlock(&s->m);
}

int k_sem_take(struct k_sem *s, k_timeout_t t)
{
	struct timespec ts;
	int ret = 0;

	pthread_mutex_lock(&s->m);
	if (t.ms > 0) {
		sim_abstime(&ts, t.ms);
	}
	while (s->count == 0) {
		if (t.ms == 0) {
			ret = -EBUSY;
			break;
		} else if (t.ms < 0) {
			pthread_cond_wait(&s->c, &s->m);
		} else if (pthread_cond_timedwait(&s->c, &s->m, &ts) == ETIMEDOUT) {
			ret = -EAGAIN;
			break;
		}
	}
	if (ret == 0) {
		s->count--;
	}
	pthread_mutex_unlock(&s->m);
	return ret;
}

int k_msgq_put(struct k_msgq *q, const void *d, k_timeout_t t)
{
	int ret = -ENOMSG;

	(void)t;
	pthread_mutex_lock(&q->m);
	if (q->count < sizeof(q->buf)) {
		q->buf[(q->head + q->count) % sizeof(q->buf)] = *(const uint8_t *)d;
		q->count++;
		ret = 0;
	}
	pthread_mutex_unlock(&q->m);
	return ret;
}

int k_msgq_get(struct k_msgq *q, void *d, k_timeout_t t)
{
	int ret = -ENOMSG;

	(void)t;
	pthread_mutex_lock(&q->m);
	if (q->count > 0) {
		*(uint8_t *)d = q->buf[q->head];
		q->head = (q->head + 1) % sizeof(q->buf);
		q->count--;
		ret = 0;
	}
	pthread_mutex_unlock(&q->m);
	return ret;
}

static struct { void (*fn)(void *, void *, void *); const char *name; } threads[8];
static int n_threads;

void sim_thread_register(void (*fn)(void *, void *, void *), const char *name)
{
	threads[n_threads].fn = fn;
	threads[n_threads].name = name;
	n_threads++;
}

static void *tramp(void *arg)
{
	((void (*)(void *, void *, void *))arg)(NULL, NULL, NULL);
	return NULL;
}

void sim_threads_start(void)
{
	for (int i = 0; i < n_threads; i++) {
		pthread_t t;

		pthread_create(&t, NULL, tramp, (void *)threads[i].fn);
	}
}
