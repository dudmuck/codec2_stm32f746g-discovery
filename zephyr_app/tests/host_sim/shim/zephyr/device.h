#ifndef SIM_DEVICE_H
#define SIM_DEVICE_H
#include <stdbool.h>
struct device { int unused; };
#define DT_PATH(...) 0
#define DT_CHOSEN(x) 0
#define DEVICE_DT_GET(x) ((const struct device *)0)
static inline bool device_is_ready(const struct device *d) { return d != 0; }
#endif
