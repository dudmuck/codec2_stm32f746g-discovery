#ifndef SIM_INPUT_H
#define SIM_INPUT_H
#include <stdint.h>
struct input_event { const struct device *dev; uint8_t sync; uint8_t type; uint16_t code; int32_t value; };
#define INPUT_EV_KEY 1
#define INPUT_KEY_0 11
/* The simulation presses the PTT button through this pointer. */
#define INPUT_CALLBACK_DEFINE(dev, cb, ud) void (*const sim_input_cb)(struct input_event *, void *) = cb
#endif
