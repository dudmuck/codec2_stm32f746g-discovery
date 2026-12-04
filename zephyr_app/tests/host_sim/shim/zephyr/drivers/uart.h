#ifndef SIM_UART_H
#define SIM_UART_H
#include <zephyr/device.h>
#include <stdint.h>
typedef void (*uart_irq_callback_user_data_t)(const struct device *dev, void *user_data);
static inline int uart_irq_update(const struct device *d) { (void)d; return 0; }
static inline int uart_irq_rx_ready(const struct device *d) { (void)d; return 0; }
static inline int uart_fifo_read(const struct device *d, uint8_t *b, int n) { (void)d; (void)b; (void)n; return 0; }
static inline int uart_irq_callback_user_data_set(const struct device *d, uart_irq_callback_user_data_t cb, void *u) { (void)d; (void)cb; (void)u; return 0; }
static inline void uart_irq_rx_enable(const struct device *d) { (void)d; }
#endif
