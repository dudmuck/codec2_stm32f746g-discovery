/*
 * Semtech lr20xx_driver HAL on Zephyr SPI + GPIO, plus the board glue
 * (control pins, DIO8 interrupt, radio service thread).
 *
 * Replaces lr20xx/lr20xx_hal.c, the pin setup in lr20xx/lr20xx.c and the
 * RadioSvc task of the FreeRTOS firmware.
 */
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#include "app.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_hal.h"
#include "lr20xx_system_types.h"

#define LR20XX_NODE DT_ALIAS(lr20xx)

#define NO_CMD 0xffff

/* BUSY normally drops within microseconds; calibrations can take ~10 ms. */
#define BUSY_SPIN_US    500
#define BUSY_TIMEOUT_MS 100

/* The radio thread also polls, in case DIO8 is found high without an edge. */
#define RADIO_POLL_MS 50

static const struct spi_dt_spec bus =
	SPI_DT_SPEC_GET(LR20XX_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
static const struct gpio_dt_spec nreset = GPIO_DT_SPEC_GET(LR20XX_NODE, reset_gpios);
static const struct gpio_dt_spec busy = GPIO_DT_SPEC_GET(LR20XX_NODE, busy_gpios);
static const struct gpio_dt_spec dio8 = GPIO_DT_SPEC_GET(LR20XX_NODE, irq_gpios);

static struct gpio_callback dio8_cb;
static K_MUTEX_DEFINE(radio_mutex);
static K_SEM_DEFINE(radio_irq_sem, 0, 1);

static K_THREAD_STACK_DEFINE(radio_stack, 4096);
static struct k_thread radio_thread;
static bool radio_thread_started;

/* Status word clocked out by the chip during the first two command bytes.
 * radio_lr20xx.c reads it for the cached chip mode. */
lr20xx_stat_t stat;
static uint8_t commands_after_reset = 2;
static uint16_t saved_command = NO_CMD;
uint16_t bad_command;

/* Set in the DIO8 ISR, cleared by LR20xx_service() */
volatile uint8_t dio8_irq_pending;

/* ---- lock ------------------------------------------------------------------ */

void radio_lock(void)
{
	k_mutex_lock(&radio_mutex, K_FOREVER);
}

void radio_unlock(void)
{
	k_mutex_unlock(&radio_mutex);
}

/* ---- pins ------------------------------------------------------------------ */

bool lr20xx_board_busy(void)
{
	return gpio_pin_get_dt(&busy) > 0;
}

bool lr20xx_board_dio8(void)
{
	return gpio_pin_get_dt(&dio8) > 0;
}

void lr20xx_board_set_nreset(bool asserted)
{
	gpio_pin_set_dt(&nreset, asserted ? 1 : 0);
}

static void dio8_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	if (LR20xx_dio8_topHalf != NULL) {
		LR20xx_dio8_topHalf();
	} else {
		dio8_irq_pending = 1;
	}
	k_sem_give(&radio_irq_sem);
}

static void radio_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		k_sem_take(&radio_irq_sem, K_MSEC(RADIO_POLL_MS));

		radio_lock();
		/* true: the chip was busy and nothing was serviced */
		if (LR20xx_service()) {
			k_sem_give(&radio_irq_sem);
			radio_unlock();
			k_msleep(1);
			continue;
		}
		radio_unlock();
	}
}

void init_lr20xx(void)
{
	static bool done;

	if (done) {
		return;
	}

	if (!spi_is_ready_dt(&bus) || !gpio_is_ready_dt(&nreset) ||
	    !gpio_is_ready_dt(&busy) || !gpio_is_ready_dt(&dio8)) {
		printf("\e[31mLR20xx: SPI/GPIO devices not ready\e[0m\r\n");
		return;
	}

	gpio_pin_configure_dt(&nreset, GPIO_OUTPUT_INACTIVE);   /* reset released */
	gpio_pin_configure_dt(&busy, GPIO_INPUT);
	gpio_pin_configure_dt(&dio8, GPIO_INPUT);

	gpio_init_callback(&dio8_cb, dio8_isr, BIT(dio8.pin));
	gpio_add_callback(dio8.port, &dio8_cb);
	done = true;
}

void lr20xx_board_irq_start(void)
{
	gpio_pin_interrupt_configure_dt(&dio8, GPIO_INT_EDGE_TO_ACTIVE);

	if (!radio_thread_started) {
		radio_thread_started = true;
		k_thread_create(&radio_thread, radio_stack, K_THREAD_STACK_SIZEOF(radio_stack),
				radio_thread_fn, NULL, NULL, NULL,
				K_PRIO_PREEMPT(RADIO_THREAD_PRIO), 0, K_NO_WAIT);
		k_thread_name_set(&radio_thread, "radio");
	}
	/* Pick up anything that was raised before the interrupt was unmasked */
	k_sem_give(&radio_irq_sem);
}

/* ---- Semtech HAL ----------------------------------------------------------- */

static const char *chip_mode_str(void)
{
	switch (stat.bits.chip_mode) {
	case LR20XX_SYSTEM_CHIP_MODE_SLEEP: return "SLEEP";
	case LR20XX_SYSTEM_CHIP_MODE_STBY_RC: return "STBY_RC";
	case LR20XX_SYSTEM_CHIP_MODE_STBY_XOSC: return "STBY_XOSC";
	case LR20XX_SYSTEM_CHIP_MODE_FS: return "FS";
	case LR20XX_SYSTEM_CHIP_MODE_RX: return "RX";
	case LR20XX_SYSTEM_CHIP_MODE_TX: return "TX";
	default: return "???";
	}
}

/* Returns true when the chip reported an error for the previous command. */
static bool check_stat(const uint8_t *raw)
{
	bool ret = false;

	stat.word = ((uint16_t)raw[0] << 8) | raw[1];

	/* The first command after reset gets an invalid 0x0000 status, and the
	 * second gets the status of the first: skip both. */
	if (commands_after_reset > 0) {
		commands_after_reset--;
		return false;
	}

	if (stat.bits.command_status == LR20XX_SYSTEM_CMD_STATUS_PERR) {
		printf("CMD_STATUS_PERR cmd=%04x %s\n", saved_command, chip_mode_str());
		ret = true;
	} else if (stat.bits.command_status == LR20XX_SYSTEM_CMD_STATUS_FAIL) {
		printf("%04x CMD_STATUS_FAIL cmd=%04x, %s\n", stat.word, saved_command,
		       chip_mode_str());
		ret = true;
	}
	if (ret) {
		bad_command = saved_command;
	}
	return ret;
}

static int wait_on_busy(void)
{
	int64_t deadline;

	for (int i = 0; i < BUSY_SPIN_US; i++) {
		if (!lr20xx_board_busy()) {
			return 0;
		}
		k_busy_wait(1);
	}

	deadline = k_uptime_get() + BUSY_TIMEOUT_MS;
	while (lr20xx_board_busy()) {
		if (k_uptime_get() > deadline) {
			return -1;
		}
		k_msleep(1);
	}
	return 0;
}

lr20xx_hal_status_t lr20xx_hal_write(const void *context, const uint8_t *command,
				     const uint16_t command_length, const uint8_t *data,
				     const uint16_t data_length)
{
	uint8_t status[2] = { 0, 0 };
	const struct spi_buf tx_bufs[] = {
		{ .buf = (void *)command, .len = command_length },
		{ .buf = (void *)data, .len = data_length },
	};
	const struct spi_buf rx_bufs[] = {
		{ .buf = status, .len = MIN(command_length, sizeof(status)) },
	};
	const struct spi_buf_set tx = { .buffers = tx_bufs, .count = data_length ? 2 : 1 };
	const struct spi_buf_set rx = { .buffers = rx_bufs, .count = 1 };
	bool stat_fail = false;
	int err;

	ARG_UNUSED(context);

	radio_lock();
	if (wait_on_busy() < 0) {
		printf("wait_on_busy fail\r\ndevice not ready\r\n");
		radio_unlock();
		return LR20XX_HAL_STATUS_ERROR;
	}

	err = spi_transceive_dt(&bus, &tx, &rx);
	if (err == 0 && command_length >= 2) {
		stat_fail = check_stat(status);
		saved_command = ((uint16_t)command[0] << 8) + command[1];
	}
	radio_unlock();

	return (err != 0 || stat_fail) ? LR20XX_HAL_STATUS_ERROR : LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_read(const void *context, const uint8_t *command,
				    const uint16_t command_length, uint8_t *data,
				    const uint16_t data_length)
{
	uint8_t status[2] = { 0, 0 };
	const struct spi_buf cmd_tx_bufs[] = {
		{ .buf = (void *)command, .len = command_length },
	};
	const struct spi_buf cmd_rx_bufs[] = {
		{ .buf = status, .len = MIN(command_length, sizeof(status)) },
	};
	const struct spi_buf_set cmd_tx = { .buffers = cmd_tx_bufs, .count = 1 };
	const struct spi_buf_set cmd_rx = { .buffers = cmd_rx_bufs, .count = 1 };
	bool stat_fail = false;
	int err;

	ARG_UNUSED(context);

	radio_lock();
	if (wait_on_busy() < 0) {
		printf("wait_on_busy fail\r\ndevice not ready\r\n");
		radio_unlock();
		return LR20XX_HAL_STATUS_ERROR;
	}

	err = spi_transceive_dt(&bus, &cmd_tx, &cmd_rx);
	if (err == 0 && command_length >= 2) {
		stat_fail = check_stat(status);
		saved_command = ((uint16_t)command[0] << 8) + command[1];
	}

	if (err == 0 && data_length > 0) {
		/* Response phase: two dummy bytes (status again), then the data.
		 * MOSI is held at zero by the SPI driver when no TX buffer is
		 * given. */
		const struct spi_buf rsp_bufs[] = {
			{ .buf = NULL, .len = 2 },
			{ .buf = data, .len = data_length },
		};
		const struct spi_buf_set rsp = { .buffers = rsp_bufs, .count = 2 };

		wait_on_busy();
		err = spi_read_dt(&bus, &rsp);
	}
	radio_unlock();

	return (err != 0 || stat_fail) ? LR20XX_HAL_STATUS_ERROR : LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read_fifo(const void *context, const uint8_t *command,
						const uint16_t command_length, uint8_t *data,
						const uint16_t data_length)
{
	/* One chip-select assertion: command out (status in), then data in. */
	uint8_t status[2] = { 0, 0 };
	const uint16_t stat_len = MIN(command_length, sizeof(status));
	const struct spi_buf tx_bufs[] = {
		{ .buf = (void *)command, .len = command_length },
	};
	const struct spi_buf rx_bufs[] = {
		{ .buf = status, .len = stat_len },
		{ .buf = NULL, .len = command_length - stat_len },
		{ .buf = data, .len = data_length },
	};
	const struct spi_buf_set tx = { .buffers = tx_bufs, .count = 1 };
	const struct spi_buf_set rx = { .buffers = rx_bufs, .count = 3 };
	bool stat_fail = false;
	int err;

	ARG_UNUSED(context);

	radio_lock();
	if (wait_on_busy() < 0) {
		printf("wait_on_busy fail\r\ndevice not ready\r\n");
		radio_unlock();
		return LR20XX_HAL_STATUS_ERROR;
	}

	err = spi_transceive_dt(&bus, &tx, &rx);
	if (err == 0 && command_length >= 2) {
		stat_fail = check_stat(status);
		saved_command = ((uint16_t)command[0] << 8) + command[1];
	}
	radio_unlock();

	return (err != 0 || stat_fail) ? LR20XX_HAL_STATUS_ERROR : LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read(const void *context, uint8_t *data,
					   const uint16_t data_length)
{
	const struct spi_buf rx_bufs[] = {
		{ .buf = data, .len = data_length },
	};
	const struct spi_buf_set rx = { .buffers = rx_bufs, .count = 1 };
	int err;

	ARG_UNUSED(context);

	radio_lock();
	if (wait_on_busy() < 0) {
		radio_unlock();
		return LR20XX_HAL_STATUS_ERROR;
	}
	err = spi_read_dt(&bus, &rx);
	radio_unlock();

	return (err != 0) ? LR20XX_HAL_STATUS_ERROR : LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_reset(const void *context)
{
	ARG_UNUSED(context);

	radio_lock();
	lr20xx_board_set_nreset(true);
	k_msleep(1);
	lr20xx_board_set_nreset(false);

	/* Skip the status check for the first 2 commands after reset */
	commands_after_reset = 2;
	radio_unlock();

	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_wakeup(const void *context)
{
	ARG_UNUSED(context);

	/* BUSY stays high in sleep mode; a short pulse on NSS wakes the chip. */
	radio_lock();
	gpio_pin_set_dt(&bus.config.cs.gpio, 1);
	k_msleep(1);
	gpio_pin_set_dt(&bus.config.cs.gpio, 0);
	radio_unlock();

	return (wait_on_busy() < 0) ? LR20XX_HAL_STATUS_ERROR : LR20XX_HAL_STATUS_OK;
}
