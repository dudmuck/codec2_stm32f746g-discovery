/*
 * Control interface of the WM8994 (I2C3, 7-bit address 0x1a) for ST's codec
 * driver, on the Zephyr I2C API.  The touch controller is on the same bus, so
 * going through the Zephyr driver keeps the two serialised.
 *
 * This file must not include wm8994.h: that header declares AUDIO_IO_Read()
 * as returning uint8_t, while ST's own implementation returns the full 16-bit
 * register and the codec driver depends on getting all 16 bits back (the chip
 * ID check compares against 0x8994).  The prototypes below are the ones from
 * stm32746g_discovery.c.
 */
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

static const struct device *const audio_i2c = DEVICE_DT_GET(DT_NODELABEL(i2c3));

void AUDIO_IO_Init(void)
{
	if (!device_is_ready(audio_i2c)) {
		printk("audio: i2c3 not ready\n");
	}
}

void AUDIO_IO_DeInit(void)
{
}

void AUDIO_IO_Write(uint8_t Addr, uint16_t Reg, uint16_t Value)
{
	uint8_t buf[4];

	sys_put_be16(Reg, &buf[0]);
	sys_put_be16(Value, &buf[2]);
	if (i2c_write(audio_i2c, buf, sizeof(buf), Addr >> 1) != 0) {
		printk("audio: i2c write reg %04x failed\n", Reg);
	}
}

uint16_t AUDIO_IO_Read(uint8_t Addr, uint16_t Reg)
{
	uint8_t reg[2];
	uint8_t val[2] = { 0, 0 };

	sys_put_be16(Reg, reg);
	if (i2c_write_read(audio_i2c, Addr >> 1, reg, sizeof(reg), val, sizeof(val)) != 0) {
		printk("audio: i2c read reg %04x failed\n", Reg);
		return 0;
	}
	return sys_get_be16(val);
}

void AUDIO_IO_Delay(uint32_t Delay)
{
	k_msleep(Delay);
}
