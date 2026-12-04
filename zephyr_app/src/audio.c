/*
 * Audio front end for the Zephyr port.
 *
 * The codec bring-up is ST's BSP (stm32746g_discovery_audio.c + wm8994.c),
 * compiled unchanged from the STM32CubeF7 submodule.  This file supplies what
 * the BSP expects from its environment:
 *   - the MSP init hooks (SAI2 pins, DMA2 streams), overriding the BSP's weak
 *     ones so that interrupts are routed through Zephyr and the EXTI15_10
 *     priority (shared with the radio DIO8 line and the user button) is left
 *     alone;
 *   - the DMA interrupt handlers;
 *   - the half/complete transfer callbacks, turned into kernel events.
 * The WM8994 register access (AUDIO_IO_*) is in audio_io.c.
 */
#include <errno.h>
#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <soc.h>

#include "stm32746g_discovery_audio.h"

#include "app.h"
#include "audio.h"

/* SAI handles owned by the BSP (not declared in its header) */
extern SAI_HandleTypeDef haudio_out_sai;
extern SAI_HandleTypeDef haudio_in_sai;

#define DEFAULT_MIC_GAIN   95
#define DEFAULT_OUT_VOLUME 64

#define EV_IN_HALF  BIT(0)
#define EV_IN_FULL  BIT(1)
#define EV_OUT_HALF BIT(2)
#define EV_OUT_FULL BIT(3)
#define EV_IN_ANY   (EV_IN_HALF | EV_IN_FULL)
#define EV_OUT_ANY  (EV_OUT_HALF | EV_OUT_FULL)

/* Raw NVIC priorities used by the BSP (0x0e / 0x0f on a 4-bit NVIC), minus the
 * levels Zephyr reserves: both end up at the low end, below the radio IRQ. */
#define AUDIO_OUT_IRQ_PRIO 5
#define AUDIO_IN_IRQ_PRIO  6

/* Two blocks per direction, interleaved stereo.  DMA targets must not sit
 * behind the data cache.  The FreeRTOS firmware used the SDRAM; here they are
 * in the DTCM RAM, which the DMA reaches through the AHB slave port and which
 * the data cache does not cover (46 KB of its 64 KB). */
#define BUF_SAMPLES (2 * AUDIO_MAX_BLOCK_FRAMES * 2)

static int16_t __dtcm_noinit_section __aligned(4) in_buf[BUF_SAMPLES];
static int16_t __dtcm_noinit_section __aligned(4) out_buf[BUF_SAMPLES];

static K_EVENT_DEFINE(audio_events);

static unsigned block_frames;
static unsigned block_samples;      /* = block_frames * 2 channels */
static uint32_t rate_hz;
static uint8_t mic_gain = DEFAULT_MIC_GAIN;
static uint8_t out_volume = DEFAULT_OUT_VOLUME;
static bool started;

static volatile uint32_t in_last;   /* most recent microphone event */
static volatile uint32_t out_last;  /* most recent speaker event */
static volatile uint32_t out_overruns;
static volatile uint32_t dma_errors;

/* ---- interrupt plumbing ---------------------------------------------------- */

static void sai_tx_dma_isr(const void *arg)
{
	ARG_UNUSED(arg);
	HAL_DMA_IRQHandler(haudio_out_sai.hdmatx);
}

static void sai_rx_dma_isr(const void *arg)
{
	ARG_UNUSED(arg);
	HAL_DMA_IRQHandler(haudio_in_sai.hdmarx);
}

static void audio_irq_setup(void)
{
	static bool done;

	if (done) {
		return;
	}
	done = true;

	IRQ_CONNECT(DMA2_Stream4_IRQn, AUDIO_OUT_IRQ_PRIO, sai_tx_dma_isr, NULL, 0);
	IRQ_CONNECT(DMA2_Stream7_IRQn, AUDIO_IN_IRQ_PRIO, sai_rx_dma_isr, NULL, 0);
}

/* ---- BSP hooks ------------------------------------------------------------- */

/* SAI2 block A (master transmitter): MCLK PI4, SCK PI5, SD PI6, FS PI7,
 * DMA2 stream 4 channel 3. */
void BSP_AUDIO_OUT_MspInit(SAI_HandleTypeDef *hsai, void *Params)
{
	static DMA_HandleTypeDef hdma_sai_tx;
	GPIO_InitTypeDef gpio = { 0 };

	ARG_UNUSED(Params);

	AUDIO_OUT_SAIx_CLK_ENABLE();
	AUDIO_OUT_SAIx_MCLK_ENABLE();
	AUDIO_OUT_SAIx_SCK_SD_ENABLE();
	AUDIO_OUT_SAIx_FS_ENABLE();

	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_HIGH;

	gpio.Pin = AUDIO_OUT_SAIx_FS_PIN;
	gpio.Alternate = AUDIO_OUT_SAIx_FS_SD_MCLK_AF;
	HAL_GPIO_Init(AUDIO_OUT_SAIx_FS_GPIO_PORT, &gpio);

	gpio.Pin = AUDIO_OUT_SAIx_SCK_PIN;
	gpio.Alternate = AUDIO_OUT_SAIx_SCK_AF;
	HAL_GPIO_Init(AUDIO_OUT_SAIx_SCK_SD_GPIO_PORT, &gpio);

	gpio.Pin = AUDIO_OUT_SAIx_SD_PIN;
	gpio.Alternate = AUDIO_OUT_SAIx_FS_SD_MCLK_AF;
	HAL_GPIO_Init(AUDIO_OUT_SAIx_SCK_SD_GPIO_PORT, &gpio);

	gpio.Pin = AUDIO_OUT_SAIx_MCLK_PIN;
	gpio.Alternate = AUDIO_OUT_SAIx_FS_SD_MCLK_AF;
	HAL_GPIO_Init(AUDIO_OUT_SAIx_MCLK_GPIO_PORT, &gpio);

	AUDIO_OUT_SAIx_DMAx_CLK_ENABLE();

	if (hsai->Instance == AUDIO_OUT_SAIx) {
		hdma_sai_tx.Init.Channel = AUDIO_OUT_SAIx_DMAx_CHANNEL;
		hdma_sai_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
		hdma_sai_tx.Init.PeriphInc = DMA_PINC_DISABLE;
		hdma_sai_tx.Init.MemInc = DMA_MINC_ENABLE;
		hdma_sai_tx.Init.PeriphDataAlignment = AUDIO_OUT_SAIx_DMAx_PERIPH_DATA_SIZE;
		hdma_sai_tx.Init.MemDataAlignment = AUDIO_OUT_SAIx_DMAx_MEM_DATA_SIZE;
		hdma_sai_tx.Init.Mode = DMA_CIRCULAR;
		hdma_sai_tx.Init.Priority = DMA_PRIORITY_HIGH;
		hdma_sai_tx.Init.FIFOMode = DMA_FIFOMODE_ENABLE;
		hdma_sai_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
		hdma_sai_tx.Init.MemBurst = DMA_MBURST_SINGLE;
		hdma_sai_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;
		hdma_sai_tx.Instance = AUDIO_OUT_SAIx_DMAx_STREAM;

		__HAL_LINKDMA(hsai, hdmatx, hdma_sai_tx);
		HAL_DMA_DeInit(&hdma_sai_tx);
		HAL_DMA_Init(&hdma_sai_tx);
	}

	audio_irq_setup();
	irq_enable(DMA2_Stream4_IRQn);
}

/* SAI2 block B (slave receiver, synchronous to block A): SD PG10,
 * DMA2 stream 7 channel 0.  The codec interrupt pin (PH15) is not used. */
void BSP_AUDIO_IN_MspInit(SAI_HandleTypeDef *hsai, void *Params)
{
	static DMA_HandleTypeDef hdma_sai_rx;
	GPIO_InitTypeDef gpio = { 0 };

	ARG_UNUSED(Params);

	AUDIO_IN_SAIx_CLK_ENABLE();
	AUDIO_IN_SAIx_SD_ENABLE();

	gpio.Pin = AUDIO_IN_SAIx_SD_PIN;
	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FAST;
	gpio.Alternate = AUDIO_IN_SAIx_SD_AF;
	HAL_GPIO_Init(AUDIO_IN_SAIx_SD_GPIO_PORT, &gpio);

	AUDIO_IN_SAIx_DMAx_CLK_ENABLE();

	if (hsai->Instance == AUDIO_IN_SAIx) {
		hdma_sai_rx.Init.Channel = AUDIO_IN_SAIx_DMAx_CHANNEL;
		hdma_sai_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
		hdma_sai_rx.Init.PeriphInc = DMA_PINC_DISABLE;
		hdma_sai_rx.Init.MemInc = DMA_MINC_ENABLE;
		hdma_sai_rx.Init.PeriphDataAlignment = AUDIO_IN_SAIx_DMAx_PERIPH_DATA_SIZE;
		hdma_sai_rx.Init.MemDataAlignment = AUDIO_IN_SAIx_DMAx_MEM_DATA_SIZE;
		hdma_sai_rx.Init.Mode = DMA_CIRCULAR;
		hdma_sai_rx.Init.Priority = DMA_PRIORITY_HIGH;
		hdma_sai_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
		hdma_sai_rx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
		hdma_sai_rx.Init.MemBurst = DMA_MBURST_SINGLE;
		hdma_sai_rx.Init.PeriphBurst = DMA_PBURST_SINGLE;
		hdma_sai_rx.Instance = AUDIO_IN_SAIx_DMAx_STREAM;

		__HAL_LINKDMA(hsai, hdmarx, hdma_sai_rx);
		HAL_DMA_DeInit(&hdma_sai_rx);
		HAL_DMA_Init(&hdma_sai_rx);
	}

	audio_irq_setup();
	irq_enable(DMA2_Stream7_IRQn);
}

void BSP_AUDIO_IN_HalfTransfer_CallBack(void)
{
	in_last = EV_IN_HALF;
	k_event_post(&audio_events, EV_IN_HALF);
}

void BSP_AUDIO_IN_TransferComplete_CallBack(void)
{
	in_last = EV_IN_FULL;
	k_event_post(&audio_events, EV_IN_FULL);
}

void BSP_AUDIO_OUT_HalfTransfer_CallBack(void)
{
	if (k_event_test(&audio_events, EV_OUT_ANY)) {
		out_overruns++;
	}
	out_last = EV_OUT_HALF;
	k_event_post(&audio_events, EV_OUT_HALF);
	app_wake();
}

void BSP_AUDIO_OUT_TransferComplete_CallBack(void)
{
	if (k_event_test(&audio_events, EV_OUT_ANY)) {
		out_overruns++;
	}
	out_last = EV_OUT_FULL;
	k_event_post(&audio_events, EV_OUT_FULL);
	app_wake();
}

void BSP_AUDIO_IN_Error_CallBack(void)
{
	dma_errors++;
}

void BSP_AUDIO_OUT_Error_CallBack(void)
{
	dma_errors++;
}

/* ---- API ------------------------------------------------------------------- */

/* Take one of two pending events.  When both are pending the older one goes
 * first, so that a late consumer catches up in order. */
static uint32_t take_event(uint32_t pending, uint32_t half, uint32_t full, uint32_t last)
{
	uint32_t pick = pending & (half | full);

	if (pick == (half | full)) {
		pick = (last == half) ? full : half;
	}
	k_event_clear(&audio_events, pick);
	return pick;
}

int audio_early_init(void)
{
	if (BSP_AUDIO_OUT_Init(OUTPUT_DEVICE_HEADPHONE, 0, I2S_AUDIOFREQ_16K) != AUDIO_OK) {
		return -EIO;
	}
	BSP_AUDIO_OUT_SetMute(AUDIO_MUTE_ON);
	return 0;
}

int audio_start(uint32_t rate, unsigned frames)
{
	if (frames == 0 || frames > AUDIO_MAX_BLOCK_FRAMES) {
		return -EINVAL;
	}

	rate_hz = rate;
	block_frames = frames;
	block_samples = frames * 2;

	memset(in_buf, 0, sizeof(in_buf));
	memset(out_buf, 0, sizeof(out_buf));
	k_event_clear(&audio_events, EV_IN_ANY | EV_OUT_ANY);

	if (BSP_AUDIO_IN_OUT_Init(INPUT_DEVICE_DIGITAL_MICROPHONE_2, OUTPUT_DEVICE_HEADPHONE,
				  rate, DEFAULT_AUDIO_IN_BIT_RESOLUTION,
				  DEFAULT_AUDIO_IN_CHANNEL_NBR) != AUDIO_OK) {
		return -EIO;
	}

	/* Record takes a count of 16-bit words, Play a size in bytes: both
	 * describe the whole two-block buffer. */
	BSP_AUDIO_IN_Record((uint16_t *)in_buf, 2 * block_samples);
	BSP_AUDIO_OUT_SetAudioFrameSlot(CODEC_AUDIOFRAME_SLOT_02);
	BSP_AUDIO_OUT_Play((uint16_t *)out_buf, 2 * block_samples * sizeof(int16_t));
	BSP_AUDIO_IN_SetVolume(mic_gain);

	started = true;
	return 0;
}

unsigned audio_block_frames(void)
{
	return block_frames;
}

uint32_t audio_rate_hz(void)
{
	return rate_hz;
}

const int16_t *audio_in_wait(k_timeout_t timeout, bool *overrun)
{
	uint32_t ev = k_event_wait(&audio_events, EV_IN_ANY, false, timeout);

	if ((ev & EV_IN_ANY) == 0) {
		return NULL;
	}
	if (overrun != NULL) {
		*overrun = (ev & EV_IN_ANY) == EV_IN_ANY;
	}
	ev = take_event(ev, EV_IN_HALF, EV_IN_FULL, in_last);
	return (ev == EV_IN_HALF) ? in_buf : &in_buf[block_samples];
}

void audio_in_flush(void)
{
	k_event_clear(&audio_events, EV_IN_ANY);
}

int16_t *audio_out_wait(k_timeout_t timeout)
{
	uint32_t ev = k_event_wait(&audio_events, EV_OUT_ANY, false, timeout);

	if ((ev & EV_OUT_ANY) == 0) {
		return NULL;
	}
	ev = take_event(ev, EV_OUT_HALF, EV_OUT_FULL, out_last);
	return (ev == EV_OUT_HALF) ? out_buf : &out_buf[block_samples];
}

int16_t *audio_out_poll(void)
{
	return audio_out_wait(K_NO_WAIT);
}

void audio_out_flush(void)
{
	k_event_clear(&audio_events, EV_OUT_ANY);
}

int16_t *audio_out_buffer(void)
{
	return out_buf;
}

uint32_t audio_out_overruns(bool reset)
{
	uint32_t n = out_overruns;

	if (reset) {
		out_overruns = 0;
	}
	return n;
}

int audio_set_mic_gain(uint8_t gain)
{
	if (gain > 100) {
		gain = 100;
	}
	mic_gain = gain;
	if (!started) {
		return 0;
	}
	return (BSP_AUDIO_IN_SetVolume(gain) == AUDIO_OK) ? 0 : -EIO;
}

int audio_set_volume(uint8_t volume)
{
	if (volume > 100) {
		volume = 100;
	}
	out_volume = volume;
	if (!started) {
		return 0;
	}
	return (BSP_AUDIO_OUT_SetVolume(volume) == AUDIO_OK) ? 0 : -EIO;
}

uint8_t audio_get_mic_gain(void)
{
	return mic_gain;
}

uint8_t audio_get_volume(void)
{
	return out_volume;
}
