/*
 * LR2021 radio layer: chip bring-up, modem configuration, streaming transmit
 * through the 256-byte FIFO and the time-on-air maths that picks SF and
 * buffering for each Opus rate.
 *
 * Forked from lr20xx_hal/radio_lr20xx.c of the FreeRTOS firmware.  Changes for
 * the Zephyr port:
 *   - platform includes; the DIO8 interrupt and service thread are started
 *     from lr20xx_hal_zephyr.c at the end of Init_lr20xx();
 *   - Radio_txDoneBottom() / Send_lr20xx_streaming(): three-state transmit
 *     machine driven by events, and a transmission shorter than one packet
 *     goes out as a short packet instead of a full-length one;
 *   - printf formats (uint32_t is unsigned int under Zephyr).
 * The modem settings and everything that decides what is on the air
 * (sync word, header, CRC, preamble, SF/BW selection) are unchanged.
 */
#include <stdio.h>
#include <string.h>
#include "radio.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_system.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_fifo.h"
#include "lr20xx_hal.h"  /* for lr20xx_stat_t */
#include "app.h"

/* Modem-specific includes */
#ifdef MODEM_FSK
#include "lr20xx_radio_fsk.h"
#else
#include "lr20xx_radio_lora.h"
#endif

/* Cached status from the HAL layer (lr20xx_hal_zephyr.c) - updated on every SPI transaction */
extern lr20xx_stat_t stat;

/* Uncomment to enable TCXO instead of crystal oscillator */
// #define LR20XX_USE_TCXO
#ifdef LR20XX_USE_TCXO
#define LR20XX_TCXO_SUPPLY          LR20XX_SYSTEM_TCXO_CTRL_3_0V
#define LR20XX_TCXO_STARTUP_TICKS   300  /* 300 x 30.52µs = ~9.2ms */
#endif

static const RadioEvents_t* RadioEvents;

#ifdef MODEM_FSK
/* FSK configuration */
#define FSK_SYNCWORD_LENGTH_BITS    32
#define FSK_PREAMBLE_LENGTH_BITS    40
#define FSK_DEFAULT_BITRATE         50000   /* 50 kbps default */
#define FSK_DEFAULT_FDEV            25000   /* 25 kHz deviation */

static const uint8_t fsk_sync_word[LR20XX_RADIO_FSK_SYNCWORD_LENGTH] = {
    0x00, 0x00, 0x00, 0x00, 0xC1, 0x94, 0xC1, 0x94  /* 32-bit sync word in LSBs */
};

/* Static packet params - set by FSKPacketConfig_lr20xx(), used by Send_lr20xx() */
static lr20xx_radio_fsk_pkt_params_t fsk_pkt_params;

/* Static modulation params - set by FSKModemConfig_lr20xx() */
static lr20xx_radio_fsk_mod_params_t fsk_mod_params;

#else /* MODEM_LORA */
/* LoRa sync word: 0x12 = Private Network, 0x34 = Public Network (LoRaWAN) */
#define LR20XX_LORA_SYNCWORD        0x12

/* Static packet params - set by LoRaPacketConfig_lr20xx(), used by Send_lr20xx() */
static lr20xx_radio_lora_pkt_params_t lora_pkt_params;

/* Static modulation params - set by LoRaModemConfig_lr20xx(), used by is_bw_at_*(), is_sf_at_*() */
static lr20xx_radio_lora_mod_params_t lora_mod_params;
#endif /* MODEM_FSK */

/* Streaming TX state - allows sending frames to FIFO incrementally */
volatile uint16_t tx_fifo_idx;        /* how much of tx_buf has been sent to FIFO */
volatile uint16_t tx_total_size;      /* total packet size to transmit */
volatile uint16_t tx_bytes_sent;      /* bytes actually transmitted (updated after each TxDone) */
volatile uint8_t streaming_tx_active; /* flag: streaming TX in progress */
volatile uint16_t tx_buf_produced;    /* how much encoder has written to tx_buf */

/* External: tx_buf write index from stream.c */
extern volatile uint16_t tx_buf_idx;

/* Streaming TX state machine */
volatile stream_state_t stream_state = STREAM_IDLE;
volatile uint32_t stream_underflow_count = 0;

/* Length of the packet currently on air (set by Send_lr20xx_streaming) */
static uint8_t tx_pkt_len;

/* Radio thread, radio lock held */
void Radio_txDoneBottom()
{
    streaming_tx_active = 0;

    if (stream_state == STREAM_WAIT_TX) {
        /* One packet just completed */
        tx_bytes_sent += tx_pkt_len;

        if (tx_bytes_sent < tx_total_size) {
            /* Multi-packet mode: more data to send for the current Opus frame.
             * Re-enable streaming flag BEFORE writing to FIFO (Send_lr20xx_fifo_continue checks it) */
            streaming_tx_active = 1;
            lr20xx_radio_fifo_clear_tx(NULL);  /* Clear FIFO before next packet */
            Send_lr20xx_fifo_continue();  /* Write next packet's data to FIFO */
            ASSERT_LR20XX_RC( lr20xx_radio_common_set_tx(NULL, 0) );
            LR20xx_chipMode = LR20XX_SYSTEM_CHIP_MODE_TX;
            return;  /* Don't notify the application yet */
        }
    } else if (stream_state == STREAM_TX_ACTIVE) {
        /* Underflow: TX completed before all frames were encoded */
        stream_underflow_count++;
        printf("\e[31mTX underflow #%u\e[0m\r\n", stream_underflow_count);
    }
    stream_state = STREAM_IDLE;

    if (RadioEvents->TxDone_botHalf)
        RadioEvents->TxDone_botHalf();
}

void Radio_rx_done(uint8_t size, float rssi, float snr, float rssi_signal, bool status_valid)
{
    RadioEvents->RxDone(size, rssi, snr, rssi_signal, status_valid);
}

void Radio_timeout_callback(bool tx)
{
    if (!tx) {
        if (RadioEvents->RxTimeout)
            RadioEvents->RxTimeout();
#ifdef RX_INDICATION
        RX_INDICATION = 0;
#endif
    } // else TODO tx timeout
}

void Radio_chipModeChange()
{
    /* indicate radio mode with LEDs, if desired */
}

/* External flag for fast interrupt response */
extern volatile uint8_t dio8_irq_pending;

void Radio_dio8_top_half()
{
    /* Set flag immediately for fast polling response */
    dio8_irq_pending = 1;

    /* The radio thread is woken by the caller (dio8_isr) */

    if (RadioEvents->DioPin_top_half) {
        RadioEvents->DioPin_top_half();
	}

	// probably use lr20xx_stat_t stat.bits.chip_mode from lr20xx_hal.c to get chip mode, LR20XX_SYSTEM_CHIP_MODE_TX
	if (LR20xx_chipMode == LR20XX_SYSTEM_CHIP_MODE_TX) {
        /* TxDone handling requires low latency, but this could be other interrupt during TX such as fifo-irq */
        if (RadioEvents->TxDone_topHalf) {
            RadioEvents->TxDone_topHalf();
        }
	}
}

static int lr20xx_hal_wait_on_busy( unsigned cnts )
{
	unsigned cnt = 0;
	while (BUSY) {
		delay_ticks(1);
		if (++cnt > cnts) {
			return -1;
		}
	}
	return 0;
}

static void Init_lr20xx(const RadioEvents_t* e)
{
	bool okay;

	// pin initializtion require prior to using reset pin
    init_lr20xx();

	printf("Init_lr20xx built %s %s\r\n", __DATE__, __TIME__);
	do {
		printf("radio reset\r\n");
		lr20xx_system_reset(NULL);
		okay = lr20xx_hal_wait_on_busy(300) == 0;
		if (!okay) {
			printf("hw_reset busy stuck hi\r\n");
		}
	} while (!okay);
	printf("radio reset ok\r\n");

    LR20xx_txDone = Radio_txDoneBottom;
    LR20xx_rxDone = Radio_rx_done;
    LR20xx_timeout = Radio_timeout_callback;
    LR20xx_chipModeChange = Radio_chipModeChange;
    LR20xx_dio8_topHalf = Radio_dio8_top_half;
    lorahal.irqTopHalf = LR20xx_dio8_topHalf;
 
    RadioEvents = e;

	/* After reset, the first command wakes the device but may not execute properly.
	 * Send GetVersion first as a wake-up command (will return v0.0), then
	 * configure regulator mode, then verify with another GetVersion. */
	{
		lr20xx_system_version_t version;
		lr20xx_system_get_version(NULL, &version);  /* wake-up command, ignore result */
	}

	/* Configure regulator mode to DC-DC for better power efficiency */
	ASSERT_LR20XX_RC( lr20xx_system_set_reg_mode(NULL, LR20XX_SYSTEM_REG_MODE_DCDC) );

	{
		lr20xx_status_t status;
		lr20xx_system_version_t version;
		delay_ticks(10);
		do {
			status = lr20xx_system_get_version(NULL, &version);
			if (status != LR20XX_STATUS_OK) {
				printf("get version fail\r\n");
				delay_ticks(50);
			} else if (version.major == 0 && version.minor == 0) {
				printf("version 0.0, unexpected\r\n");
				status = LR20XX_STATUS_ERROR;
				delay_ticks(10);
			}
		} while (status != LR20XX_STATUS_OK);
		printf("LR20xx v%u.%u\r\n", version.major, version.minor);
	}

#ifdef LR20XX_USE_TCXO
	/* Configure TCXO if enabled */
	ASSERT_LR20XX_RC( lr20xx_system_set_tcxo_mode(NULL, LR20XX_TCXO_SUPPLY, LR20XX_TCXO_STARTUP_TICKS) );
#endif

	/* Configure low frequency clock source (internal RC 32kHz) */
	ASSERT_LR20XX_RC( lr20xx_system_cfg_lfclk(NULL, LR20XX_SYSTEM_LFCLK_RC) );

#ifdef MODEM_FSK
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_pkt_type(NULL, LR20XX_RADIO_COMMON_PKT_TYPE_FSK) );

	/* Set FSK sync word */
	ASSERT_LR20XX_RC( lr20xx_radio_fsk_set_syncword(NULL, fsk_sync_word, FSK_SYNCWORD_LENGTH_BITS,
	                                                 LR20XX_RADIO_FSK_SYNCWORD_MSBF) );

	/* Initialize default FSK packet params */
	fsk_pkt_params.pbl_length_in_bit = FSK_PREAMBLE_LENGTH_BITS;
	fsk_pkt_params.preamble_detector = LR20XX_RADIO_FSK_PREAMBLE_DETECTOR_16_BITS;
	fsk_pkt_params.long_preamble_enabled = false;
	fsk_pkt_params.address_filtering = LR20XX_RADIO_FSK_ADDRESS_FILTERING_DISABLED;
	fsk_pkt_params.header_mode = LR20XX_RADIO_FSK_HEADER_8BITS;  /* Variable length */
	fsk_pkt_params.payload_length_unit = LR20XX_RADIO_FSK_PAYLOAD_LENGTH_IN_BYTE;
	fsk_pkt_params.payload_length = 255;  /* Max length for variable packets */
	fsk_pkt_params.crc = LR20XX_RADIO_FSK_CRC_2_BYTES;
	fsk_pkt_params.whitening = LR20XX_RADIO_FSK_WHITENING_ON;

	/* Set default FSK modulation params */
	fsk_mod_params.br = FSK_DEFAULT_BITRATE;
	fsk_mod_params.pulse_shape = LR20XX_RADIO_FSK_PULSE_SHAPE_GAUSSIAN_BT_1_0;
	fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_119_000_HZ;  /* ~117 kHz */
	fsk_mod_params.fdev_in_hz = FSK_DEFAULT_FDEV;

	/* Configure FSK whitening (LoRaWAN compatible) */
	ASSERT_LR20XX_RC( lr20xx_radio_fsk_set_whitening_params(NULL,
	                   LR20XX_RADIO_FSK_WHITENING_COMPATIBILITY_SX126X_LR11XX, 0x01FF) );

	/* Configure FSK CRC (CCITT) */
	ASSERT_LR20XX_RC( lr20xx_radio_fsk_set_crc_params(NULL, 0x1021, 0xFFFF) );
#else /* MODEM_LORA */
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_pkt_type(NULL, LR20XX_RADIO_COMMON_PKT_TYPE_LORA) );

	/* Set LoRa sync word */
	ASSERT_LR20XX_RC( lr20xx_radio_lora_set_syncword(NULL, LR20XX_LORA_SYNCWORD) );

	/* Initialize default LoRa packet params */
	lora_pkt_params.preamble_len_in_symb = 8;
	lora_pkt_params.pkt_mode = LR20XX_RADIO_LORA_PKT_EXPLICIT;
	lora_pkt_params.pld_len_in_bytes = 0;
	lora_pkt_params.crc = LR20XX_RADIO_LORA_CRC_ENABLED;
	lora_pkt_params.iq = LR20XX_RADIO_LORA_IQ_STANDARD;
#endif /* MODEM_FSK */

	/* Configure PA for LF path (sub-GHz) */
	{
		lr20xx_radio_common_pa_cfg_t pa_cfg = {
			.pa_sel          = LR20XX_RADIO_COMMON_PA_SEL_LF,
			.pa_lf_mode      = LR20XX_RADIO_COMMON_PA_LF_MODE_FSM,
			.pa_lf_duty_cycle = 6,
			.pa_lf_slices     = 7,
			.pa_hf_duty_cycle = 16,  // unused for LF, but set to default
		};
		ASSERT_LR20XX_RC( lr20xx_radio_common_set_pa_cfg(NULL, &pa_cfg) );
	}

	/* Configure RX path for LF with boost mode */
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_rx_path(NULL, LR20XX_RADIO_COMMON_RX_PATH_LF,
	                                                   LR20XX_RADIO_COMMON_RX_PATH_BOOST_MODE_7) );

	/* Set fallback mode after TX/RX to standby RC */
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_rx_tx_fallback_mode(NULL, LR20XX_RADIO_FALLBACK_STDBY_RC) );

	/* Configure all DIO pins explicitly
	 * Options for dio_function:
	 *   LR20XX_SYSTEM_DIO_FUNC_NONE       - Not used
	 *   LR20XX_SYSTEM_DIO_FUNC_IRQ        - Interrupt output
	 *   LR20XX_SYSTEM_DIO_FUNC_RF_SWITCH  - RF switch control
	 *   LR20XX_SYSTEM_DIO_FUNC_GPIO_LOW   - GPIO output low
	 *   LR20XX_SYSTEM_DIO_FUNC_GPIO_HIGH  - GPIO output high
	 *   LR20XX_SYSTEM_DIO_FUNC_HF_CLK_OUT - HF clock output (DIO7-11 only)
	 *   LR20XX_SYSTEM_DIO_FUNC_LF_CLK_OUT - LF clock output (DIO7-11 only)
	 *   LR20XX_SYSTEM_DIO_FUNC_TX_TRIGGER - TX trigger input
	 *   LR20XX_SYSTEM_DIO_FUNC_RX_TRIGGER - RX trigger input
	 */
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_5,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_6,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_7,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_8,
	                                                  LR20XX_SYSTEM_DIO_FUNC_IRQ,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_9,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_10,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );
	ASSERT_LR20XX_RC( lr20xx_system_set_dio_function(NULL, LR20XX_SYSTEM_DIO_11,
	                                                  LR20XX_SYSTEM_DIO_FUNC_NONE,
	                                                  LR20XX_SYSTEM_DIO_DRIVE_NONE) );

	/* Clear any pending IRQs and configure IRQ mask for DIO8 */
	ASSERT_LR20XX_RC( lr20xx_system_clear_irq_status(NULL, LR20XX_SYSTEM_IRQ_ALL_MASK) );

	/* Enable TX done, RX done, timeout, error, and FIFO TX/RX interrupts on DIO8 */
	{
		lr20xx_system_irq_mask_t irq_mask = LR20XX_SYSTEM_IRQ_TX_DONE |
		                                    LR20XX_SYSTEM_IRQ_RX_DONE |
		                                    LR20XX_SYSTEM_IRQ_TIMEOUT |
		                                    LR20XX_SYSTEM_IRQ_ERROR |
		                                    LR20XX_SYSTEM_IRQ_FIFO_TX |
		                                    LR20XX_SYSTEM_IRQ_FIFO_RX;
		ASSERT_LR20XX_RC( lr20xx_system_set_dio_irq_cfg(NULL, LR20XX_SYSTEM_DIO_8, irq_mask) );
	}

	{
		lr20xx_system_version_t version;
		ASSERT_LR20XX_RC(lr20xx_system_get_version(NULL, &version));
		printf("Z LR20xx v%u.%u\r\n", version.major, version.minor);
	}

	/* Chip configured and callbacks installed: unmask DIO8, start servicing */
	lr20xx_board_irq_start();
}

static void Standby_lr20xx()
{
	LR20xx_setStandby(LR20XX_SYSTEM_STANDBY_MODE_RC);
}

#ifdef MODEM_FSK
/* FSK modem configuration
 * For FSK, bwKHz is interpreted as bitrate in kbps, sf is ignored, cr is ignored */
static void FSKModemConfig_lr20xx(unsigned bitrate_kbps, uint8_t unused1, uint8_t unused2)
{
	(void)unused1;
	(void)unused2;

	fsk_mod_params.br = bitrate_kbps * 1000;  /* Convert kbps to bps */
	/* Frequency deviation is typically bitrate/2 for optimal modulation index */
	fsk_mod_params.fdev_in_hz = (bitrate_kbps * 1000) / 2;

	/* Set RX bandwidth: select smallest BW >= (2*fdev + bitrate)
	 * Semtech rule: (2 * FDEV + BITRATE) < BW */
	uint32_t min_bw = 2 * fsk_mod_params.fdev_in_hz + fsk_mod_params.br;
	uint32_t selected_bw_khz;
	if (min_bw <= 14000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_14_000_HZ;
		selected_bw_khz = 14;
	} else if (min_bw <= 29000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_29_000_HZ;
		selected_bw_khz = 29;
	} else if (min_bw <= 59000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_59_000_HZ;
		selected_bw_khz = 59;
	} else if (min_bw <= 111000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_111_000_HZ;
		selected_bw_khz = 111;
	} else if (min_bw <= 178000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_178_000_HZ;
		selected_bw_khz = 178;
	} else if (min_bw <= 238000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_238_000_HZ;
		selected_bw_khz = 238;
	} else if (min_bw <= 370000) {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_370_000_HZ;
		selected_bw_khz = 370;
	} else {
		fsk_mod_params.bw = LR20XX_RADIO_FSK_COMMON_RX_BW_476_000_HZ;
		selected_bw_khz = 476;
	}

	printf("FSK config: bitrate=%u kbps, fdev=%u kHz (beta=1.0), RX_BW=%u kHz (min=%u)\r\n",
	       fsk_mod_params.br / 1000,
	       fsk_mod_params.fdev_in_hz / 1000,
	       selected_bw_khz,
	       min_bw / 1000);

	ASSERT_LR20XX_RC( lr20xx_radio_fsk_set_modulation_params(NULL, &fsk_mod_params) );
}
#else /* MODEM_LORA */
// from start_radio() at radio.c:
// 	* bwKhz is LORA_BW_KHZ
// 	* sf is sf_at_500KHz
// 	* cr is passed 1
static void LoRaModemConfig_lr20xx(unsigned bwKHz, uint8_t sf, uint8_t cr)
{
	lora_mod_params.cr = cr;  // 1 is LR20XX_RADIO_LORA_CR_4_5
	lora_mod_params.sf = sf;  // LR20XX_RADIO_LORA_SF5 is 5, LR20XX_RADIO_LORA_SF12 is 12

	/* Map requested kHz to nearest LR20xx bandwidth */
	if (bwKHz >= 1000) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_1000;
	} else if (bwKHz >= 812) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_812;
	} else if (bwKHz >= 500) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_500;
	} else if (bwKHz >= 406) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_406;
	} else if (bwKHz >= 250) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_250;
	} else if (bwKHz >= 203) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_203;
	} else if (bwKHz >= 125) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_125;
	} else if (bwKHz >= 101) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_101;
	} else if (bwKHz >= 83) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_83;
	} else if (bwKHz >= 62) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_62;
	} else if (bwKHz >= 41) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_41;
	} else if (bwKHz >= 31) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_31;
	} else if (bwKHz >= 20) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_20;
	} else if (bwKHz >= 15) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_15;
	} else if (bwKHz >= 10) {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_10;
	} else {
		lora_mod_params.bw = LR20XX_RADIO_LORA_BW_7;
	}

	lora_mod_params.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(lora_mod_params.sf, lora_mod_params.bw);

	ASSERT_LR20XX_RC( lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params) );
}
#endif /* MODEM_FSK */

/* Calibration delta threshold in Hz (50 MHz) */
#define LR20XX_CALIBRATION_DELTA_HZ    50000000

static uint32_t last_calibrated_freq_hz = 0;
static uint32_t current_rf_freq_hz = 0;

void SetChannel_lr20xx(unsigned hz)
{
	current_rf_freq_hz = hz;
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_rf_freq(NULL, hz) );

	/* Calibrate front end if frequency changed significantly */
	uint32_t freq_diff;
	if (hz > last_calibrated_freq_hz)
		freq_diff = hz - last_calibrated_freq_hz;
	else
		freq_diff = last_calibrated_freq_hz - hz;

	if (freq_diff >= LR20XX_CALIBRATION_DELTA_HZ || last_calibrated_freq_hz == 0) {
		lr20xx_radio_common_front_end_calibration_value_t calibration = {
			.frequency_in_hertz = hz,
			.rx_path = LR20XX_RADIO_COMMON_RX_PATH_LF,
		};
		ASSERT_LR20XX_RC( lr20xx_radio_common_calibrate_front_end_helper(NULL, &calibration, 1) );
		last_calibrated_freq_hz = hz;
	}
}

/* Payload length last written to the chip's packet parameters (0 = unknown) */
static uint8_t last_pkt_params_len;

static void Rx_lr20xx(unsigned timeout_us)
{
	uint32_t timeout_rtc;

#ifndef MODEM_FSK
	/* In explicit-header RX this field caps the incoming packet length.
	 * A short TX tail leaves its length in the shared packet parameters. */
	if (lora_pkt_params.pkt_mode == LR20XX_RADIO_LORA_PKT_EXPLICIT &&
	    last_pkt_params_len != UINT8_MAX) {
		lora_pkt_params.pld_len_in_bytes = UINT8_MAX;
		lr20xx_status_t packet_status_rc =
			lr20xx_radio_lora_set_packet_params(NULL, &lora_pkt_params);
		ASSERT_LR20XX_RC(packet_status_rc);
		if (packet_status_rc == LR20XX_STATUS_OK) {
			last_pkt_params_len = UINT8_MAX;
		}
	}
#endif

	if (timeout_us == 0) {
		/* Continuous RX mode */
		timeout_rtc = 0xFFFFFF;
	} else {
		/* Convert microseconds to RTC ticks (32.768 kHz = 30.52µs per tick) */
		timeout_rtc = (uint32_t)(((uint64_t)timeout_us * 32768) / 1000000);
		if (timeout_rtc > 0xFFFFFE) {
			timeout_rtc = 0xFFFFFE;  /* Max timeout ~511 seconds */
		}
	}

	LR20xx_chipMode = LR20XX_SYSTEM_CHIP_MODE_RX;
	ASSERT_LR20XX_RC( lr20xx_radio_common_set_rx_with_timeout_in_rtc_step(NULL, timeout_rtc) );
}

static void set_tx_dbm_lr20xx(int8_t dbm)
{
	/* For LR20XX_RADIO_COMMON_PA_SEL_LF: power range is -9.5dBm to +22dBm
	 * power_half_dbm = dbm * 2 (since power is in 0.5dBm steps)
	 * Clamp to valid range: 0xED (-9.5dBm) to 0x2C (+22dBm) */
	int8_t power_half_dbm = dbm * 2;
	if (power_half_dbm > 44)      // +22dBm max
		power_half_dbm = 44;
	if (power_half_dbm < -19)     // -9.5dBm min
		power_half_dbm = -19;

	ASSERT_LR20XX_RC( lr20xx_radio_common_set_tx_params(NULL, power_half_dbm, LR20XX_RADIO_COMMON_RAMP_48_US) );
}

#ifdef CONFIG_APP_ADR
static const struct {
    uint8_t row, mode, duty, slices;
    int8_t power;
} bench_pa[] = {
    { 0, 0, 6, 7, CONFIG_APP_TX_DBM * 2 },
    { 1, 0, 0, 0, -18 },
    { 3, 3, 7, 7, -30 },
    { 5, 1, 0, 0, -30 },
    { 6, 0, 0, 0, -30 },
    { 7, 3, 0, 2, -30 },
    { 8, 3, 0, 0, -18 },
    { 9, 3, 0, 0,  44 },
};

unsigned radio_bench_next_row(unsigned row)
{
    for (unsigned i = 1; i < sizeof(bench_pa) / sizeof(bench_pa[0]); i++) {
        if (bench_pa[i].row > row) {
            return bench_pa[i].row;
        }
    }
    return 0;
}

/* Called in standby with the radio lock held. Restore the previous row after
 * a partial command failure so the PA and power fields stay paired. */
bool radio_bench_set_row(unsigned row)
{
    static unsigned current;

    for (unsigned i = 0; i < sizeof(bench_pa) / sizeof(bench_pa[0]); i++) {
        if (bench_pa[i].row != row) {
            continue;
        }
        unsigned index = i;

        for (unsigned attempt = 0; attempt < 2; attempt++) {
            lr20xx_radio_common_pa_cfg_t cfg = {
                .pa_sel = LR20XX_RADIO_COMMON_PA_SEL_LF,
                .pa_lf_mode = bench_pa[index].mode,
                .pa_lf_duty_cycle = bench_pa[index].duty,
                .pa_lf_slices = bench_pa[index].slices,
                .pa_hf_duty_cycle = 16,
            };
            lr20xx_status_t rc = lr20xx_radio_common_set_pa_cfg(NULL, &cfg);

            if (rc == LR20XX_STATUS_OK) {
                rc = lr20xx_radio_common_set_tx_params(
                    NULL, bench_pa[index].power, index ? LR20XX_RADIO_COMMON_RAMP_32_US :
                                                       LR20XX_RADIO_COMMON_RAMP_48_US);
            }
            if (rc == LR20XX_STATUS_OK) {
                current = index;
                return attempt == 0;
            }
            index = current;
        }
        break;
    }
    return false;
}
#endif

int Send_lr20xx(uint8_t size/*, timestamp_t maxListenTime, timestamp_t channelFreeTime, int rssiThresh*/)
{
	last_pkt_params_len = 0;

#ifdef MODEM_FSK
	/* Update payload length in stored packet params */
	fsk_pkt_params.payload_length = size;

	if (lr20xx_radio_fsk_set_packet_params( NULL, &fsk_pkt_params ) != LR20XX_STATUS_OK)
		return -1;
#else
	/* Update payload length in stored packet params */
	lora_pkt_params.pld_len_in_bytes = size;

	if (lr20xx_radio_lora_set_packet_params( NULL, &lora_pkt_params ) != LR20XX_STATUS_OK)
		return -1;
#endif
	lr20xx_radio_fifo_clear_tx( NULL );
	if (lr20xx_radio_fifo_write_tx( NULL, LR20xx_tx_buf, size) != LR20XX_STATUS_OK)
		return -1;
	if (lr20xx_radio_common_set_tx(NULL, 0) != LR20XX_STATUS_OK)
		return -1;

	streaming_tx_active = 0;
	LR20xx_chipMode = LR20XX_SYSTEM_CHIP_MODE_TX;
	return 0;
}

/* Streaming TX: start transmitting with initial_bytes, remaining sent via FIFO interrupt.
 * For multi-packet mode, total_size spans several packets of lora_payload_length
 * bytes, restarted from Radio_txDoneBottom().  A total_size below
 * lora_payload_length is the tail of a transmission and goes out as one short
 * packet; the explicit header carries its length, and receivers end the
 * stream on a packet shorter than lora_payload_length. */
int Send_lr20xx_streaming(uint16_t total_size, uint16_t initial_bytes)
{
	extern uint8_t lora_payload_length;

	tx_pkt_len = (total_size < lora_payload_length) ? (uint8_t)total_size : lora_payload_length;

	/* Only send packet params if payload length changed (saves ~30us per frame) */
	if (tx_pkt_len != last_pkt_params_len) {
#ifdef MODEM_FSK
		fsk_pkt_params.payload_length = tx_pkt_len;
		if (lr20xx_radio_fsk_set_packet_params( NULL, &fsk_pkt_params ) != LR20XX_STATUS_OK)
			return -1;
#else
		lora_pkt_params.pld_len_in_bytes = tx_pkt_len;
		if (lr20xx_radio_lora_set_packet_params( NULL, &lora_pkt_params ) != LR20XX_STATUS_OK)
			return -1;
#endif
		last_pkt_params_len = tx_pkt_len;
	}
	lr20xx_radio_fifo_clear_tx( NULL );

	/* Write initial bytes to FIFO (up to one packet worth) */
	uint16_t first_write = initial_bytes;
	if (first_write > tx_pkt_len)
		first_write = tx_pkt_len;
	if (lr20xx_radio_fifo_write_tx( NULL, LR20xx_tx_buf, first_write) != LR20XX_STATUS_OK)
		return -1;

	/* Set up streaming state */
	tx_fifo_idx = first_write;
	tx_total_size = total_size;
	tx_bytes_sent = 0;  /* No bytes transmitted yet */
	streaming_tx_active = 1;

	if (lr20xx_radio_common_set_tx(NULL, 0) != LR20XX_STATUS_OK)
		return -1;

	LR20xx_chipMode = LR20XX_SYSTEM_CHIP_MODE_TX;
	return 0;
}

/* Called from the FIFO TX callback, from Tx done (next packet of a frame) and
 * when a new frame has been produced, to send more data.  Radio lock held. */
uint16_t Send_lr20xx_fifo_continue(void)
{
	uint16_t available;
	uint16_t to_send;
	uint16_t current_pkt_end;

	/* Only send if in valid streaming state */
	if (stream_state != STREAM_TX_ACTIVE && stream_state != STREAM_WAIT_TX)
		return 0;

	if (!streaming_tx_active)
		return 0;

	/* Calculate how much data is available (produced but not yet sent to FIFO) */
	uint16_t produced = tx_buf_produced;
	if (produced > tx_total_size)
		produced = tx_total_size;

	if (produced <= tx_fifo_idx)
		return 0;  /* No new data available yet */

	available = produced - tx_fifo_idx;

	/* In multi-packet mode, limit writes to current packet boundary.
	 * tx_bytes_sent = bytes already transmitted by completed packets.
	 * Current packet's data range: tx_bytes_sent to tx_bytes_sent + tx_pkt_len.
	 * Don't write beyond this during mid-TX FIFO fills.  One packet never
	 * exceeds 255 bytes and the FIFO is cleared before each packet, so the
	 * 256-byte FIFO cannot overflow here. */
	current_pkt_end = tx_bytes_sent + tx_pkt_len;
	if (tx_fifo_idx >= current_pkt_end)
		return 0;  /* Current packet already fully loaded */

	/* Limit to_send to current packet boundary */
	uint16_t room_in_pkt = current_pkt_end - tx_fifo_idx;
	to_send = (available > room_in_pkt) ? room_in_pkt : available;

	if (to_send == 0)
		return 0;

	if (lr20xx_radio_fifo_write_tx(NULL, &LR20xx_tx_buf[tx_fifo_idx], to_send) != LR20XX_STATUS_OK)
		return 0;

	tx_fifo_idx += to_send;
	return to_send;
}

static bool service_lr20xx()
{
    return LR20xx_service();
}

#ifdef MODEM_FSK
/* FSK packet configuration
 * Parameters map from LoRa conventions:
 * - preambleLen: preamble length in bits (FSK uses bits, not symbols)
 * - fixLen: true = fixed length, false = variable length with header
 * - crcOn: true = CRC enabled
 * - invIQ: ignored for FSK (no IQ inversion) */
static void FSKPacketConfig_lr20xx(unsigned preambleLen, bool fixLen, bool crcOn, bool invIQ)
{
	(void)invIQ;  /* FSK doesn't have IQ inversion */

	fsk_pkt_params.pbl_length_in_bit = preambleLen;
	fsk_pkt_params.header_mode = fixLen ? LR20XX_RADIO_FSK_HEADER_IMPLICIT : LR20XX_RADIO_FSK_HEADER_8BITS;
	fsk_pkt_params.crc = crcOn ? LR20XX_RADIO_FSK_CRC_2_BYTES : LR20XX_RADIO_FSK_CRC_OFF;
	/* payload_length will be set by Send_lr20xx() */
	last_pkt_params_len = 0;

	ASSERT_LR20XX_RC( lr20xx_radio_fsk_set_packet_params(NULL, &fsk_pkt_params) );
}
#else
static void LoRaPacketConfig_lr20xx(unsigned preambleLen, bool fixLen, bool crcOn, bool invIQ)
{
	lora_pkt_params.preamble_len_in_symb = preambleLen;
	lora_pkt_params.pkt_mode = fixLen ? LR20XX_RADIO_LORA_PKT_IMPLICIT : LR20XX_RADIO_LORA_PKT_EXPLICIT;
	lora_pkt_params.crc = crcOn ? LR20XX_RADIO_LORA_CRC_ENABLED : LR20XX_RADIO_LORA_CRC_DISABLED;
	lora_pkt_params.iq = invIQ ? LR20XX_RADIO_LORA_IQ_INVERTED : LR20XX_RADIO_LORA_IQ_STANDARD;
	/* pld_len_in_bytes will be set by Send_lr20xx() */
	last_pkt_params_len = 0;

	ASSERT_LR20XX_RC( lr20xx_radio_lora_set_packet_params(NULL, &lora_pkt_params) );
}
#endif

static void printOpMode_lr20xx()
{
	/* Use cached status from HAL layer instead of SPI call */
	switch (stat.bits.chip_mode) {
		case LR20XX_SYSTEM_CHIP_MODE_SLEEP: printf("SLEEP "); break;
		case LR20XX_SYSTEM_CHIP_MODE_STBY_RC: printf("STBY_RC "); break;
		case LR20XX_SYSTEM_CHIP_MODE_STBY_XOSC: printf("STBY_XOSC "); break;
		case LR20XX_SYSTEM_CHIP_MODE_FS: printf("FS "); break;
		case LR20XX_SYSTEM_CHIP_MODE_RX: printf("RX "); break;
		case LR20XX_SYSTEM_CHIP_MODE_TX: printf("TX "); break;
		default: printf("?%d? ", stat.bits.chip_mode); break;
	}
}

#ifdef MODEM_FSK
/* FSK: bitrate-based controls - BW/SF concepts don't apply */
#define FSK_MIN_BITRATE_KBPS    1
#define FSK_MAX_BITRATE_KBPS    500

static bool is_bw_at_lowest(void)
{
	/* For FSK, "lowest BW" maps to lowest bitrate */
	return (fsk_mod_params.br / 1000) <= FSK_MIN_BITRATE_KBPS;
}

static bool is_bw_at_highest(void)
{
	/* For FSK, "highest BW" maps to highest bitrate */
	return (fsk_mod_params.br / 1000) >= FSK_MAX_BITRATE_KBPS;
}

void step_bw_lr20xx(bool up)
{
	/* For FSK, adjust bitrate instead of bandwidth */
	uint32_t br_kbps = fsk_mod_params.br / 1000;

	if (up) {
		if (br_kbps < 10) br_kbps += 1;
		else if (br_kbps < 50) br_kbps += 5;
		else if (br_kbps < 100) br_kbps += 10;
		else br_kbps += 50;
		if (br_kbps > FSK_MAX_BITRATE_KBPS) br_kbps = FSK_MAX_BITRATE_KBPS;
	} else {
		if (br_kbps <= 10) br_kbps -= 1;
		else if (br_kbps <= 50) br_kbps -= 5;
		else if (br_kbps <= 100) br_kbps -= 10;
		else br_kbps -= 50;
		if (br_kbps < FSK_MIN_BITRATE_KBPS) br_kbps = FSK_MIN_BITRATE_KBPS;
	}

	/* Reconfigure FSK with new bitrate */
	FSKModemConfig_lr20xx(br_kbps, 0, 0);
}

uint16_t get_bw_khz_lr20xx(void)
{
	/* For FSK, return bitrate in kbps as a rough "bandwidth" indicator */
	return fsk_mod_params.br / 1000;
}

uint8_t get_sf_lr20xx(void)
{
	/* FSK doesn't have SF - return 0 to indicate FSK mode */
	return 0;
}

#else /* MODEM_LORA */
/* Bandwidth values in order from lowest to highest, with kHz values */
static const struct {
	lr20xx_radio_lora_bw_t bw;
	uint16_t khz;
} bw_table[] = {
	{ LR20XX_RADIO_LORA_BW_7,    8 },    /* 7.81 kHz */
	{ LR20XX_RADIO_LORA_BW_10,   10 },   /* 10.42 kHz */
	{ LR20XX_RADIO_LORA_BW_15,   16 },   /* 15.63 kHz */
	{ LR20XX_RADIO_LORA_BW_20,   21 },   /* 20.83 kHz */
	{ LR20XX_RADIO_LORA_BW_31,   31 },   /* 31.25 kHz */
	{ LR20XX_RADIO_LORA_BW_41,   42 },   /* 41.67 kHz */
	{ LR20XX_RADIO_LORA_BW_62,   63 },   /* 62.50 kHz */
	{ LR20XX_RADIO_LORA_BW_83,   83 },   /* 83.34 kHz */
	{ LR20XX_RADIO_LORA_BW_101,  102 },  /* 101.56 kHz */
	{ LR20XX_RADIO_LORA_BW_125,  125 },  /* 125 kHz */
	{ LR20XX_RADIO_LORA_BW_203,  203 },  /* 203 kHz */
	{ LR20XX_RADIO_LORA_BW_250,  250 },  /* 250 kHz */
	{ LR20XX_RADIO_LORA_BW_406,  406 },  /* 406 kHz */
	{ LR20XX_RADIO_LORA_BW_500,  500 },  /* 500 kHz */
	{ LR20XX_RADIO_LORA_BW_812,  812 },  /* 812 kHz */
	{ LR20XX_RADIO_LORA_BW_1000, 1000 }, /* 1000 kHz */
};
#define BW_TABLE_SIZE (sizeof(bw_table) / sizeof(bw_table[0]))

static bool is_bw_at_lowest(void)
{
	return lora_mod_params.bw == LR20XX_RADIO_LORA_BW_7;
}

static bool is_bw_at_highest(void)
{
	return lora_mod_params.bw == LR20XX_RADIO_LORA_BW_1000;
}

void step_bw_lr20xx(bool up)
{
	unsigned i;

	/* Find current position in table */
	for (i = 0; i < BW_TABLE_SIZE; i++) {
		if (bw_table[i].bw == lora_mod_params.bw)
			break;
	}

	if (i >= BW_TABLE_SIZE)
		return;  /* current bw not found */

	if (up) {
		if (i < BW_TABLE_SIZE - 1)
			i++;
	} else {
		if (i > 0)
			i--;
	}

	lora_mod_params.bw = bw_table[i].bw;
	lora_mod_params.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(lora_mod_params.sf, lora_mod_params.bw);
	ASSERT_LR20XX_RC( lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params) );
}

uint16_t get_bw_khz_lr20xx(void)
{
	for (unsigned i = 0; i < BW_TABLE_SIZE; i++) {
		if (bw_table[i].bw == lora_mod_params.bw)
			return bw_table[i].khz;
	}
	return 0;
}

uint8_t get_sf_lr20xx(void)
{
	return lora_mod_params.sf;
}
#endif /* MODEM_FSK */

uint32_t get_freq_hz_lr20xx(void)
{
	return current_rf_freq_hz;
}

uint8_t get_chip_mode_lr20xx(void)
{
	/* Use cached status from HAL layer instead of SPI call.
	 * The stat is updated after every SPI command, so it reflects
	 * the chip mode after the most recent radio operation. */
	return stat.bits.chip_mode;
}

#ifdef MODEM_FSK
/* FSK doesn't have SF concept - these are stubs */
static bool is_sf_at_slowest(void)
{
	/* For FSK, "slowest" is already handled by is_bw_at_lowest (bitrate) */
	return is_bw_at_lowest();
}

static bool is_sf_at_fastest(void)
{
	/* For FSK, "fastest" is already handled by is_bw_at_highest (bitrate) */
	return is_bw_at_highest();
}

void step_sf_lr20xx(bool up)
{
	/* For FSK, SF stepping is same as BW stepping (bitrate) */
	step_bw_lr20xx(up);
}
#else /* MODEM_LORA */
static bool is_sf_at_slowest(void)
{
	return lora_mod_params.sf == LR20XX_RADIO_LORA_SF12;
}

static bool is_sf_at_fastest(void)
{
	return lora_mod_params.sf == LR20XX_RADIO_LORA_SF5;
}

void step_sf_lr20xx(bool up)
{
	if (up) {
		/* Higher SF = slower, more range */
		if (lora_mod_params.sf < LR20XX_RADIO_LORA_SF12)
			lora_mod_params.sf++;
	} else {
		/* Lower SF = faster */
		if (lora_mod_params.sf > LR20XX_RADIO_LORA_SF5)
			lora_mod_params.sf--;
	}

	lora_mod_params.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(lora_mod_params.sf, lora_mod_params.bw);
	ASSERT_LR20XX_RC( lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params) );
}
#endif /* MODEM_FSK */

static void PostConfigReadBack()
{
	/* do nothing here, or save initial values */
}

#ifdef MODEM_FSK
/* FSK timing analysis using precise TOA calculation */
void print_streaming_timing_analysis(void)
{
    extern uint16_t _bytes_per_frame;
    extern uint8_t lora_payload_length;
    extern uint8_t frames_per_sec;

    uint8_t opus_frame_period_ms = 1000 / frames_per_sec;
    uint32_t bitrate_bps = fsk_mod_params.br;
    uint32_t fdev_hz = fsk_mod_params.fdev_in_hz;

    /* Use driver function for precise TOA calculation */
    lr20xx_radio_fsk_pkt_params_t pkt = fsk_pkt_params;
    pkt.payload_length = lora_payload_length;
    uint32_t pkt_toa_ms = lr20xx_radio_fsk_get_time_on_air_in_ms(&pkt, &fsk_mod_params,
                                                                  FSK_SYNCWORD_LENGTH_BITS);

    /* Check for multi-packet mode */
    uint8_t multi_packet_mode = (_bytes_per_frame > lora_payload_length);
    uint8_t frames_per_packet = multi_packet_mode ? 0 : lora_payload_length / _bytes_per_frame;
    uint8_t packets_per_frame = multi_packet_mode ?
        ((_bytes_per_frame + lora_payload_length - 1) / lora_payload_length) : 1;

    /* Calculate production time and margin */
    uint32_t opus_production_ms = multi_packet_mode ?
        opus_frame_period_ms :
        (frames_per_packet * opus_frame_period_ms);
    uint32_t total_tx_ms = packets_per_frame * pkt_toa_ms;
    int32_t margin_ms = (int32_t)opus_production_ms - (int32_t)total_tx_ms;

    printf("\r\n========== FSK Streaming Timing Analysis ==========\r\n");
    printf("FSK bitrate: %u kbps, fdev: %u kHz (beta=1.0)\r\n",
           bitrate_bps / 1000, fdev_hz / 1000);
    printf("Opus: %u bytes/frame @ %u fps (%u ms period)\r\n",
           _bytes_per_frame, frames_per_sec, opus_frame_period_ms);
    printf("Packet: %u bytes payload\r\n", lora_payload_length);
    printf("Packet TOA: %u ms (precise)\r\n", pkt_toa_ms);

    if (multi_packet_mode) {
        printf("Mode: MULTI-PACKET (%u packets per Opus frame)\r\n", packets_per_frame);
        printf("Total TX time: %u ms, margin: %d ms\r\n", total_tx_ms, margin_ms);
    } else {
        printf("Mode: %u Opus frames per packet\r\n", frames_per_packet);
        printf("Production time: %u ms, TX time: %u ms, margin: %d ms\r\n",
               opus_production_ms, total_tx_ms, margin_ms);
    }

    if (margin_ms < 0) {
        printf("WARNING: Negative margin! TX slower than Opus production.\r\n");
        printf("  -> Increase FSK bitrate or reduce Opus bitrate\r\n");
    } else if (margin_ms < 5) {
        printf("Note: Tight margin, may need tuning for reliability\r\n");
    }
    printf("===================================================\r\n\r\n");
}
#else /* MODEM_LORA */
void print_streaming_timing_analysis(void)
{
    extern uint16_t _bytes_per_frame;
    extern uint8_t lora_payload_length;
    extern uint8_t frames_per_sec;

    lr20xx_radio_lora_pkt_params_t pkt = lora_pkt_params;
    lr20xx_radio_lora_mod_params_t mod_test;
    uint32_t pkt_toa_ms;
    uint8_t frames_per_packet;
    uint8_t packets_per_frame;
    uint32_t opus_production_time;
    uint32_t total_tx_time;
    uint8_t opus_frame_period_ms = 1000 / frames_per_sec;
    uint8_t max_sf;
    uint8_t multi_packet_mode;

    printf("\r\n=== Streaming Timing Analysis ===\r\n");
    printf("SF:%u BW:%ukHz frame_size:%u bytes\r\n",
           lora_mod_params.sf, get_bw_khz_lr20xx(), _bytes_per_frame);
    printf("Opus frame period: %u ms\r\n", opus_frame_period_ms);

    /* Calculate packet timing */
    pkt.pld_len_in_bytes = lora_payload_length;
    pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);

    /* Check if multi-packet-per-frame mode (64K, 96K) */
    multi_packet_mode = (_bytes_per_frame > lora_payload_length);

    if (multi_packet_mode) {
        /* Multi-packet per frame: need multiple packets to send one Opus frame */
        packets_per_frame = (_bytes_per_frame + lora_payload_length - 1) / lora_payload_length;
        frames_per_packet = 0;
        total_tx_time = packets_per_frame * pkt_toa_ms;
        opus_production_time = opus_frame_period_ms;

        printf("Frame: %u bytes = %u packets (multi-packet mode)\r\n",
               _bytes_per_frame, packets_per_frame);
        printf("Packet time-on-air: %u ms\r\n", pkt_toa_ms);
        printf("Total TX time per frame: %u ms (%u packets)\r\n", total_tx_time, packets_per_frame);
        printf("Opus production time: %u ms\r\n", opus_frame_period_ms);

        if (total_tx_time <= opus_production_time) {
            printf("OK: TX keeps up (margin: %u ms)\r\n",
                   opus_production_time - total_tx_time);
        } else {
            printf("WARNING: TX slower than encoding (deficit: %u ms)\r\n",
                   total_tx_time - opus_production_time);
        }
    } else {
        /* Normal mode: multiple frames per packet */
        frames_per_packet = lora_payload_length / _bytes_per_frame;
        packets_per_frame = 1;
        opus_production_time = frames_per_packet * opus_frame_period_ms;
        total_tx_time = pkt_toa_ms;

        printf("Packet: %u bytes = %u frames\r\n", lora_payload_length, frames_per_packet);
        printf("Packet time-on-air: %u ms\r\n", pkt_toa_ms);
        printf("Opus production time for packet: %u ms\r\n", opus_production_time);

        if (pkt_toa_ms <= opus_production_time) {
            printf("OK: Encoder keeps up (margin: %u ms)\r\n",
                   opus_production_time - pkt_toa_ms);
        } else {
            printf("WARNING: packet_toa > production_time - buffer will drain!\r\n");
        }
    }

    /* Calculate maximum usable SF */
    printf("\r\n--- SF Feasibility Analysis ---\r\n");
    mod_test = lora_mod_params;
    max_sf = lora_mod_params.sf;

    for (uint8_t sf = 5; sf <= 12; sf++) {
        uint32_t test_toa;
        uint32_t test_total_tx;
        mod_test.sf = sf;
        mod_test.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(sf, mod_test.bw);
        test_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod_test);

        if (multi_packet_mode) {
            /* Compare total TX time for all packets vs frame period */
            test_total_tx = packets_per_frame * test_toa;
            if (test_total_tx <= opus_frame_period_ms) {
                printf("SF%u: %u ms x %u = %u ms - OK (margin %u ms)\r\n",
                       sf, test_toa, packets_per_frame, test_total_tx,
                       opus_frame_period_ms - test_total_tx);
                max_sf = sf;
            } else {
                printf("SF%u: %u ms x %u = %u ms - TOO SLOW (exceeds by %u ms)\r\n",
                       sf, test_toa, packets_per_frame, test_total_tx,
                       test_total_tx - opus_frame_period_ms);
            }
        } else {
            /* Normal mode: compare packet TOA vs production time */
            if (test_toa <= opus_production_time) {
                printf("SF%u: %u ms - OK (margin %u ms)\r\n",
                       sf, test_toa, opus_production_time - test_toa);
                max_sf = sf;
            } else {
                printf("SF%u: %u ms - TOO SLOW (exceeds by %u ms)\r\n",
                       sf, test_toa, test_toa - opus_production_time);
            }
        }
    }

    printf("\r\nMaximum usable SF: %u (current: %u)\r\n", max_sf, lora_mod_params.sf);
    if (max_sf > lora_mod_params.sf) {
        printf("*** SF%u could be used for better range! ***\r\n", max_sf);
    }

    /* Calculate optimal packet size for SF12 */
    printf("\r\n--- SF12 Optimal Packet Size ---\r\n");
    mod_test.sf = 12;
    mod_test.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(12, mod_test.bw);

    uint8_t max_bytes_sf12 = 0;
    uint8_t max_frames_sf12 = 0;

    /* Search from largest to smallest to find max packet size for SF12 */
    for (uint8_t num_frames = 255 / _bytes_per_frame; num_frames >= 1; num_frames--) {
        uint8_t test_bytes = num_frames * _bytes_per_frame;
        uint32_t test_production = num_frames * opus_frame_period_ms;
        uint32_t test_toa;

        pkt.pld_len_in_bytes = test_bytes;
        test_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod_test);

        if (test_toa <= test_production) {
            max_bytes_sf12 = test_bytes;
            max_frames_sf12 = num_frames;
            printf("SF12 max packet: %u bytes (%u frames)\r\n", max_bytes_sf12, max_frames_sf12);
            printf("  TOA: %u ms, production: %u ms, margin: %u ms\r\n",
                   test_toa, test_production, test_production - test_toa);
            break;
        }
    }

    if (max_bytes_sf12 == 0) {
        printf("SF12: No viable packet size (even 1 frame is too slow)\r\n");
    } else if (max_bytes_sf12 < lora_payload_length) {
        printf("To use SF12: reduce lora_payload_length from %u to %u\r\n",
               lora_payload_length, max_bytes_sf12);
    }

    printf("=================================\r\n\r\n");
}
#endif /* MODEM_FSK */

/* Adjust SF to optimize for streaming: reduce if margin too small, increase if room available.
 * Returns: 1 if SF was adjusted, 0 if no change needed, -1 if no feasible SF found */
/* Minimum margin (ms) between TOA and production time for reliable streaming.
 * This accounts for timing jitter in test mode frame generation. */
#define MIN_STREAMING_MARGIN_MS  10
#define MAX_SF  12

#ifdef MODEM_FSK
/* FSK doesn't have SF - no adjustment needed */
int adjust_sf_for_streaming(void)
{
    return 0;  /* No change needed for FSK */
}
#else /* MODEM_LORA */
int adjust_sf_for_streaming(void)
{
    extern uint16_t _bytes_per_frame;
    extern uint8_t lora_payload_length;
    extern uint8_t frames_per_sec;

    lr20xx_radio_lora_pkt_params_t pkt = lora_pkt_params;
    lr20xx_radio_lora_mod_params_t test_mod = lora_mod_params;
    uint32_t pkt_toa_ms;
    uint8_t frames_per_packet;
    uint8_t packets_per_frame;
    uint32_t opus_production_time;
    uint32_t total_tx_time;
    uint8_t opus_frame_period_ms = 1000 / frames_per_sec;
    uint8_t original_sf = lora_mod_params.sf;
    int32_t margin;
    uint8_t multi_packet_mode = (_bytes_per_frame > lora_payload_length);

    /* Calculate current timing */
    pkt.pld_len_in_bytes = lora_payload_length;
    pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);

    if (multi_packet_mode) {
        /* Multi-packet mode: need packets_per_frame packets to send one Opus frame */
        packets_per_frame = (_bytes_per_frame + lora_payload_length - 1) / lora_payload_length;
        frames_per_packet = 0;
        total_tx_time = packets_per_frame * pkt_toa_ms;
        opus_production_time = opus_frame_period_ms;
        margin = (int32_t)opus_production_time - (int32_t)total_tx_time;
    } else {
        /* Normal mode: frames_per_packet frames in one packet */
        frames_per_packet = lora_payload_length / _bytes_per_frame;
        packets_per_frame = 1;
        opus_production_time = frames_per_packet * opus_frame_period_ms;
        total_tx_time = pkt_toa_ms;
        margin = (int32_t)opus_production_time - (int32_t)pkt_toa_ms;
    }

    /* Check if current SF is feasible with minimum margin */
    if (margin < MIN_STREAMING_MARGIN_MS) {
        /* SF too high or margin too small - need to reduce until feasible */
        printf("SF%u TOA=%ums margin=%dms (min=%d), reducing SF...\r\n",
               lora_mod_params.sf, pkt_toa_ms, margin, MIN_STREAMING_MARGIN_MS);

        while (lora_mod_params.sf > 5) {
            lora_mod_params.sf--;
            lora_mod_params.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(
                lora_mod_params.sf, lora_mod_params.bw);
            pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);
            if (multi_packet_mode) {
                total_tx_time = packets_per_frame * pkt_toa_ms;
                margin = (int32_t)opus_production_time - (int32_t)total_tx_time;
            } else {
                margin = (int32_t)opus_production_time - (int32_t)pkt_toa_ms;
            }

            if (margin >= MIN_STREAMING_MARGIN_MS) {
                /* Found feasible SF with sufficient margin - apply it */
                ASSERT_LR20XX_RC(lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params));
                printf("Adjusted SF%u->SF%u (TOA=%ums, margin=%dms)\r\n",
                       original_sf, lora_mod_params.sf, pkt_toa_ms, margin);
                return 1;  /* SF was adjusted */
            }
        }

        /* Even SF5 doesn't meet minimum margin - apply it anyway but warn */
        ASSERT_LR20XX_RC(lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params));
        printf("WARNING: SF5 margin=%dms < min=%d\r\n", margin, MIN_STREAMING_MARGIN_MS);
        return -1;  /* No feasible SF found */
    }

    /* Current SF is feasible - try to increase SF for better range if possible */
    while (test_mod.sf < MAX_SF) {
        test_mod.sf++;
        test_mod.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(
            test_mod.sf, test_mod.bw);
        pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &test_mod);
        if (multi_packet_mode) {
            total_tx_time = packets_per_frame * pkt_toa_ms;
            margin = (int32_t)opus_production_time - (int32_t)total_tx_time;
        } else {
            margin = (int32_t)opus_production_time - (int32_t)pkt_toa_ms;
        }

        if (margin < MIN_STREAMING_MARGIN_MS) {
            /* This SF is too slow - use the previous one */
            break;
        }
        /* This higher SF is still feasible - keep it as candidate */
        lora_mod_params.sf = test_mod.sf;
        lora_mod_params.ppm = test_mod.ppm;
    }

    if (lora_mod_params.sf != original_sf) {
        ASSERT_LR20XX_RC(lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params));
        pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);
        if (multi_packet_mode) {
            total_tx_time = packets_per_frame * pkt_toa_ms;
            margin = (int32_t)opus_production_time - (int32_t)total_tx_time;
        } else {
            margin = (int32_t)opus_production_time - (int32_t)pkt_toa_ms;
        }
        printf("Adjusted SF%u->SF%u (TOA=%ums, margin=%dms)\r\n",
               original_sf, lora_mod_params.sf, pkt_toa_ms, margin);
        return 1;  /* SF was adjusted */
    }

    return 0;  /* No change needed */
}
#endif /* MODEM_FSK */

/* Streaming TX configuration - type defined in radio.h */
streaming_config_t streaming_cfg;

/* Calculate streaming TX configuration based on timing analysis */
#ifdef MODEM_FSK
void calculate_streaming_config(void)
{
    extern uint16_t _bytes_per_frame;
    extern uint8_t lora_payload_length;
    extern uint8_t frames_per_sec;
    extern unsigned inter_pkt_timeout;

    uint8_t opus_frame_period_ms = 1000 / frames_per_sec;
    uint8_t multi_packet_mode = (_bytes_per_frame > lora_payload_length);
    uint8_t packets_per_frame;
    uint32_t bitrate_bps = fsk_mod_params.br;
    uint32_t overhead_bits = FSK_PREAMBLE_LENGTH_BITS + FSK_SYNCWORD_LENGTH_BITS + 8 + 16;
    uint32_t pkt_toa_ms = ((lora_payload_length * 8 + overhead_bits) * 1000) / bitrate_bps;

    if (multi_packet_mode) {
        packets_per_frame = (_bytes_per_frame + lora_payload_length - 1) / lora_payload_length;
        streaming_cfg.frames_per_packet = 0;
        streaming_cfg.packets_per_frame = packets_per_frame;
    } else {
        streaming_cfg.frames_per_packet = lora_payload_length / _bytes_per_frame;
        streaming_cfg.packets_per_frame = 1;
        packets_per_frame = 1;
    }

    /* FSK is generally fast enough for streaming */
    streaming_cfg.streaming_feasible = 1;
    streaming_cfg.recommended_sf = 0;  /* N/A for FSK */
    /* For multi-frame mode, all frames must be encoded before TX starts.
     * For single-frame and multi-packet modes, use 2 for buffering margin. */
    streaming_cfg.min_initial_frames = (streaming_cfg.frames_per_packet > 1) ?
                                        streaming_cfg.frames_per_packet : 2;
    streaming_cfg.max_payload_bytes = lora_payload_length;
    streaming_cfg.margin_ms = opus_frame_period_ms - (pkt_toa_ms * packets_per_frame);

    /* Set inter-packet timeout */
    inter_pkt_timeout = pkt_toa_ms + 50;
    if (streaming_cfg.packets_per_frame > 1) {
        inter_pkt_timeout *= streaming_cfg.packets_per_frame;
    }

    printf("FSK Streaming config: bitrate=%ukbps, pkt_toa=%ums, margin=%dms\r\n",
           bitrate_bps / 1000, pkt_toa_ms, streaming_cfg.margin_ms);
}
#else /* MODEM_LORA */
void calculate_streaming_config(void)
{
    extern uint16_t _bytes_per_frame;
    extern uint8_t lora_payload_length;
    extern uint8_t frames_per_sec;
    extern unsigned inter_pkt_timeout;

    lr20xx_radio_lora_pkt_params_t pkt = lora_pkt_params;
    lr20xx_radio_lora_mod_params_t mod_test;
    uint32_t pkt_toa_ms;
    uint32_t opus_production_time;
    uint32_t total_tx_time;
    uint8_t opus_frame_period_ms = 1000 / frames_per_sec;
    uint8_t multi_packet_mode = (_bytes_per_frame > lora_payload_length);
    uint8_t packets_per_frame;

    /* Calculate timing at current settings */
    pkt.pld_len_in_bytes = lora_payload_length;
    pkt_toa_ms = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);

    if (multi_packet_mode) {
        /* Multi-packet mode: one Opus frame spans multiple LoRa packets (64K, 96K) */
        packets_per_frame = (_bytes_per_frame + lora_payload_length - 1) / lora_payload_length;
        streaming_cfg.frames_per_packet = 0;  /* N/A in multi-packet mode */
        streaming_cfg.packets_per_frame = packets_per_frame;
        total_tx_time = packets_per_frame * pkt_toa_ms;
        opus_production_time = opus_frame_period_ms;  /* Time to produce one Opus frame */
        streaming_cfg.margin_ms = (int32_t)opus_production_time - (int32_t)total_tx_time;

        /* In multi-packet mode, streaming is feasible if we can TX all packets
         * for one frame within the time it takes to produce the next frame */
        if (streaming_cfg.margin_ms >= MIN_STREAMING_MARGIN_MS) {
            streaming_cfg.streaming_feasible = 1;
            streaming_cfg.recommended_sf = lora_mod_params.sf;
            streaming_cfg.min_initial_frames = 1;  /* Just need 1 frame to start */
        } else {
            /* Need to find a lower SF */
            streaming_cfg.streaming_feasible = 0;
            mod_test = lora_mod_params;
            for (uint8_t sf = 5; sf <= 12; sf++) {
                uint32_t test_toa, test_total;
                mod_test.sf = sf;
                mod_test.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(sf, mod_test.bw);
                test_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod_test);
                test_total = packets_per_frame * test_toa;

                if ((int32_t)opus_production_time - (int32_t)test_total >= MIN_STREAMING_MARGIN_MS) {
                    streaming_cfg.recommended_sf = sf;
                    streaming_cfg.streaming_feasible = 1;
                    streaming_cfg.margin_ms = (int32_t)opus_production_time - (int32_t)test_total;
                    break;
                }
            }

            if (!streaming_cfg.streaming_feasible) {
                streaming_cfg.recommended_sf = 5;  /* Use fastest SF */
                streaming_cfg.min_initial_frames = 1;
            } else {
                streaming_cfg.min_initial_frames = 1;
            }
        }
        streaming_cfg.max_payload_bytes = lora_payload_length;
    } else {
        /* Normal mode: multiple Opus frames fit in one LoRa packet */
        streaming_cfg.frames_per_packet = lora_payload_length / _bytes_per_frame;
        streaming_cfg.packets_per_frame = 1;  /* Single packet per Opus frame */
        opus_production_time = streaming_cfg.frames_per_packet * opus_frame_period_ms;
        total_tx_time = pkt_toa_ms;
        streaming_cfg.margin_ms = (int32_t)opus_production_time - (int32_t)pkt_toa_ms;

        if (streaming_cfg.margin_ms >= 0) {
            /* Check if pipelining is possible.
             * Pipelining works when we can encode the NEXT packet during CURRENT TX.
             * Time to encode next packet: frames_per_packet * frame_period (= opus_production_time)
             * Time available during TX: pkt_toa
             * Pipelining works when: pkt_toa >= opus_production_time
             */
            if (pkt_toa_ms >= opus_production_time) {
                /* TX is slower than encoding - true streaming possible */
                streaming_cfg.streaming_feasible = 1;
                streaming_cfg.recommended_sf = lora_mod_params.sf;
                streaming_cfg.max_payload_bytes = lora_payload_length;
                /* We can encode all frames during TX, start with just 2 */
                streaming_cfg.min_initial_frames = 2;
            } else {
                /* TX is faster than encoding - pipelining won't work.
                 * Need full packet buffer to avoid underflow.
                 * This means gaps between packets are unavoidable. */
                streaming_cfg.streaming_feasible = 0;  /* Pipelining not feasible */
                streaming_cfg.recommended_sf = lora_mod_params.sf;
                streaming_cfg.max_payload_bytes = lora_payload_length;
                streaming_cfg.min_initial_frames = streaming_cfg.frames_per_packet;
                printf("NOTE: TX faster than encoding, buffering full packet\r\n");
            }
        } else {
            /* TX faster than encoder - need initial buffer or SF adjustment */
            streaming_cfg.streaming_feasible = 0;

            /* Find lowest SF that allows streaming */
            mod_test = lora_mod_params;
            for (uint8_t sf = 5; sf <= 12; sf++) {
                uint32_t test_toa;
                mod_test.sf = sf;
                mod_test.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(sf, mod_test.bw);
                test_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod_test);

                if (test_toa <= opus_production_time) {
                    streaming_cfg.recommended_sf = sf;
                    streaming_cfg.streaming_feasible = 1;
                    streaming_cfg.margin_ms = (int32_t)opus_production_time - (int32_t)test_toa;
                    break;
                }
            }

            if (!streaming_cfg.streaming_feasible) {
                /* Even SF5 too slow - need full buffer before TX */
                streaming_cfg.min_initial_frames = streaming_cfg.frames_per_packet;
                streaming_cfg.recommended_sf = 5;  /* fastest possible */
            } else {
                /* Found working SF - calculate min_initial_frames at recommended SF */
                mod_test.sf = streaming_cfg.recommended_sf;
                mod_test.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(mod_test.sf, mod_test.bw);
                uint32_t rec_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod_test);
                uint8_t frames_during_tx = rec_toa / opus_frame_period_ms;
                if (frames_during_tx >= streaming_cfg.frames_per_packet)
                    streaming_cfg.min_initial_frames = 2;  /* Can encode all frames during TX */
                else
                    streaming_cfg.min_initial_frames = streaming_cfg.frames_per_packet - frames_during_tx;
            }

            streaming_cfg.max_payload_bytes = lora_payload_length;
        }

        /* If recommended SF differs from current SF and we're not going to change it,
         * recalculate min_initial_frames based on CURRENT SF to avoid underflow.
         * This handles the case where apply_streaming_sf() is not called. */
        if (streaming_cfg.recommended_sf != lora_mod_params.sf) {
            /* Current SF is different - recalculate min_initial_frames for actual SF */
            uint32_t actual_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);
            uint32_t actual_production = streaming_cfg.frames_per_packet * opus_frame_period_ms;

            if (actual_toa > actual_production) {
                /* Current SF is too slow for streaming - need full packet before TX */
                streaming_cfg.min_initial_frames = streaming_cfg.frames_per_packet;
                streaming_cfg.margin_ms = 0;  /* No margin - will buffer full packet */
                printf("WARNING: SF%u too slow for streaming, buffering full packet\r\n",
                       lora_mod_params.sf);
            } else {
                /* Calculate min_initial_frames for current SF using correct formula:
                 * min_init = frames_per_packet - frames_during_tx */
                uint8_t frames_during_tx = actual_toa / opus_frame_period_ms;
                if (frames_during_tx >= streaming_cfg.frames_per_packet)
                    streaming_cfg.min_initial_frames = 2;  /* Can encode all frames during TX */
                else
                    streaming_cfg.min_initial_frames = streaming_cfg.frames_per_packet - frames_during_tx;
                streaming_cfg.margin_ms = (int32_t)actual_production - (int32_t)actual_toa;
            }
        }
    }

    /* Set inter-packet timeout based on margin + buffer.
     * This must be longer than the gap between packets to avoid false timeouts.
     * Gap between packets = margin_ms (when TX is faster than encoding).
     * Add pkt_toa/2 + 50ms for safety.
     * For multi-packet mode, multiply by packets_per_frame for extra margin. */
    {
        uint32_t actual_toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &lora_mod_params);
        uint32_t margin_abs = (streaming_cfg.margin_ms > 0) ? streaming_cfg.margin_ms : 0;
        inter_pkt_timeout = margin_abs + actual_toa / 2 + 50;
        if (streaming_cfg.packets_per_frame > 1) {
            /* Multi-packet mode: need longer timeout to wait for all packets of a frame */
            inter_pkt_timeout *= streaming_cfg.packets_per_frame;
        }
        printf("inter_pkt_timeout=%u ms\r\n", inter_pkt_timeout);
    }

    printf("Streaming config: feasible=%u, min_init=%u frames, rec_sf=%u, margin=%d ms\r\n",
           streaming_cfg.streaming_feasible,
           streaming_cfg.min_initial_frames,
           streaming_cfg.recommended_sf,
           streaming_cfg.margin_ms);
}
#endif /* MODEM_FSK */

/* Apply recommended SF for streaming (call on both TX and RX) */
#ifdef MODEM_FSK
uint8_t apply_streaming_sf(void)
{
    /* FSK doesn't have SF - nothing to adjust */
    return 0;
}
#else /* MODEM_LORA */
uint8_t apply_streaming_sf(void)
{
    if (streaming_cfg.recommended_sf != lora_mod_params.sf) {
        printf("Adjusting SF from %u to %u for streaming\r\n",
               lora_mod_params.sf, streaming_cfg.recommended_sf);
        lora_mod_params.sf = streaming_cfg.recommended_sf;
        lora_mod_params.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(
            lora_mod_params.sf, lora_mod_params.bw);
        ASSERT_LR20XX_RC( lr20xx_radio_lora_set_modulation_params(NULL, &lora_mod_params) );
    }
    return streaming_cfg.recommended_sf;
}
#endif /* MODEM_FSK */

/* Get minimum initial bytes for streaming TX */
uint16_t get_streaming_initial_bytes(void)
{
    extern uint16_t _bytes_per_frame;
    return streaming_cfg.min_initial_frames * _bytes_per_frame;
}

void sethal_lr20xx()
{
    lorahal.init = Init_lr20xx;
    lorahal.standby = Standby_lr20xx;
#ifdef MODEM_FSK
    lorahal.loRaModemConfig = FSKModemConfig_lr20xx;
    lorahal.loRaPacketConfig = FSKPacketConfig_lr20xx;
#else
    lorahal.loRaModemConfig = LoRaModemConfig_lr20xx;
    lorahal.loRaPacketConfig = LoRaPacketConfig_lr20xx;
#endif
    lorahal.setChannel = SetChannel_lr20xx;
    lorahal.set_tx_dbm = set_tx_dbm_lr20xx;
    lorahal.send = Send_lr20xx;
    lorahal.printOpMode = printOpMode_lr20xx;
    lorahal.service = service_lr20xx;
    lorahal.rx = Rx_lr20xx;
    lorahal.irqTopHalf = LR20xx_dio8_topHalf;
    lorahal.postcfgreadback = PostConfigReadBack;
    lorahal.bw_at_highest = is_bw_at_highest;
    lorahal.bw_at_lowest = is_bw_at_lowest;
    lorahal.sf_at_slowest = is_sf_at_slowest;
    lorahal.sf_at_fastest = is_sf_at_fastest;

    lorahal.rx_buf = LR20xx_rx_buf;
    lorahal.tx_buf = LR20xx_tx_buf;
}
