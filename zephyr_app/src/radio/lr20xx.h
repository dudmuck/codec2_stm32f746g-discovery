/*
 * LR20xx interrupt dispatcher interface.
 * Forked from lr20xx/lr20xx.h of the FreeRTOS firmware for the Zephyr port.
 */
#ifndef LR20XX_APP_H
#define LR20XX_APP_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <lr20xx_system_types.h>
#include <lr20xx_status.h>
#include <lr20xx_radio_fifo_types.h>

void lr20xx_init_frontend(void);
lr20xx_status_t lr20xx_calibrate_band(void);

/*!
 * @brief Stringify constants
 */
#define xstr( a ) str( a )
#define str( a ) #a

/*!
 * @brief Helper macro that prints an error message if a command does not return LR20XX_STATUS_OK
 *
 * @param[in] rc  Return code from lr20xx_driver function
 */
#define ASSERT_LR20XX_RC( rc )                                                                   \
    {                                                                                            \
        const lr20xx_status_t status = rc;                                                       \
        if( status != LR20XX_STATUS_OK )                                                         \
        {                                                                                        \
            if( status == LR20XX_STATUS_ERROR )                                                  \
            {                                                                                    \
                printf( "LR20XX ERROR: In %s - %s (line %d): %s\r\n", __FILE__, __func__, __LINE__, \
                        xstr( LR20XX_STATUS_ERROR ) );                                           \
            }                                                                                    \
        }                                                                                        \
    }

/* Buffer size for TX and RX */
#define LR20XX_BUF_SIZE  1536  /* ~9 frames at 160 bytes for 32K mode */
extern uint8_t LR20xx_tx_buf[LR20XX_BUF_SIZE];
extern uint8_t LR20xx_rx_buf[LR20XX_BUF_SIZE];

bool LR20xx_service(void);
void LR20xx_setStandby(lr20xx_system_standby_mode_t stby_mode);

extern void (*LR20xx_dio8_topHalf)(void);
extern void (*LR20xx_timeout)(bool tx);
extern void (*LR20xx_txDone)(void);
extern void (*LR20xx_rxDone)(uint8_t size, float rssi, float snr, float rssi_signal, bool status_valid);
extern void (*LR20xx_chipModeChange)(void);
extern void (*LR20xx_cadDone)(bool detected);
extern void (*LR20xx_preambleDetected)(void);
extern void (*LR20xx_fifoTx)(lr20xx_radio_fifo_flag_t tx_fifo_flags);
extern void (*LR20xx_fifoRx)(lr20xx_radio_fifo_flag_t rx_fifo_flags);

#define LR20XX_APP_NORMAL_IRQS (LR20XX_SYSTEM_IRQ_TX_DONE | LR20XX_SYSTEM_IRQ_RX_DONE | \
				LR20XX_SYSTEM_IRQ_TIMEOUT | LR20XX_SYSTEM_IRQ_ERROR | \
				LR20XX_SYSTEM_IRQ_FIFO_TX | LR20XX_SYSTEM_IRQ_FIFO_RX)

extern lr20xx_system_chip_modes_t LR20xx_chipMode;

#endif /* LR20XX_APP_H */
