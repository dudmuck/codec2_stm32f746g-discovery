/*
 * Board glue for the LR2021: control pins, SPI bus, interrupt and the thread
 * that services the chip.  Takes the place of pinDefs_lr20xx.h and of the
 * EXTI / FreeRTOS radio-service-task code of the FreeRTOS firmware.
 */
#ifndef LR20XX_BOARD_H
#define LR20XX_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* Pin levels, as the BUSY / DIO8 macros of pinDefs_lr20xx.h */
bool lr20xx_board_busy(void);
bool lr20xx_board_dio8(void);
void lr20xx_board_set_nreset(bool asserted);

#define BUSY (lr20xx_board_busy())
#define DIO8 (lr20xx_board_dio8())

/* Configure NRESET, BUSY and DIO8 (interrupt still masked). */
void init_lr20xx(void);

/* Unmask the DIO8 interrupt and start the radio thread.  Call once the chip
 * is configured and the LR20xx_* callbacks are installed. */
void lr20xx_board_irq_start(void);

/*
 * Every access to the chip, and to the streaming state shared with its
 * callbacks, is made with this lock held.  The radio thread holds it while it
 * runs LR20xx_service(), so the Tx-done / Rx-done / FIFO callbacks always run
 * locked.  The lock is recursive.
 */
void radio_lock(void);
void radio_unlock(void);

#endif /* LR20XX_BOARD_H */
