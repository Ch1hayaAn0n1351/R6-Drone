/******************************************************************************
 * board.h - clock, millisecond timebase, GPIO helpers.
 *****************************************************************************/

#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdint.h>
#include <stdbool.h>

void     board_init(void);
uint32_t board_millis(void);
bool     board_elapsed(uint32_t ui32Since, uint32_t ui32IntervalMs);
void     board_delay_ms(uint32_t ui32Ms);
void     board_led_set(bool bRed, bool bGreen, bool bBlue);
void     board_gpio_unlock(uint32_t ui32Port, uint8_t ui8Pins);

#endif /* BSP_BOARD_H */
