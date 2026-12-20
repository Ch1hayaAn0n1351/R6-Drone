/******************************************************************************
 * camera_uart.h - UART1 / UART7 transport for the two camera nodes.
 *
 * RX is interrupt driven into a ring buffer; nothing in this module blocks the
 * motor loop. TX is polled with a bounded timeout, which is safe because the
 * frames are short (<= 42 bytes -> ~4 ms at 115200 8N1).
 *****************************************************************************/

#ifndef CAMERA_CAMERA_UART_H
#define CAMERA_CAMERA_UART_H

#include <stdint.h>
#include <stdbool.h>

void     camera_uart_init(void);

/* Returns 1 and stores one received byte, 0 when the ring is empty. */
int      camera_uart_read(uint8_t ui8Node, uint8_t *pui8Byte);

/* Blocking-with-timeout transmit. Returns bytes accepted. */
uint32_t camera_uart_write(uint8_t ui8Node, const uint8_t *pui8Buf, uint32_t ui32Len);

/* RESET/EN line: asserted = driven low = node held in reset. */
void     camera_uart_set_reset(uint8_t ui8Node, bool bAssert);

/* Bytes dropped because the ring overflowed - a sign the node talks when it
 * should not, or that the poll rate is too slow. */
uint32_t camera_uart_overflow(uint8_t ui8Node);

#endif /* CAMERA_CAMERA_UART_H */
