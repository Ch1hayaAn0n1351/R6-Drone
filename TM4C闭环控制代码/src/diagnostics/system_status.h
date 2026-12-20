/******************************************************************************
 * system_status.h - UART0 debug console, telemetry log, boot self-test.
 *****************************************************************************/

#ifndef DIAGNOSTICS_SYSTEM_STATUS_H
#define DIAGNOSTICS_SYSTEM_STATUS_H

#include <stdint.h>
#include <stdbool.h>

void status_init(void);

void dbg_puts(const char *pchStr);
void dbg_printf(const char *pchFmt, ...);

/* Non-blocking console line reader: returns true when a full line is ready. */
bool status_console_get_line(char *pchBuf, uint32_t ui32MaxLen);

void status_print_banner(void);
void status_print_detail(void);

/* One compact telemetry line (500 ms). */
void status_log(void);
void status_phase3(void);

/* Verifies CRC, divider maths and frame building at boot; prints each result so
 * a bench operator can see the firmware is sane before touching hardware. */
bool status_selftest(void);

#endif /* DIAGNOSTICS_SYSTEM_STATUS_H */
