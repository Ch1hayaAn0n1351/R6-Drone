/******************************************************************************
 * motor_driver.h - DRV8874 PWM-mode bridge control and timed sequencing.
 *
 * Behavioural reference: R6_Lab/main.c, validated on the user's TM4C hardware.
 * The base mapping is logical forward PH=1 / reverse PH=0. Per-wheel
 * inversion is configured in board_config.h; for the current installed
 * assembly both flags are 1, so logical forward maps to PH=0 on both bridges.
 * EN PWM is compensated from the final PH level.
 ******************************************************************************/

#ifndef MOTOR_MOTOR_DRIVER_H
#define MOTOR_MOTOR_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    R6_MOTOR_LEFT = 0,
    R6_MOTOR_RIGHT = 1
} r6_motor_id_t;

void     motor_driver_init(void);

/* Power/rail permission only. Enabling does not wake either bridge; each
 * bridge remains asleep until a non-zero command enters the R6 start sequence. */
void     motor_driver_enable(bool bEnable);
bool     motor_driver_power_allowed(void);

/* Apply signed drive commands (-1000..+1000 permille) to both motors.
 * Positive = logical vehicle-forward for either wheel. The physical PH level
 * is selected independently by the per-wheel inversion in board_config.h.
 * Both sides are considered in one call so synchronized start/reversal
 * timing is kept. */
void     motor_driver_apply_pair(int16_t i16LeftPermille,
                                 int16_t i16RightPermille);

/* Run the non-blocking R6 startup/reversal/brake state machines. Call from the
 * free-running main loop, not only from the 10 ms speed-control task. */
void     motor_driver_task(void);

uint16_t motor_driver_get_duty(uint8_t ui8Motor);
bool     motor_driver_is_driving(uint8_t ui8Motor);
bool     motor_driver_get_dir(uint8_t ui8Motor); /* logical target direction */
bool     motor_driver_get_ph_high(uint8_t ui8Motor); /* applied electrical PH */
bool     motor_driver_is_awake(uint8_t ui8Motor);

/* Per-wheel PH direction inversion, set from the assembled chassis test. */
void     motor_driver_set_invert(uint8_t ui8Motor, bool bInvert);
bool     motor_driver_get_invert(uint8_t ui8Motor);

/* nFAULT is active-low. Call frequently; the filter uses elapsed milliseconds
 * rather than counting calls, so its timing is independent of loop frequency. */
bool     motor_driver_fault(uint8_t ui8Motor);
void     motor_driver_update(void);
/* Clear sticky nFAULT latches only when both hardware nFAULT pins are high. */
bool     motor_driver_clear_faults(void);
bool     motor_driver_fault_inputs_clear(void);

/* Immediate hardware safe state: nSLEEP low first, then PWM disabled. */
void     motor_driver_emergency_stop(void);

#endif /* MOTOR_MOTOR_DRIVER_H */
