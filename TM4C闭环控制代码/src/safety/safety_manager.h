/******************************************************************************
 * safety_manager.h - fault latch, safe state and recovery rules.
 *****************************************************************************/

#ifndef SAFETY_SAFETY_MANAGER_H
#define SAFETY_SAFETY_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

#define R6_FAULT_NONE           0x00000000u
#define R6_FAULT_LEFT_DRV       (1u << 0)   /* left  nFAULT sustained low   */
#define R6_FAULT_RIGHT_DRV      (1u << 1)   /* right nFAULT sustained low   */
#define R6_FAULT_BAT_LOW        (1u << 2)   /* pack below warn threshold    */
#define R6_FAULT_BAT_CRIT       (1u << 3)   /* pack below cutoff: latched   */
#define R6_FAULT_VMOTOR         (1u << 4)   /* 6 V rail out of window       */
#define R6_FAULT_VLOGIC         (1u << 5)   /* 5 V rail out of window       */
#define R6_FAULT_CAM1           (1u << 6)   /* camera node 1 unreachable    */
#define R6_FAULT_CAM2           (1u << 7)   /* camera node 2 unreachable    */
#define R6_FAULT_STALL_LEFT     (1u << 8)
#define R6_FAULT_STALL_RIGHT    (1u << 9)
#define R6_FAULT_OVERCURRENT    (1u << 10)
#define R6_FAULT_ESTOP          (1u << 11)  /* operator / console stop      */
#define R6_FAULT_CTRL_TIMING    (1u << 13)
#define R6_FAULT_DIR_LEFT       (1u << 14)  /* left wheel moves against command */
#define R6_FAULT_DIR_RIGHT      (1u << 15)  /* right wheel moves against command */
#define R6_FAULT_ADC_SAMPLE     (1u << 12)  /* incomplete/invalid ADC data  */

void     safety_init(void);

/* 10 ms task: evaluates nFAULT and encoder stall. Optional ADC protections
 * are compiled only when the corresponding sensor circuits are installed. */
void     safety_update(void);

/* Latch a fault and, if it is a motion fault, drop to the hardware safe state
 * (nSLEEP low, then PWM disabled) immediately. Idempotent. */
void     safety_trigger(uint32_t ui32Faults);

uint32_t safety_faults(void);
bool     safety_fault_is_motion(uint32_t ui32Faults);

/* True only when nothing is wrong that forbids driving. This is what the
 * closed loop and the console ask before allowing torque. */
bool     safety_motion_allowed(void);

/* Operator recovery: clears the latch only if the conditions that caused it
 * are gone. Returns false (and keeps the latch) otherwise. */
bool     safety_try_clear(void);
bool     safety_try_reset_estop(void);

/* Legacy bench-override API retained for source compatibility. In v1.2.1
 * voltage/current sensing is disabled by compile-time hardware-presence flags,
 * so the W command has no effect and no override is required. */
void     safety_set_bench_override(bool bEnable);
bool     safety_get_bench_override(void);

/* Hardware emergency stop, no questions asked. Latches R6_FAULT_* too. */
void     safety_emergency_stop(void);

#endif /* SAFETY_SAFETY_MANAGER_H */
