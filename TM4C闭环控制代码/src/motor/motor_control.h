/******************************************************************************
 * motor_control.h - differential mixing and optional per-wheel PI speed loop.
 *****************************************************************************/

#ifndef MOTOR_MOTOR_CONTROL_H
#define MOTOR_MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

void motor_ctrl_init(void);

/* Target wheel speeds in RPM; sign = direction (+ forward). */
void motor_ctrl_set_target_rpm(float fLeftRpm, float fRightRpm);
void motor_ctrl_get_target_rpm(float *pfLeftRpm, float *pfRightRpm);

/* Closed-loop differential drive. Requires both encoders to be calibrated. */
bool motor_ctrl_set_mix(float fLinearRpm, float fTurnPercent);

/* Legacy open-loop differential mix helper. Phone RC no longer calls this;
 * its remote ARM path uses motor_ctrl_set_mix() and QEI/PI feedback. */
bool motor_ctrl_set_mix_open_loop(float fLinearRpm, float fTurnPercent);

/* Closed loop on/off. While off, motor_ctrl_set_direct() drives the bridges
 * directly (-1000..+1000 permille; sign selects direction). */
void motor_ctrl_set_closed_loop(bool bEnable);
bool motor_ctrl_get_closed_loop(void);
void motor_ctrl_set_direct(int16_t i16LeftPermille, int16_t i16RightPermille);

/* Set both control targets to zero. The driver layer performs normal active
 * braking; safety faults still use the immediate nSLEEP emergency stop. */
void motor_ctrl_stop(void);

/* Called every R6_CTRL_PERIOD_MS from main. */
void motor_ctrl_update(void);

float    motor_ctrl_rpm(uint8_t ui8Motor);
uint16_t motor_ctrl_duty(uint8_t ui8Motor);
int32_t  motor_ctrl_target_counts(uint8_t ui8Motor);

void motor_ctrl_set_gains(float fKp, float fKi);
void motor_ctrl_get_gains(float *pfKp, float *pfKi);

void motor_ctrl_set_gains_side(uint8_t motor, float kp, float ki);
void motor_ctrl_get_gains_side(uint8_t motor, float *kp, float *ki);
float motor_ctrl_integral(uint8_t motor);
void motor_ctrl_stop_side(uint8_t motor);
void motor_ctrl_pc_begin(void);
void motor_ctrl_pc_heartbeat(void);
bool motor_ctrl_pc_active(void);
#endif /* MOTOR_MOTOR_CONTROL_H */
