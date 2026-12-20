/******************************************************************************
 * motor_control.c - differential mixing, open-loop RC output and optional PI.
 *
 * The ESP32-CAM path retains its validated open-loop duty control.
 * Console T/M select independent signed-feedback PI using the measured
 * per-wheel encoder calibration; the PC lease supervises this local path.
 *
 * Direction changes and physical PWM timing are owned by motor_driver.c,
 * which implements the validated R6_Lab start/reversal sequence.
 ******************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "board_config.h"
#include "bsp/board.h"
#include "motor/motor_driver.h"
#include "motor/encoder_qei.h"
#include "motor/motor_control.h"
#include "safety/safety_manager.h"
#include "diagnostics/system_status.h"

#define R6_SPIN_MIN_RPM     R6_MAX_WHEEL_RPM
#define R6_TARGET_DEADBAND  0.5f

static float    g_fTargetRpm[R6_ENC_COUNT];
static float    g_fIntegral[R6_ENC_COUNT];
static float    g_fKp[2] = {R6_PI_KP_DEFAULT, R6_PI_KP_DEFAULT};
static float    g_fKi[2] = {R6_PI_KI_DEFAULT, R6_PI_KI_DEFAULT};
static uint16_t g_ui16Duty[R6_ENC_COUNT];
static bool     g_bLastTargetReverse[R6_ENC_COUNT];
static bool     g_bClosedLoop = false;
static int16_t  g_i16Direct[R6_ENC_COUNT];
static bool g_bPcLease;
static uint32_t g_ui32PcLastMs;

/* Direction guard state is tracked only while a bridge is actually RUNNING.
 * Last run sign survives a normal stop so a restart during wheel coast-down
 * can be distinguished from a fresh start at rest. */
static int8_t   g_i8LastRunSign[R6_ENC_COUNT];
static int8_t   g_i8ActiveRunSign[R6_ENC_COUNT];
static bool     g_bWasRunning[R6_ENC_COUNT];
static bool     g_bWaitForZero[R6_ENC_COUNT];
static uint32_t g_ui32ReverseWaitSinceMs[R6_ENC_COUNT];
static uint32_t g_ui32GuardArmMs[R6_ENC_COUNT];
static uint32_t g_ui32WrongWaySinceMs[R6_ENC_COUNT];
static bool     g_bWrongWayTiming[R6_ENC_COUNT];

void motor_ctrl_pc_heartbeat(void) { if(g_bPcLease) g_ui32PcLastMs = board_millis(); }
void motor_ctrl_pc_begin(void) { g_bPcLease = true; g_ui32PcLastMs = board_millis(); }
bool motor_ctrl_pc_active(void) { return g_bPcLease; }
void motor_ctrl_stop_side(uint8_t m)
{
    m &= 1u; g_fTargetRpm[m] = 0.0f; g_i16Direct[m] = 0;
    g_fIntegral[m] = 0.0f; g_ui16Duty[m] = 0u;
    g_bWrongWayTiming[m] = false;
    g_bWaitForZero[m] = false;
    g_bWasRunning[m] = false;
}

void
motor_ctrl_init(void)
{
    uint8_t ui8I;

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        g_fTargetRpm[ui8I] = 0.0f;
        g_fIntegral[ui8I] = 0.0f;
        g_ui16Duty[ui8I] = 0u;
        g_bLastTargetReverse[ui8I] = false;
        g_i16Direct[ui8I] = 0;
        g_i8LastRunSign[ui8I] = 0;
        g_i8ActiveRunSign[ui8I] = 0;
        g_bWasRunning[ui8I] = false;
        g_bWaitForZero[ui8I] = false;
        g_ui32ReverseWaitSinceMs[ui8I] = 0u;
        g_ui32GuardArmMs[ui8I] = 0u;
        g_ui32WrongWaySinceMs[ui8I] = 0u;
        g_bWrongWayTiming[ui8I] = false;
    }
    /* Open-loop is the safe first bring-up mode; PI is opt-in after CPR test. */
    g_bClosedLoop = false;
    g_bPcLease = false;
}

static float
motor_clamp_rpm(float fRpm)
{
    if(fRpm > R6_MAX_WHEEL_RPM) { return(R6_MAX_WHEEL_RPM); }
    if(fRpm < -R6_MAX_WHEEL_RPM) { return(-R6_MAX_WHEEL_RPM); }
    return(fRpm);
}

static int16_t
motor_rpm_to_direct_permille(float fRpm)
{
    float fDuty;
    int32_t i32Duty;

    fRpm = motor_clamp_rpm(fRpm);
    fDuty = (fabsf(fRpm) * (float)R6_PWM_DUTY_MAX) / R6_MAX_WHEEL_RPM;
    i32Duty = (int32_t)(fDuty + 0.5f);
    if(i32Duty > (int32_t)R6_PWM_DUTY_MAX)
    {
        i32Duty = (int32_t)R6_PWM_DUTY_MAX;
    }
    return((int16_t)((fRpm < 0.0f) ? -i32Duty : i32Duty));
}

void
motor_ctrl_set_target_rpm(float fLeftRpm, float fRightRpm)
{
    g_fTargetRpm[0] = motor_clamp_rpm(fLeftRpm);
    g_fTargetRpm[1] = motor_clamp_rpm(fRightRpm);
}

void
motor_ctrl_get_target_rpm(float *pfLeftRpm, float *pfRightRpm)
{
    if(pfLeftRpm != 0)  { *pfLeftRpm = g_fTargetRpm[0]; }
    if(pfRightRpm != 0) { *pfRightRpm = g_fTargetRpm[1]; }
}

static void
motor_mix(float fLinearRpm, float fTurnPercent,
          float *pfLeftRpm, float *pfRightRpm)
{
    float fSpin;

    fLinearRpm = motor_clamp_rpm(fLinearRpm);
    if(fTurnPercent > 100.0f)  { fTurnPercent = 100.0f; }
    if(fTurnPercent < -100.0f) { fTurnPercent = -100.0f; }

    /* Positive turn = turn right = left wheel faster. */
    fSpin = (fTurnPercent / 100.0f) *
            ((fabsf(fLinearRpm) > R6_SPIN_MIN_RPM) ? fabsf(fLinearRpm)
                                                   : R6_SPIN_MIN_RPM);
    *pfLeftRpm = motor_clamp_rpm(fLinearRpm + fSpin);
    *pfRightRpm = motor_clamp_rpm(fLinearRpm - fSpin);
}

bool
motor_ctrl_set_mix(float fLinearRpm, float fTurnPercent)
{
    float fLeft;
    float fRight;

    if(!safety_motion_allowed() ||
       !encoder_state(0u)->bCalibrated ||
       !encoder_state(1u)->bCalibrated)
    {
        g_fTargetRpm[0] = 0.0f;
        g_fTargetRpm[1] = 0.0f;
        return(false);
    }

    motor_mix(fLinearRpm, fTurnPercent, &fLeft, &fRight);
    g_fTargetRpm[0] = fLeft;
    g_fTargetRpm[1] = fRight;
    return(true);
}

bool
motor_ctrl_set_mix_open_loop(float fLinearRpm, float fTurnPercent)
{
    float fLeft;
    float fRight;

    if(!safety_motion_allowed())
    {
        g_i16Direct[0] = 0;
        g_i16Direct[1] = 0;
        return(false);
    }

    motor_ctrl_set_closed_loop(false);
    motor_mix(fLinearRpm, fTurnPercent, &fLeft, &fRight);
    g_fTargetRpm[0] = fLeft;
    g_fTargetRpm[1] = fRight;
    g_i16Direct[0] = motor_rpm_to_direct_permille(fLeft);
    g_i16Direct[1] = motor_rpm_to_direct_permille(fRight);
    return(true);
}

void
motor_ctrl_set_closed_loop(bool bEnable)
{
    if(g_bClosedLoop != bEnable)
    {
        /* A mode switch must never resurrect a stale command from the other
         * control path. Callers set the new target immediately afterwards. */
        g_fTargetRpm[0] = 0.0f;
        g_fTargetRpm[1] = 0.0f;
        g_i16Direct[0] = 0;
        g_i16Direct[1] = 0;
        g_ui16Duty[0] = 0u;
        g_ui16Duty[1] = 0u;
        g_fIntegral[0] = 0.0f;
        g_fIntegral[1] = 0.0f;
        g_bPcLease = false;
    }
    g_bClosedLoop = bEnable;
}

bool
motor_ctrl_get_closed_loop(void)
{
    return(g_bClosedLoop);
}

void
motor_ctrl_set_direct(int16_t i16LeftPermille, int16_t i16RightPermille)
{
    int32_t i32Left = i16LeftPermille;
    int32_t i32Right = i16RightPermille;

    if(i32Left > (int32_t)R6_PWM_DUTY_MAX) { i32Left = (int32_t)R6_PWM_DUTY_MAX; }
    if(i32Left < -(int32_t)R6_PWM_DUTY_MAX) { i32Left = -(int32_t)R6_PWM_DUTY_MAX; }
    if(i32Right > (int32_t)R6_PWM_DUTY_MAX) { i32Right = (int32_t)R6_PWM_DUTY_MAX; }
    if(i32Right < -(int32_t)R6_PWM_DUTY_MAX) { i32Right = -(int32_t)R6_PWM_DUTY_MAX; }

    g_i16Direct[0] = (int16_t)i32Left;
    g_i16Direct[1] = (int16_t)i32Right;
}

void
motor_ctrl_stop(void)
{
    g_fTargetRpm[0] = 0.0f;
    g_fTargetRpm[1] = 0.0f;
    g_i16Direct[0] = 0;
    g_i16Direct[1] = 0;
    g_fIntegral[0] = 0.0f;
    g_fIntegral[1] = 0.0f;
    g_ui16Duty[0] = g_ui16Duty[1] = 0u;
    g_bPcLease = false;
    g_bWrongWayTiming[0] = g_bWrongWayTiming[1] = false;
    g_bWaitForZero[0] = g_bWaitForZero[1] = false;
    g_bWasRunning[0] = g_bWasRunning[1] = false;
}

void motor_ctrl_set_gains_side(uint8_t m, float kp, float ki)
{
    m &= 1u;
    if(!(kp >= 0.0f && kp <= 100.0f && ki >= 0.0f && ki <= 1000.0f)) return;
    g_fKp[m] = kp; g_fKi[m] = ki; g_fIntegral[m] = 0.0f;
}
void motor_ctrl_set_gains(float kp, float ki)
{
    motor_ctrl_set_gains_side(0, kp, ki); motor_ctrl_set_gains_side(1, kp, ki);
}
void motor_ctrl_get_gains_side(uint8_t m, float *kp, float *ki)
{
    m &= 1u; if(kp) *kp = g_fKp[m]; if(ki) *ki = g_fKi[m];
}
void motor_ctrl_get_gains(float *kp, float *ki) { motor_ctrl_get_gains_side(0, kp, ki); }
float motor_ctrl_integral(uint8_t m) { return g_fIntegral[m & 1u]; }

float
motor_ctrl_rpm(uint8_t ui8Motor)
{
    return(encoder_state(ui8Motor & 1u)->fSpeedRpm);
}

uint16_t
motor_ctrl_duty(uint8_t ui8Motor)
{
    return(g_ui16Duty[ui8Motor & 1u]);
}

int32_t
motor_ctrl_target_counts(uint8_t ui8Motor)
{
    return((int32_t)g_fTargetRpm[ui8Motor & 1u]);
}

static int16_t
motor_ctrl_pi_step(uint8_t ui8Motor)
{
    float dt = (float)encoder_sample_ms() / 1000.0f;
    float target = g_fTargetRpm[ui8Motor];
    bool reverse = (target < 0.0f);
    float error, out, candidate, limit;
    int32_t duty, step;
    if(!safety_motion_allowed() || !encoder_state(ui8Motor)->bCalibrated ||
       fabsf(target) < R6_TARGET_DEADBAND)
    {
        motor_ctrl_stop_side(ui8Motor);
        return 0; /* zero/fault bypass slew: immediate normal brake request */
    }
    if(reverse != g_bLastTargetReverse[ui8Motor])
    {
        g_fIntegral[ui8Motor] = 0.0f;
        g_ui16Duty[ui8Motor] = 0u;
        g_bLastTargetReverse[ui8Motor] = reverse;
    }
    /* Hold minimal non-zero duty while the bridge is in its 124 ms wake or
     * reversal sequence so duty never pre-ramps to a high value in the
     * background before PWM actually starts. */
    if(!motor_driver_is_driving(ui8Motor) ||
       (motor_driver_get_dir(ui8Motor) != reverse))
    {
        uint16_t startDuty = (uint16_t)R6_PI_MIN_RUN_DUTY;
        g_ui16Duty[ui8Motor] = startDuty;
        return (int16_t)(reverse ? -(int32_t)startDuty : (int32_t)startDuty);
    }
    /* Project SIGNED vehicle-relative feedback onto commanded direction.
     * A wrong-way wheel must never look like correct positive speed. */
    error = fabsf(target) - (reverse ? -encoder_state(ui8Motor)->fSpeedRpm
                                               : encoder_state(ui8Motor)->fSpeedRpm);
    out = g_fKp[ui8Motor] * error + g_fIntegral[ui8Motor];
    step = (int32_t)(R6_DUTY_SLEW_PERMILLE * dt / 0.01f);
    if(step < 1) step = 1;
    /* Freeze I when ramp/saturation prevents actuation. */
    limit = (float)g_ui16Duty[ui8Motor] + (float)step;
    if(!((out >= 1000.0f || out > limit) && error > 0.0f) &&
       !(out <= (float)R6_PI_MIN_RUN_DUTY && error < 0.0f))
    {
        candidate = g_fIntegral[ui8Motor] + g_fKi[ui8Motor] * error * dt;
        if(candidate < 0.0f) candidate = 0.0f;
        if(candidate > R6_PI_I_LIMIT_PERMILLE) candidate = R6_PI_I_LIMIT_PERMILLE;
        g_fIntegral[ui8Motor] = candidate;
        out = g_fKp[ui8Motor] * error + candidate;
    }
    /* Keep duty >= R6_PI_MIN_RUN_DUTY while target is non-zero so overshoot
     * coasts down smoothly instead of hitting duty=0 -> active brake -> 124 ms
     * sleep/restart stutter loop. */
    if(out < (float)R6_PI_MIN_RUN_DUTY) out = (float)R6_PI_MIN_RUN_DUTY;
    if(out > 1000.0f) out = 1000.0f;
    duty = (int32_t)out;
    if(duty > (int32_t)g_ui16Duty[ui8Motor] + step) duty = g_ui16Duty[ui8Motor] + step;
    if(duty < (int32_t)g_ui16Duty[ui8Motor] - step) duty = g_ui16Duty[ui8Motor] - step;
    if(duty < (int32_t)R6_PI_MIN_RUN_DUTY) duty = (int32_t)R6_PI_MIN_RUN_DUTY;
    g_ui16Duty[ui8Motor] = (uint16_t)duty;
    return (int16_t)(reverse ? -duty : duty);
}

static int8_t
motor_command_sign(int16_t command)
{
    return((command > 0) ? 1 : ((command < 0) ? -1 : 0));
}

/* Returns true when a direction fault has been latched. This runs for both
 * open-loop D/RC commands and closed-loop PI output, so the guard does not
 * depend on the selected speed-control mode. */
static bool
motor_direction_guard_update(uint8_t motor, int16_t command)
{
    uint32_t now = board_millis();
    int8_t commandSign = motor_command_sign(command);
    float rpm = motor_ctrl_rpm(motor);
    float absRpm = fabsf(rpm);
    int8_t feedbackSign = (rpm > 0.0f) ? 1 : ((rpm < 0.0f) ? -1 : 0);
    bool running = (commandSign != 0) &&
                   motor_driver_is_driving(motor) &&
                   (motor_driver_get_duty(motor) >= R6_DIR_GUARD_MIN_DUTY);
    uint32_t fault = (motor == 0u) ? R6_FAULT_DIR_LEFT : R6_FAULT_DIR_RIGHT;

    if(!running)
    {
        g_bWasRunning[motor] = false;
        g_bWrongWayTiming[motor] = false;
        return(false);
    }

    if(!g_bWasRunning[motor])
    {
        /* If this is a real sign reversal and the wheel is still coasting in
         * the old direction, allow it to decelerate through zero. A first
         * start from rest is checked after the short startup grace period. */
        if((g_i8LastRunSign[motor] != 0) &&
           (commandSign != g_i8LastRunSign[motor]) &&
           (absRpm >= R6_DIR_GUARD_MIN_RPM) &&
           (feedbackSign != commandSign))
        {
            g_bWaitForZero[motor] = true;
            g_ui32ReverseWaitSinceMs[motor] = now;
        }
        else
        {
            g_bWaitForZero[motor] = false;
            g_ui32GuardArmMs[motor] = now + R6_DIR_GUARD_STARTUP_MS;
        }
        g_i8ActiveRunSign[motor] = commandSign;
        g_i8LastRunSign[motor] = commandSign;
        g_bWasRunning[motor] = true;
        g_bWrongWayTiming[motor] = false;
    }
    else if(commandSign != g_i8ActiveRunSign[motor])
    {
        /* Defensive path for a sign change observed without a driver sleep
         * transition. Treat it like a reversal, never as a fresh direction. */
        g_i8ActiveRunSign[motor] = commandSign;
        g_i8LastRunSign[motor] = commandSign;
        g_bWaitForZero[motor] = (absRpm >= R6_DIR_GUARD_MIN_RPM) &&
                                (feedbackSign != commandSign);
        g_ui32ReverseWaitSinceMs[motor] = now;
        g_ui32GuardArmMs[motor] = now + R6_DIR_GUARD_STARTUP_MS;
        g_bWrongWayTiming[motor] = false;
    }

    if(g_bWaitForZero[motor])
    {
        if((absRpm < R6_DIR_GUARD_MIN_RPM) ||
           (feedbackSign == commandSign))
        {
            g_bWaitForZero[motor] = false;
            g_ui32GuardArmMs[motor] = now + R6_DIR_GUARD_STARTUP_MS;
            g_bWrongWayTiming[motor] = false;
        }
        else if((uint32_t)(now - g_ui32ReverseWaitSinceMs[motor]) >=
                R6_DIR_GUARD_REVERSAL_TIMEOUT_MS)
        {
            dbg_printf("DIR FAULT %s: target=%d rpm_x100=%d wait_zero timeout\r\n",
                       (motor == 0u) ? "LEFT" : "RIGHT",
                       (int)commandSign, (int)(rpm * 100.0f));
            safety_trigger(fault);
            return(true);
        }
        return(false);
    }

    if((int32_t)(now - g_ui32GuardArmMs[motor]) < 0)
    {
        return(false);
    }

    if((absRpm >= R6_DIR_GUARD_MIN_RPM) && (feedbackSign != commandSign))
    {
        if(!g_bWrongWayTiming[motor])
        {
            g_bWrongWayTiming[motor] = true;
            g_ui32WrongWaySinceMs[motor] = now;
        }
        else if((uint32_t)(now - g_ui32WrongWaySinceMs[motor]) >=
                R6_DIR_GUARD_CONFIRM_MS)
        {
            dbg_printf("DIR FAULT %s: command=%d rpm_x100=%d\r\n",
                       (motor == 0u) ? "LEFT" : "RIGHT",
                       (int)commandSign, (int)(rpm * 100.0f));
            safety_trigger(fault);
            return(true);
        }
    }
    else
    {
        g_bWrongWayTiming[motor] = false;
    }

    return(false);
}

void
motor_ctrl_update(void)
{
    int16_t i16Output[R6_ENC_COUNT];
    uint8_t ui8I;

    if(g_bPcLease && (uint32_t)(board_millis() - g_ui32PcLastMs) >= R6_PC_TIMEOUT_MS)
    {
        motor_ctrl_stop(); /* normal brake, fresh T/M required to restart */
    }
    if(!safety_motion_allowed() || (safety_faults() != R6_FAULT_NONE))
    {
        motor_ctrl_stop();
    }

    if(!g_bClosedLoop)
    {
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            i16Output[ui8I] = g_i16Direct[ui8I];
            g_ui16Duty[ui8I] = (uint16_t)((i16Output[ui8I] < 0)
                                          ? -i16Output[ui8I]
                                          : i16Output[ui8I]);
        }
    }
    else
    {
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            i16Output[ui8I] = motor_ctrl_pi_step(ui8I);
        }
    }

    /* One pair call preserves simultaneous dual-motor start/reversal. */
    motor_driver_apply_pair(i16Output[0], i16Output[1]);

    /* Open-loop commands (D / labword) skip direction-fault latching (0x4000 /
     * 0x8000), matching openloop500ms_fixed. Closed-loop PI keeps the guard
     * active with relaxed thresholds to prevent runaway without false trips. */
    if(g_bClosedLoop)
    {
        (void)motor_direction_guard_update(0u, i16Output[0]);
        (void)motor_direction_guard_update(1u, i16Output[1]);
    }
    else
    {
        g_bWasRunning[0] = false;
        g_bWasRunning[1] = false;
        g_bWaitForZero[0] = false;
        g_bWaitForZero[1] = false;
        g_bWrongWayTiming[0] = false;
        g_bWrongWayTiming[1] = false;
    }
}
