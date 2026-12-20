/******************************************************************************
 * motor_driver.c - DRV8874 PWM-mode bridge control.
 *
 * The electrical behaviour follows the user's validated R6_Lab/main.c:
 *   - PWM mode: EN/IN1 is PWM, PH/IN2 is GPIO.
 *   - Base logical mapping is forward=PH high / reverse=PH low. Per-wheel
 *     inversion is configured in board_config.h; the installed assembly has
 *     both inversion flags set, mapping logical forward to PH low on both.
 *   - For equal drive in both directions, EN duty is complemented when PH=1.
 *   - Start and direction changes: sleep -> 120 ms -> set PH/PWM -> 2 ms ->
 *     wake -> 2 ms -> enable PWM. Both sides share the same transition when
 *     they are commanded together.
 *   - Normal stop: active brake (PH=1, EN=1, nSLEEP=1).
 *   - Emergency stop: nSLEEP low before disabling PWM.
 *
 * The state machine is non-blocking so UART RX, safety and camera tasks keep
 * running during the R6 timing sequence.
 ******************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "inc/hw_types.h"

#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/pwm.h"
#include "driverlib/sysctl.h"

#include "board_config.h"
#include "bsp/board.h"
#include "motor/motor_driver.h"

typedef enum
{
    MOTOR_STATE_SLEEP = 0,
    MOTOR_STATE_START_WAIT,
    MOTOR_STATE_START_SETUP,
    MOTOR_STATE_START_WAKE,
    MOTOR_STATE_RUNNING,
    MOTOR_STATE_BRAKE_SETUP,
    MOTOR_STATE_BRAKE_WAKE,
    MOTOR_STATE_BRAKED
} motor_state_t;

typedef struct
{
    motor_state_t eState;
    uint32_t ui32DeadlineMs;
    uint16_t ui16TargetDuty;
    uint16_t ui16AppliedDuty;
    uint16_t ui16PreparedInput;
    bool bTargetReverse;
    bool bSequenceReverse;
    bool bAppliedReverse;
    bool bAppliedPhHigh;
    bool bAwake;
    bool bPwmPinGpio;
    bool bInvertDir;
    bool bFaultLow;
    bool bFaultLatched;
    uint32_t ui32FaultLowSinceMs;
} motor_runtime_t;

const r6_motor_hw_t g_r6_motors[R6_ENC_COUNT] =
{
    {
        R6_PWM_BASE, R6_PWM_OUT_L,
        R6_M0_DIR_PORT, R6_M0_DIR_PIN,
        R6_M0_NSLP_PORT, R6_M0_NSLP_PIN,
        R6_M0_FLT_PORT, R6_M0_FLT_PIN,
        R6_M0_DIR_INVERT
    },
    {
        R6_PWM_BASE, R6_PWM_OUT_R,
        R6_M1_DIR_PORT, R6_M1_DIR_PIN,
        R6_M1_NSLP_PORT, R6_M1_NSLP_PIN,
        R6_M1_FLT_PORT, R6_M1_FLT_PIN,
        R6_M1_DIR_INVERT
    }
};

#define MOTOR_MASK_LEFT       0x01u
#define MOTOR_MASK_RIGHT      0x02u
#define MOTOR_MASK_BOTH       (MOTOR_MASK_LEFT | MOTOR_MASK_RIGHT)

static motor_runtime_t g_sMotor[R6_ENC_COUNT];
static bool g_bPowerAllowed = false;

static uint8_t
motor_sleep_pin_mask(uint8_t ui8Mask)
{
    uint8_t ui8Pins = 0u;
    if((ui8Mask & MOTOR_MASK_LEFT) != 0u)  { ui8Pins |= R6_M0_NSLP_PIN; }
    if((ui8Mask & MOTOR_MASK_RIGHT) != 0u) { ui8Pins |= R6_M1_NSLP_PIN; }
    return(ui8Pins);
}

static uint8_t
motor_dir_pin_mask(uint8_t ui8Mask)
{
    uint8_t ui8Pins = 0u;
    if((ui8Mask & MOTOR_MASK_LEFT) != 0u)  { ui8Pins |= R6_M0_DIR_PIN; }
    if((ui8Mask & MOTOR_MASK_RIGHT) != 0u) { ui8Pins |= R6_M1_DIR_PIN; }
    return(ui8Pins);
}

static uint32_t
motor_pwm_output_mask(uint8_t ui8Mask)
{
    uint32_t ui32Bits = 0u;
    if((ui8Mask & MOTOR_MASK_LEFT) != 0u)  { ui32Bits |= PWM_OUT_2_BIT; }
    if((ui8Mask & MOTOR_MASK_RIGHT) != 0u) { ui32Bits |= PWM_OUT_3_BIT; }
    return(ui32Bits);
}

static uint8_t
motor_index_bit(uint8_t ui8Motor)
{
    return((ui8Motor == 0u) ? MOTOR_MASK_LEFT : MOTOR_MASK_RIGHT);
}

static void
motor_pwm_restore_function(uint8_t ui8Motor)
{
    const r6_motor_hw_t *psHw = &g_r6_motors[ui8Motor];

    if(g_sMotor[ui8Motor].bPwmPinGpio)
    {
        uint32_t ui32Port = (ui8Motor == 0u) ? R6_M0_PWM_PORT : R6_M1_PWM_PORT;
        uint8_t ui8Pin = (ui8Motor == 0u) ? R6_M0_PWM_PIN : R6_M1_PWM_PIN;
        uint32_t ui32Cfg = (ui8Motor == 0u) ? R6_M0_PWM_CFG : R6_M1_PWM_CFG;

        GPIOPinWrite(ui32Port, ui8Pin, 0u);
        GPIOPinConfigure(ui32Cfg);
        GPIOPinTypePWM(ui32Port, ui8Pin);
        g_sMotor[ui8Motor].bPwmPinGpio = false;
    }

    PWMPulseWidthSet(psHw->pwm_base, psHw->pwm_out, 0u);
}

/* Set an exact static-high EN level for the 1000-per-mille endpoint. The
 * TivaWare up/down API requires pulse width < period, so 100% is implemented
 * by temporarily muxing the PWM pin as GPIO. */
static void
motor_pwm_set_input(uint8_t ui8Motor, uint16_t ui16InputPermille,
                    bool bEnablePwm)
{
    const r6_motor_hw_t *psHw = &g_r6_motors[ui8Motor];
    uint32_t ui32Width;
    uint32_t ui32OutBit = (ui8Motor == 0u) ? PWM_OUT_2_BIT : PWM_OUT_3_BIT;
    uint32_t ui32Port = (ui8Motor == 0u) ? R6_M0_PWM_PORT : R6_M1_PWM_PORT;
    uint8_t ui8Pin = (ui8Motor == 0u) ? R6_M0_PWM_PIN : R6_M1_PWM_PIN;

    if(ui16InputPermille > R6_PWM_DUTY_MAX)
    {
        ui16InputPermille = R6_PWM_DUTY_MAX;
    }

    if(ui16InputPermille == R6_PWM_DUTY_MAX)
    {
        PWMOutputState(psHw->pwm_base, ui32OutBit, false);
        GPIOPinTypeGPIOOutput(ui32Port, ui8Pin);
        GPIOPinWrite(ui32Port, ui8Pin, ui8Pin);
        g_sMotor[ui8Motor].bPwmPinGpio = true;
        return;
    }

    motor_pwm_restore_function(ui8Motor);

    ui32Width = (R6_PWM_PERIOD_COUNTS * (uint32_t)ui16InputPermille) /
                R6_PWM_DUTY_MAX;
    if(ui32Width >= R6_PWM_PERIOD_COUNTS)
    {
        ui32Width = R6_PWM_PERIOD_COUNTS - 1u;
    }

    PWMPulseWidthSet(psHw->pwm_base, psHw->pwm_out, ui32Width);
    PWMOutputState(psHw->pwm_base, ui32OutBit, bEnablePwm);
}


/* During the R6 wake delay, hold EN in a non-driving state: with PH high use
 * EN high (brake), with PH low use EN low (coast). Preload the PWM compare while
 * the pin is still GPIO. The waveform is exposed only after nSLEEP has been
 * high for the full wake delay. */
static void
motor_pwm_prepare_start(uint8_t ui8Motor, uint16_t ui16InputPermille,
                        bool bSafeHigh)
{
    const r6_motor_hw_t *psHw = &g_r6_motors[ui8Motor];
    uint32_t ui32Port = (ui8Motor == 0u) ? R6_M0_PWM_PORT : R6_M1_PWM_PORT;
    uint8_t ui8Pin = (ui8Motor == 0u) ? R6_M0_PWM_PIN : R6_M1_PWM_PIN;
    uint32_t ui32OutBit = (ui8Motor == 0u) ? PWM_OUT_2_BIT : PWM_OUT_3_BIT;
    uint32_t ui32Width;

    if(ui16InputPermille > R6_PWM_DUTY_MAX)
    {
        ui16InputPermille = R6_PWM_DUTY_MAX;
    }

    PWMOutputState(psHw->pwm_base, ui32OutBit, false);
    GPIOPinTypeGPIOOutput(ui32Port, ui8Pin);
    GPIOPinWrite(ui32Port, ui8Pin, bSafeHigh ? ui8Pin : 0u);
    g_sMotor[ui8Motor].bPwmPinGpio = true;
    g_sMotor[ui8Motor].ui16PreparedInput = ui16InputPermille;

    if(ui16InputPermille < R6_PWM_DUTY_MAX)
    {
        ui32Width = (R6_PWM_PERIOD_COUNTS * (uint32_t)ui16InputPermille) /
                    R6_PWM_DUTY_MAX;
        if(ui32Width >= R6_PWM_PERIOD_COUNTS)
        {
            ui32Width = R6_PWM_PERIOD_COUNTS - 1u;
        }
        PWMPulseWidthSet(psHw->pwm_base, psHw->pwm_out, ui32Width);
    }
}

/* Called after nSLEEP has been high for the R6 wake delay. Enable all PWM
 * module outputs together while their pins are still safe GPIO levels, then
 * expose the already-preloaded waveform by switching the pin mux. A 1000‰
 * input remains GPIO-high because TivaWare rejects a 100% compare value. */
static void
motor_pwm_activate_start_group(uint8_t ui8Mask)
{
    uint8_t ui8I;
    uint32_t ui32PwmMask = 0u;

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((ui8Mask & motor_index_bit(ui8I)) != 0u)
        {
            if(g_sMotor[ui8I].ui16PreparedInput == R6_PWM_DUTY_MAX)
            {
                uint32_t ui32Port = (ui8I == 0u) ? R6_M0_PWM_PORT : R6_M1_PWM_PORT;
                uint8_t ui8Pin = (ui8I == 0u) ? R6_M0_PWM_PIN : R6_M1_PWM_PIN;
                GPIOPinWrite(ui32Port, ui8Pin, ui8Pin);
                g_sMotor[ui8I].bPwmPinGpio = true;
            }
            else
            {
                ui32PwmMask |= (ui8I == 0u) ? PWM_OUT_2_BIT : PWM_OUT_3_BIT;
            }
        }
    }

    if(ui32PwmMask != 0u)
    {
        PWMOutputState(R6_PWM_BASE, ui32PwmMask, true);
    }

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if(((ui8Mask & motor_index_bit(ui8I)) != 0u) &&
           (g_sMotor[ui8I].ui16PreparedInput < R6_PWM_DUTY_MAX))
        {
            uint32_t ui32Port = (ui8I == 0u) ? R6_M0_PWM_PORT : R6_M1_PWM_PORT;
            uint8_t ui8Pin = (ui8I == 0u) ? R6_M0_PWM_PIN : R6_M1_PWM_PIN;
            uint32_t ui32Cfg = (ui8I == 0u) ? R6_M0_PWM_CFG : R6_M1_PWM_CFG;

            GPIOPinWrite(ui32Port, ui8Pin, 0u);
            GPIOPinConfigure(ui32Cfg);
            GPIOPinTypePWM(ui32Port, ui8Pin);
            g_sMotor[ui8I].bPwmPinGpio = false;
        }
    }
}

static uint16_t
motor_get_input_permille(uint8_t ui8Motor, uint16_t ui16DrivePermille)
{
    bool bPhHigh = g_sMotor[ui8Motor].bAppliedPhHigh;

    /* PWM-mode truth table from the validated R6_Lab implementation:
     * PH high: EN low is drive; PH low: EN high is drive. */
    return(bPhHigh ? (uint16_t)(R6_PWM_DUTY_MAX - ui16DrivePermille)
                   : ui16DrivePermille);
}

static void
motor_set_ph_mask(uint8_t ui8Mask, bool bBrake)
{
    uint8_t ui8Pins = motor_dir_pin_mask(ui8Mask);
    uint8_t ui8Value = 0u;
    uint8_t ui8I;

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((ui8Mask & motor_index_bit(ui8I)) != 0u)
        {
            bool bPhHigh;

            if(bBrake)
            {
                /* PWM mode: PH=1, EN=1 is the documented brake state. */
                bPhHigh = true;
            }
            else
            {
                /* Base R6_Lab mapping: forward=PH high, reverse=PH low;
                 * bInvertDir then applies the configured per-wheel correction. */
                bPhHigh = !g_sMotor[ui8I].bTargetReverse;
                if(g_sMotor[ui8I].bInvertDir)
                {
                    bPhHigh = !bPhHigh;
                }
                g_sMotor[ui8I].bAppliedReverse = g_sMotor[ui8I].bTargetReverse;
            }

            g_sMotor[ui8I].bAppliedPhHigh = bPhHigh;
            if(bPhHigh)
            {
                ui8Value |= g_r6_motors[ui8I].dir_pin;
            }
        }
    }

    GPIOPinWrite(GPIO_PORTA_BASE, ui8Pins, ui8Value);
}

static void
motor_begin_start_sequence(uint8_t ui8Mask, uint32_t ui32Now)
{
    uint8_t ui8I;
    uint8_t ui8SleepPins = motor_sleep_pin_mask(ui8Mask);

    /* R6_Lab step 1: sleep selected bridge(s), disable PWM and clear compare. */
    GPIOPinWrite(GPIO_PORTA_BASE, ui8SleepPins, 0u);
    PWMOutputState(R6_PWM_BASE, motor_pwm_output_mask(ui8Mask), false);

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((ui8Mask & motor_index_bit(ui8I)) != 0u)
        {
            motor_pwm_restore_function(ui8I);
            g_sMotor[ui8I].ui16AppliedDuty = 0u;
            g_sMotor[ui8I].bAwake = false;
            g_sMotor[ui8I].eState = MOTOR_STATE_START_WAIT;
            g_sMotor[ui8I].ui32DeadlineMs = ui32Now + R6_MOTOR_START_DELAY_MS;
            g_sMotor[ui8I].bSequenceReverse = g_sMotor[ui8I].bTargetReverse;
        }
    }
}

static void
motor_begin_brake_sequence(uint8_t ui8Mask, uint32_t ui32Now)
{
    uint8_t ui8I;
    uint8_t ui8SleepPins = motor_sleep_pin_mask(ui8Mask);

    /* Make the bridge safe before changing PH. Then prepare PH=1 / EN=1. */
    GPIOPinWrite(GPIO_PORTA_BASE, ui8SleepPins, 0u);
    PWMOutputState(R6_PWM_BASE, motor_pwm_output_mask(ui8Mask), false);
    motor_set_ph_mask(ui8Mask, true);

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((ui8Mask & motor_index_bit(ui8I)) != 0u)
        {
            motor_pwm_set_input(ui8I, R6_PWM_DUTY_MAX, false);
            g_sMotor[ui8I].ui16AppliedDuty = 0u;
            g_sMotor[ui8I].bAwake = false;
            g_sMotor[ui8I].eState = MOTOR_STATE_BRAKE_SETUP;
            g_sMotor[ui8I].ui32DeadlineMs = ui32Now + R6_DRIVER_SETUP_DELAY_MS;
        }
    }
}

void
motor_driver_init(void)
{
    uint8_t ui8I;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_PWM0))
    {
    }

    /* Match R6_Lab: PWM clock = system clock = 80 MHz. */
    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        const r6_motor_hw_t *psHw = &g_r6_motors[ui8I];

        g_sMotor[ui8I].eState = MOTOR_STATE_SLEEP;
        g_sMotor[ui8I].ui32DeadlineMs = 0u;
        g_sMotor[ui8I].ui16TargetDuty = 0u;
        g_sMotor[ui8I].ui16AppliedDuty = 0u;
        g_sMotor[ui8I].ui16PreparedInput = 0u;
        g_sMotor[ui8I].bTargetReverse = false;
        g_sMotor[ui8I].bSequenceReverse = false;
        g_sMotor[ui8I].bAppliedReverse = false;
        g_sMotor[ui8I].bAppliedPhHigh = false;
        g_sMotor[ui8I].bAwake = false;
        g_sMotor[ui8I].bPwmPinGpio = false;
        g_sMotor[ui8I].bInvertDir = (psHw->invert_dir != 0u);
        g_sMotor[ui8I].bFaultLow = false;
        g_sMotor[ui8I].bFaultLatched = false;
        g_sMotor[ui8I].ui32FaultLowSinceMs = 0u;

        GPIOPinTypeGPIOOutput(psHw->nslp_port, psHw->nslp_pin);
        GPIOPinWrite(psHw->nslp_port, psHw->nslp_pin, 0u);

        GPIOPinTypeGPIOOutput(psHw->dir_port, psHw->dir_pin);
        GPIOPinWrite(psHw->dir_port, psHw->dir_pin, 0u);

        GPIOPinTypeGPIOInput(psHw->flt_port, psHw->flt_pin);
        GPIOPadConfigSet(psHw->flt_port, psHw->flt_pin, GPIO_STRENGTH_2MA,
                         GPIO_PIN_TYPE_STD_WPU);
    }

    GPIOPinConfigure(R6_M0_PWM_CFG);
    GPIOPinConfigure(R6_M1_PWM_CFG);
    GPIOPinTypePWM(R6_M0_PWM_PORT, R6_M0_PWM_PIN | R6_M1_PWM_PIN);

    PWMGenConfigure(R6_PWM_BASE, R6_PWM_GEN,
                    PWM_GEN_MODE_UP_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(R6_PWM_BASE, R6_PWM_GEN, R6_PWM_PERIOD_COUNTS);
    PWMPulseWidthSet(R6_PWM_BASE, R6_PWM_OUT_L, 0u);
    PWMPulseWidthSet(R6_PWM_BASE, R6_PWM_OUT_R, 0u);
    PWMOutputState(R6_PWM_BASE, R6_PWM_OUT_BITS, false);
    PWMGenEnable(R6_PWM_BASE, R6_PWM_GEN);

    g_bPowerAllowed = false;
}

void
motor_driver_enable(bool bEnable)
{
    if(bEnable)
    {
        /* Rail permission only. The first non-zero target performs the R6
         * sleep/120 ms/setup/wake/enable sequence. */
        g_bPowerAllowed = true;
    }
    else
    {
        motor_driver_emergency_stop();
    }
}

bool
motor_driver_power_allowed(void)
{
    return(g_bPowerAllowed);
}

void
motor_driver_apply_pair(int16_t i16LeftPermille, int16_t i16RightPermille)
{
    int16_t i16Command[R6_ENC_COUNT];
    uint8_t ui8StartMask = 0u;
    uint8_t ui8BrakeMask = 0u;
    uint8_t ui8I;
    uint32_t ui32Now = board_millis();

    i16Command[0] = i16LeftPermille;
    i16Command[1] = i16RightPermille;

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        int32_t i32Value = i16Command[ui8I];
        if(i32Value > (int32_t)R6_PWM_DUTY_MAX)
        {
            i32Value = (int32_t)R6_PWM_DUTY_MAX;
        }
        if(i32Value < -(int32_t)R6_PWM_DUTY_MAX)
        {
            i32Value = -(int32_t)R6_PWM_DUTY_MAX;
        }
        if(!g_bPowerAllowed)
        {
            i32Value = 0;
        }

        g_sMotor[ui8I].ui16TargetDuty = (uint16_t)((i32Value < 0) ? -i32Value : i32Value);
        g_sMotor[ui8I].bTargetReverse = (i32Value < 0);
    }

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        uint8_t ui8Bit = motor_index_bit(ui8I);

        if(psMotor->ui16TargetDuty == 0u)
        {
            if((psMotor->eState == MOTOR_STATE_RUNNING) ||
               (psMotor->eState == MOTOR_STATE_START_WAIT) ||
               (psMotor->eState == MOTOR_STATE_START_SETUP) ||
               (psMotor->eState == MOTOR_STATE_START_WAKE))
            {
                ui8BrakeMask |= ui8Bit;
            }
            continue;
        }

        if(psMotor->eState == MOTOR_STATE_RUNNING)
        {
            if(psMotor->bAppliedReverse != psMotor->bTargetReverse)
            {
                ui8StartMask |= ui8Bit;
            }
            else
            {
                uint16_t ui16Input;
                ui16Input = motor_get_input_permille(ui8I, psMotor->ui16TargetDuty);
                motor_pwm_set_input(ui8I, ui16Input, true);
                psMotor->ui16AppliedDuty = psMotor->ui16TargetDuty;
            }
        }
        else if(psMotor->eState == MOTOR_STATE_START_WAIT)
        {
            /* PH has not been changed yet; the latest direction can be used
             * when the 120 ms sleep interval expires without restarting it. */
            psMotor->bSequenceReverse = psMotor->bTargetReverse;
        }
        else if((psMotor->eState == MOTOR_STATE_START_SETUP) ||
                (psMotor->eState == MOTOR_STATE_START_WAKE))
        {
            if(psMotor->bSequenceReverse != psMotor->bTargetReverse)
            {
                ui8StartMask |= ui8Bit;
            }
            else if(psMotor->eState == MOTOR_STATE_START_SETUP)
            {
                /* Still asleep: safe to refresh the preload before nSLEEP rises. */
                uint16_t ui16Input = motor_get_input_permille(ui8I,
                                                               psMotor->ui16TargetDuty);
                motor_pwm_prepare_start(ui8I, ui16Input,
                                        psMotor->bAppliedPhHigh);
            }
            /* During START_WAKE the output is already prepared. Let the next
             * RUNNING update apply a changed magnitude rather than touching
             * EN while nSLEEP is high and PWM output is still disabled. */
        }
        else
        {
            /* SLEEP, BRAKED, or a brake transition: a new non-zero command
             * must execute the complete R6 start sequence. */
            ui8StartMask |= ui8Bit;
        }
    }

    if(ui8BrakeMask != 0u)
    {
        motor_begin_brake_sequence(ui8BrakeMask, ui32Now);
    }
    if(ui8StartMask != 0u)
    {
        motor_begin_start_sequence(ui8StartMask, ui32Now);
    }
}

void
motor_driver_task(void)
{
    uint32_t ui32Now = board_millis();
    uint8_t ui8Mask;
    uint8_t ui8I;

    /* R6 step 2/3: after 120 ms, set PH and preload both PWM channels. */
    ui8Mask = 0u;
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        if((psMotor->eState == MOTOR_STATE_START_WAIT) &&
           ((int32_t)(ui32Now - psMotor->ui32DeadlineMs) >= 0))
        {
            if((psMotor->ui16TargetDuty == 0u) || !g_bPowerAllowed)
            {
                ui8Mask |= motor_index_bit(ui8I);
                continue;
            }
            psMotor->bSequenceReverse = psMotor->bTargetReverse;
            ui8Mask |= motor_index_bit(ui8I);
        }
    }
    if(ui8Mask != 0u)
    {
        /* A target that went to zero during the sleep interval becomes a brake. */
        uint8_t ui8DriveMask = 0u;
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            if((ui8Mask & motor_index_bit(ui8I)) != 0u)
            {
                if((g_sMotor[ui8I].ui16TargetDuty != 0u) && g_bPowerAllowed)
                {
                    ui8DriveMask |= motor_index_bit(ui8I);
                }
            }
        }
        if(ui8DriveMask != 0u)
        {
            motor_set_ph_mask(ui8DriveMask, false);
            for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
            {
                if((ui8DriveMask & motor_index_bit(ui8I)) != 0u)
                {
                    uint16_t ui16Input = motor_get_input_permille(
                        ui8I, g_sMotor[ui8I].ui16TargetDuty);
                    motor_pwm_prepare_start(ui8I, ui16Input,
                                            g_sMotor[ui8I].bAppliedPhHigh);
                    g_sMotor[ui8I].eState = MOTOR_STATE_START_SETUP;
                    g_sMotor[ui8I].ui32DeadlineMs = ui32Now + R6_DRIVER_SETUP_DELAY_MS;
                }
            }
        }
        if((ui8Mask & (uint8_t)~ui8DriveMask) != 0u)
        {
            motor_begin_brake_sequence((uint8_t)(ui8Mask & (uint8_t)~ui8DriveMask),
                                       ui32Now);
        }
    }

    /* R6 step 4/5: wait 2 ms, then wake selected driver(s) together. */
    ui8Mask = 0u;
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        if((psMotor->eState == MOTOR_STATE_START_SETUP) &&
           ((int32_t)(ui32Now - psMotor->ui32DeadlineMs) >= 0))
        {
            ui8Mask |= motor_index_bit(ui8I);
        }
    }
    if(ui8Mask != 0u)
    {
        uint8_t ui8Pins = motor_sleep_pin_mask(ui8Mask);
        GPIOPinWrite(GPIO_PORTA_BASE, ui8Pins, ui8Pins);
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            if((ui8Mask & motor_index_bit(ui8I)) != 0u)
            {
                g_sMotor[ui8I].bAwake = true;
                g_sMotor[ui8I].eState = MOTOR_STATE_START_WAKE;
                g_sMotor[ui8I].ui32DeadlineMs = ui32Now + R6_DRIVER_WAKE_DELAY_MS;
            }
        }
    }

    /* R6 step 6: after another 2 ms, enable both PWM outputs together. */
    ui8Mask = 0u;
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        if((psMotor->eState == MOTOR_STATE_START_WAKE) &&
           ((int32_t)(ui32Now - psMotor->ui32DeadlineMs) >= 0))
        {
            ui8Mask |= motor_index_bit(ui8I);
        }
    }
    if(ui8Mask != 0u)
    {
        motor_pwm_activate_start_group(ui8Mask);
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            if((ui8Mask & motor_index_bit(ui8I)) != 0u)
            {
                g_sMotor[ui8I].eState = MOTOR_STATE_RUNNING;
                g_sMotor[ui8I].ui16AppliedDuty = g_sMotor[ui8I].ui16TargetDuty;
                g_sMotor[ui8I].bAppliedReverse = g_sMotor[ui8I].bTargetReverse;
            }
        }
    }

    /* Active-brake sequence: setup PH=1/EN=1 while asleep, wake, then hold. */
    ui8Mask = 0u;
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        if((psMotor->eState == MOTOR_STATE_BRAKE_SETUP) &&
           ((int32_t)(ui32Now - psMotor->ui32DeadlineMs) >= 0))
        {
            ui8Mask |= motor_index_bit(ui8I);
        }
    }
    if(ui8Mask != 0u)
    {
        uint8_t ui8Pins = motor_sleep_pin_mask(ui8Mask);
        GPIOPinWrite(GPIO_PORTA_BASE, ui8Pins, ui8Pins);
        for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
        {
            if((ui8Mask & motor_index_bit(ui8I)) != 0u)
            {
                g_sMotor[ui8I].bAwake = true;
                g_sMotor[ui8I].eState = MOTOR_STATE_BRAKE_WAKE;
                g_sMotor[ui8I].ui32DeadlineMs = ui32Now + R6_DRIVER_WAKE_DELAY_MS;
            }
        }
    }

    ui8Mask = 0u;
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_runtime_t *psMotor = &g_sMotor[ui8I];
        if((psMotor->eState == MOTOR_STATE_BRAKE_WAKE) &&
           ((int32_t)(ui32Now - psMotor->ui32DeadlineMs) >= 0))
        {
            ui8Mask |= motor_index_bit(ui8I);
        }
    }
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((ui8Mask & motor_index_bit(ui8I)) != 0u)
        {
            g_sMotor[ui8I].eState = MOTOR_STATE_BRAKED;
            g_sMotor[ui8I].ui16AppliedDuty = 0u;
        }
    }
}

uint16_t
motor_driver_get_duty(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].ui16AppliedDuty);
}

bool
motor_driver_is_driving(uint8_t ui8Motor)
{
    const motor_runtime_t *psMotor = &g_sMotor[ui8Motor & 1u];

    /* Stall supervision is active only after the non-blocking R6 startup
     * sequence has reached RUNNING and the PWM command is actually applied.
     * START_WAIT/SETUP/WAKE and the active-brake states are excluded. */
    return(g_bPowerAllowed &&
           (psMotor->eState == MOTOR_STATE_RUNNING) &&
           psMotor->bAwake &&
           (psMotor->ui16AppliedDuty > 0u));
}

bool
motor_driver_get_ph_high(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].bAppliedPhHigh);
}

bool
motor_driver_get_dir(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].bTargetReverse);
}

bool
motor_driver_is_awake(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].bAwake);
}

void
motor_driver_set_invert(uint8_t ui8Motor, bool bInvert)
{
    g_sMotor[ui8Motor & 1u].bInvertDir = bInvert;
}

bool
motor_driver_get_invert(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].bInvertDir);
}

void
motor_driver_update(void)
{
    uint8_t ui8I;
    uint32_t ui32Now = board_millis();

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        const r6_motor_hw_t *psHw = &g_r6_motors[ui8I];
        bool bLow = (GPIOPinRead(psHw->flt_port, psHw->flt_pin) == 0u);

        if(!g_sMotor[ui8I].bAwake)
        {
            g_sMotor[ui8I].bFaultLow = false;
            g_sMotor[ui8I].ui32FaultLowSinceMs = 0u;
            continue;
        }

        if(!bLow)
        {
            /* The low-duration filter resets, but a confirmed fault remains
             * latched until the safety manager explicitly clears it. */
            g_sMotor[ui8I].bFaultLow = false;
            g_sMotor[ui8I].ui32FaultLowSinceMs = 0u;
        }
        else if(!g_sMotor[ui8I].bFaultLow)
        {
            g_sMotor[ui8I].bFaultLow = true;
            g_sMotor[ui8I].ui32FaultLowSinceMs = ui32Now;
        }
        else if((uint32_t)(ui32Now - g_sMotor[ui8I].ui32FaultLowSinceMs) >=
                R6_DRV_FAULT_SETTLE_MS)
        {
            g_sMotor[ui8I].bFaultLatched = true;
        }
    }
}

bool
motor_driver_fault(uint8_t ui8Motor)
{
    return(g_sMotor[ui8Motor & 1u].bFaultLatched);
}

bool
motor_driver_clear_faults(void)
{
    uint8_t ui8I;

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        const r6_motor_hw_t *psHw = &g_r6_motors[ui8I];
        if(GPIOPinRead(psHw->flt_port, psHw->flt_pin) == 0u)
        {
            return(false);
        }
    }

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        g_sMotor[ui8I].bFaultLow = false;
        g_sMotor[ui8I].bFaultLatched = false;
        g_sMotor[ui8I].ui32FaultLowSinceMs = 0u;
    }
    return(true);
}

void
motor_driver_emergency_stop(void)
{
    uint8_t ui8I;

    /* nSLEEP low first: in PWM mode, forcing EN low while PH=0 can coast, but
     * forcing it low while PH=1 can command reverse drive. Sleep is unambiguous. */
    GPIOPinWrite(GPIO_PORTA_BASE, motor_sleep_pin_mask(MOTOR_MASK_BOTH), 0u);
    PWMOutputState(R6_PWM_BASE, R6_PWM_OUT_BITS, false);

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        motor_pwm_restore_function(ui8I);
        PWMPulseWidthSet(R6_PWM_BASE, g_r6_motors[ui8I].pwm_out, 0u);
        g_sMotor[ui8I].eState = MOTOR_STATE_SLEEP;
        g_sMotor[ui8I].ui32DeadlineMs = 0u;
        g_sMotor[ui8I].ui16TargetDuty = 0u;
        g_sMotor[ui8I].ui16AppliedDuty = 0u;
        g_sMotor[ui8I].ui16PreparedInput = 0u;
        g_sMotor[ui8I].bTargetReverse = false;
        g_sMotor[ui8I].bSequenceReverse = false;
        g_sMotor[ui8I].bAwake = false;
    }

    g_bPowerAllowed = false;
}

/* Read-only preflight for remote ARM; do not erase confirmed fault latches. */
bool motor_driver_fault_inputs_clear(void)
{
    uint8_t i;
    for(i=0;i<R6_ENC_COUNT;i++) {
        if(GPIOPinRead(g_r6_motors[i].flt_port,g_r6_motors[i].flt_pin)==0u) { return false; }
    }
    return true;
}
