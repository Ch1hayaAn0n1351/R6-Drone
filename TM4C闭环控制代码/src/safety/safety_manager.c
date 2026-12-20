/******************************************************************************
 * safety_manager.c - one place that decides "may the wheels turn".
 *
 * Documented behaviour it implements (handover doc 3.3, 5.4, S01):
 *   nFAULT, stalled encoder, camera-link loss or emergency stop -> both
 *   nSLEEP low, PWM disabled, latch the reason, wait for explicit recovery.
 *   Voltage/current ADC protections are optional and disabled in v1.2.1
 *   because their sensing circuits are not installed/verified.
 *
 * In DRV8874 PWM mode, EN=0 is not a universal safe state for both PH levels.
 * motor_driver_emergency_stop() therefore pulls nSLEEP low first, then
 * disables PWM. Normal stops use the separate active-brake path.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"
#include "bsp/board.h"
#include "power/power_monitor.h"
#include "motor/motor_driver.h"
#include "motor/encoder_qei.h"
#include "motor/motor_control.h"
#include "safety/safety_manager.h"
#include "diagnostics/system_status.h"

/* Per-wheel stall tracking is armed only while the bridge is truly RUNNING.
 * Stopped time and the 120 ms + 2 ms + 2 ms R6 startup/reversal sequence must
 * never consume the 500 ms no-motion window. */
static bool     g_bStallTracking[R6_ENC_COUNT];
static uint32_t g_ui32LastMoveMs[R6_ENC_COUNT];
static int32_t  g_i32LastCounts[R6_ENC_COUNT];
static uint32_t g_ui32Faults = R6_FAULT_NONE;

static void
safety_reset_stall_tracking(void)
{
    uint8_t ui8I;
    uint32_t ui32Now = board_millis();

    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        g_bStallTracking[ui8I] = false;
        g_ui32LastMoveMs[ui8I] = ui32Now;
        g_i32LastCounts[ui8I] = encoder_state(ui8I)->i32Position;
    }
}

bool
safety_fault_is_motion(uint32_t ui32Faults)
{
    uint32_t ui32MotionMask = R6_FAULT_LEFT_DRV | R6_FAULT_RIGHT_DRV |
                              R6_FAULT_STALL_LEFT | R6_FAULT_STALL_RIGHT |
                              R6_FAULT_ESTOP | R6_FAULT_CTRL_TIMING |
                              R6_FAULT_DIR_LEFT | R6_FAULT_DIR_RIGHT;

#if R6_VOLTAGE_SENSE_INSTALLED
    ui32MotionMask |= R6_FAULT_BAT_CRIT | R6_FAULT_VMOTOR |
                      R6_FAULT_VLOGIC | R6_FAULT_ADC_SAMPLE;
#endif
#if R6_CURRENT_SENSE_INSTALLED
    ui32MotionMask |= R6_FAULT_OVERCURRENT | R6_FAULT_ADC_SAMPLE;
#endif
    return((ui32Faults & ui32MotionMask) != 0u);
}

void
safety_init(void)
{
    g_ui32Faults = R6_FAULT_NONE;
    safety_reset_stall_tracking();
}

void
safety_trigger(uint32_t ui32Faults)
{
    if(ui32Faults == R6_FAULT_NONE)
    {
        return;
    }
    g_ui32Faults |= ui32Faults;

    if(safety_fault_is_motion(ui32Faults))
    {
        /* PWM-mode safe order: take nSLEEP low before disabling PWM. */
        motor_ctrl_stop();
        motor_driver_emergency_stop();
    }
}

uint32_t
safety_faults(void)
{
    return(g_ui32Faults);
}

void
safety_emergency_stop(void)
{
    motor_ctrl_stop();
    motor_driver_emergency_stop();
}

bool
safety_motion_allowed(void)
{
    const r6_power_state_t *psPower = power_monitor_state();

#if (!R6_VOLTAGE_SENSE_INSTALLED && !R6_CURRENT_SENSE_INSTALLED)
    (void)psPower;
#endif

    if(g_ui32Faults != R6_FAULT_NONE)
    {
        return(false);
    }

#if R6_CURRENT_SENSE_INSTALLED
    if(!psPower->bCurrentSampleValid)
    {
        return(false);
    }
#endif

#if R6_VOLTAGE_SENSE_INSTALLED
    if(!psPower->bVoltageSampleValid ||
       !psPower->bMotorRailOk || !psPower->bLogicRailOk ||
       psPower->bBatteryCutoff || psPower->bBatteryWarn)
    {
        return(false);
    }
#endif

    /* v1.2.1: with the corresponding hardware-presence flags disabled,
     * floating ADC pins do not participate in motor permission. */
    return(true);
}

void
safety_set_bench_override(bool bEnable)
{
    /* Kept as a source-compatibility shim. v1.2.1 has no rail-sense gating,
     * so there is nothing for the legacy W command to override. */
    (void)bEnable;
}

bool
safety_get_bench_override(void)
{
    return(false);
}

bool
safety_try_clear(void)
{
    const r6_power_state_t *psPower = power_monitor_state();

#if (!R6_VOLTAGE_SENSE_INSTALLED && !R6_CURRENT_SENSE_INSTALLED)
    (void)psPower;
#endif

#if R6_CURRENT_SENSE_INSTALLED
    if(!psPower->bCurrentSampleValid)
    {
        return(false);
    }
#endif

#if R6_VOLTAGE_SENSE_INSTALLED
    if(!psPower->bVoltageSampleValid || psPower->bBatteryCutoff ||
       !psPower->bMotorRailOk || !psPower->bLogicRailOk)
    {
        return(false);
    }
#endif

    /* Do not let a console F command erase a just-detected nFAULT before the
     * 10 ms safety task has copied it into the system fault latch. */
    if(motor_driver_fault(0u) && ((g_ui32Faults & R6_FAULT_LEFT_DRV) == 0u))
    {
        g_ui32Faults |= R6_FAULT_LEFT_DRV;
        return(false);
    }
    if(motor_driver_fault(1u) && ((g_ui32Faults & R6_FAULT_RIGHT_DRV) == 0u))
    {
        g_ui32Faults |= R6_FAULT_RIGHT_DRV;
        return(false);
    }
    if(!motor_driver_clear_faults())
    {
        return(false);
    }

    g_ui32Faults = R6_FAULT_NONE;
    safety_reset_stall_tracking();
    return(true);
}

/* Remote reset clears only ESTOP. Other latches require diagnosis/local F.
 * Never clear a driver latch merely because the bridge is currently asleep. */
bool safety_try_reset_estop(void)
{
    const r6_power_state_t *p=power_monitor_state();
    (void)p;
    safety_update();
    if((safety_faults() & ~R6_FAULT_ESTOP) != 0u) { return false; }
#if R6_CURRENT_SENSE_INSTALLED
    if(!p->bCurrentSampleValid || p->ui16CurrentMa[0]>R6_MOT_OVERCURRENT_MA ||
       p->ui16CurrentMa[1]>R6_MOT_OVERCURRENT_MA) { return false; }
#endif
#if R6_VOLTAGE_SENSE_INSTALLED
    if(!p->bVoltageSampleValid || p->bBatteryWarn || p->bBatteryCutoff ||
       !p->bMotorRailOk || !p->bLogicRailOk) { return false; }
#endif
    if(!motor_driver_clear_faults()) { return false; }
    g_ui32Faults &= ~R6_FAULT_ESTOP;
    safety_reset_stall_tracking();
    return true;
}

void
safety_update(void)
{
    const r6_power_state_t *psPower = power_monitor_state();
    uint8_t ui8I;
    uint32_t ui32Now = board_millis();
    bool bDriving = (motor_driver_get_duty(0) > 0u) ||
                    (motor_driver_get_duty(1) > 0u);

#if (!R6_VOLTAGE_SENSE_INSTALLED && !R6_CURRENT_SENSE_INSTALLED)
    (void)psPower;
    (void)bDriving;
#endif

    /* --- driver reported faults ------------------------------------------ */
    if(motor_driver_fault(0))
    {
        safety_trigger(R6_FAULT_LEFT_DRV);
    }
    if(motor_driver_fault(1))
    {
        safety_trigger(R6_FAULT_RIGHT_DRV);
    }

    /* --- optional ADC protections ---------------------------------------
     * The default v1.2.1 build has no voltage dividers and no verified IPROPI
     * wiring. Compile-time feature flags ensure floating ADC inputs cannot
     * create faults or be treated as valid measurements.
     */
#if R6_VOLTAGE_SENSE_INSTALLED
    if(bDriving && !psPower->bVoltageSampleValid)
    {
        safety_trigger(R6_FAULT_ADC_SAMPLE);
    }
    if(bDriving)
    {
        if(!psPower->bMotorRailOk)
        {
            safety_trigger(R6_FAULT_VMOTOR);
        }
        if(!psPower->bLogicRailOk)
        {
            safety_trigger(R6_FAULT_VLOGIC);
        }
        if(psPower->bBatteryCutoff)
        {
            safety_trigger(R6_FAULT_BAT_CRIT);
        }
    }
    if(psPower->bBatteryWarn)
    {
        g_ui32Faults |= R6_FAULT_BAT_LOW;
    }
    else
    {
        g_ui32Faults &= ~R6_FAULT_BAT_LOW;
    }
#endif

#if R6_CURRENT_SENSE_INSTALLED
    if(bDriving && !psPower->bCurrentSampleValid)
    {
        safety_trigger(R6_FAULT_ADC_SAMPLE);
    }
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        if((motor_driver_get_duty(ui8I) > 0u) &&
           (psPower->ui16CurrentMa[ui8I] > R6_MOT_OVERCURRENT_MA))
        {
            safety_trigger(R6_FAULT_OVERCURRENT);
        }
    }
#endif

    /* --- stall: only supervise a bridge after PWM is actually active ------- */
    for(ui8I = 0u; ui8I < R6_ENC_COUNT; ui8I++)
    {
        int32_t i32Counts = encoder_state(ui8I)->i32Position;
        uint16_t ui16Duty = motor_driver_get_duty(ui8I);
        bool bActiveDrive = motor_driver_is_driving(ui8I) &&
                            (ui16Duty >= R6_STALL_DUTY_MIN);

        if(!bActiveDrive)
        {
            /* Stop, brake, sleep, disarm, fault, startup wait and reversal
             * deadtime all disarm the timer and refresh the QEI baseline. */
            g_bStallTracking[ui8I] = false;
            g_i32LastCounts[ui8I] = i32Counts;
            g_ui32LastMoveMs[ui8I] = ui32Now;
            continue;
        }

        if(!g_bStallTracking[ui8I])
        {
            /* First safety tick after actual PWM activation: start a fresh
             * 500 ms window from the current encoder position. */
            g_bStallTracking[ui8I] = true;
            g_i32LastCounts[ui8I] = i32Counts;
            g_ui32LastMoveMs[ui8I] = ui32Now;
            continue;
        }

        if(i32Counts != g_i32LastCounts[ui8I])
        {
            g_i32LastCounts[ui8I] = i32Counts;
            g_ui32LastMoveMs[ui8I] = ui32Now;
            continue;
        }

        if((uint32_t)(ui32Now - g_ui32LastMoveMs[ui8I]) >=
           R6_STALL_WINDOW_MS)
        {
            uint32_t ui32NoMotionMs = ui32Now - g_ui32LastMoveMs[ui8I];
            uint32_t ui32Fault = (ui8I == 0u) ? R6_FAULT_STALL_LEFT
                                              : R6_FAULT_STALL_RIGHT;

            dbg_printf("STALL %s: duty=%u qei_pos=%d no_edge=%u ms\r\n",
                       (ui8I == 0u) ? "LEFT" : "RIGHT",
                       (unsigned int)ui16Duty, (int)i32Counts,
                       (unsigned int)ui32NoMotionMs);
            g_bStallTracking[ui8I] = false;
            safety_trigger(ui32Fault);
        }
    }
}
