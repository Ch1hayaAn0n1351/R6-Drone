/******************************************************************************
 * power_monitor.c - optional ADC-based voltage/current sensing.
 *
 * v1.2.1 default hardware configuration has NO battery/6 V/5 V divider
 * circuits and no confirmed IPROPI ADC wiring. Both sensing features are
 * therefore disabled by compile-time flags in board_config.h.
 *
 * Disabled sensors are explicitly reported as NOT INSTALLED. Their floating
 * ADC pin values are never converted, consumed by safety logic, or presented
 * as measured engineering values. The ADC implementation remains available
 * for a later hardware revision by changing the feature flags only after the
 * corresponding circuits are physically installed and verified.
 ******************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"
#include "bsp/board.h"
#include "power/adc_manager.h"
#include "power/power_monitor.h"

static r6_power_state_t g_sPower;

uint16_t
power_divider_to_input_mv(uint16_t ui16AdcMv, uint32_t ui32Rtop,
                          uint32_t ui32Rbot)
{
    uint32_t ui32Mv;

    if(ui32Rbot == 0u)
    {
        return(0u);
    }
    ui32Mv = ((uint32_t)ui16AdcMv * (ui32Rtop + ui32Rbot)) / ui32Rbot;
    if(ui32Mv > 0xFFFFu)
    {
        ui32Mv = 0xFFFFu;
    }
    return((uint16_t)ui32Mv);
}

void
power_monitor_init(void)
{
    uint8_t ui8I;

    g_sPower.bVoltageSenseInstalled = (R6_VOLTAGE_SENSE_INSTALLED != 0u);
    g_sPower.bCurrentSenseInstalled = (R6_CURRENT_SENSE_INSTALLED != 0u);

    g_sPower.ui16BatteryAdcMv = 0u;
    g_sPower.ui16BatteryMv = 0u;
    g_sPower.ui16MotorMv = 0u;
    g_sPower.ui16LogicMv = 0u;
    g_sPower.ui32VoltageMs = 0u;
    g_sPower.ui32CurrentMs = 0u;
    g_sPower.ui32VoltageSampleErrors = 0u;
    g_sPower.ui32CurrentSampleErrors = 0u;
    g_sPower.bVoltageSampleValid = false;
    g_sPower.bCurrentSampleValid = false;

    /* No installed voltage sensor means no voltage-derived warning or cutoff.
     * Keep these false; safety code also compile-time gates every consumer. */
    g_sPower.bBatteryWarn = false;
    g_sPower.bBatteryCutoff = false;
    g_sPower.bMotorRailOk = false;
    g_sPower.bLogicRailOk = false;

    for(ui8I = 0u; ui8I < 2u; ui8I++)
    {
        g_sPower.ui16IpropiMv[ui8I] = 0u;
        g_sPower.ui16CurrentMa[ui8I] = 0u;
        g_sPower.ui16CurrentRaw[ui8I] = 0u;
    }
    for(ui8I = 0u; ui8I < 3u; ui8I++)
    {
        g_sPower.ui16VoltageRaw[ui8I] = 0u;
    }
}

void
power_monitor_update_voltages(void)
{
#if R6_VOLTAGE_SENSE_INSTALLED
    uint16_t ui16Raw[R6_ADC_VOLT_CHANNELS];
    uint16_t ui16Mv[R6_ADC_VOLT_CHANNELS];

    if(!adc_manager_sample_voltages(ui16Raw, ui16Mv))
    {
        g_sPower.bVoltageSampleValid = false;
        g_sPower.ui32VoltageSampleErrors++;
        g_sPower.bBatteryWarn = true;
        g_sPower.bBatteryCutoff = true;
        g_sPower.bMotorRailOk = false;
        g_sPower.bLogicRailOk = false;
        return;
    }

    g_sPower.bVoltageSampleValid = true;
    g_sPower.ui16VoltageRaw[0] = ui16Raw[0];
    g_sPower.ui16VoltageRaw[1] = ui16Raw[1];
    g_sPower.ui16VoltageRaw[2] = ui16Raw[2];
    g_sPower.ui16BatteryAdcMv = ui16Mv[0];
    g_sPower.ui16BatteryMv = power_divider_to_input_mv(ui16Mv[0],
                                                       R6_DIV_BAT_RTOP,
                                                       R6_DIV_BAT_RBOT);
    g_sPower.ui16MotorMv = power_divider_to_input_mv(ui16Mv[1],
                                                     R6_DIV_VMOT_RTOP,
                                                     R6_DIV_VMOT_RBOT);
    g_sPower.ui16LogicMv = power_divider_to_input_mv(ui16Mv[2],
                                                     R6_DIV_VLOG_RTOP,
                                                     R6_DIV_VLOG_RBOT);

    g_sPower.bBatteryWarn = (g_sPower.ui16BatteryMv < R6_BAT_WARN_MV);

    if(g_sPower.ui16BatteryMv < R6_BAT_CUTOFF_MV)
    {
        g_sPower.bBatteryCutoff = true;
    }
    else if(g_sPower.ui16BatteryMv > R6_BAT_RECOVER_MV)
    {
        g_sPower.bBatteryCutoff = false;
    }

    g_sPower.bMotorRailOk = (g_sPower.ui16MotorMv >= R6_VMOT_MIN_MV) &&
                            (g_sPower.ui16MotorMv <= R6_VMOT_MAX_MV);
    g_sPower.bLogicRailOk = (g_sPower.ui16LogicMv >= R6_VLOG_MIN_MV) &&
                            (g_sPower.ui16LogicMv <= R6_VLOG_MAX_MV);
    g_sPower.ui32VoltageMs = board_millis();
#else
    /* Deliberately do not sample floating PE2/PE3/PE4 inputs. */
    g_sPower.bVoltageSampleValid = false;
    g_sPower.bBatteryWarn = false;
    g_sPower.bBatteryCutoff = false;
    g_sPower.ui16BatteryAdcMv = 0u;
    g_sPower.ui16BatteryMv = 0u;
    g_sPower.ui16MotorMv = 0u;
    g_sPower.ui16LogicMv = 0u;
#endif
}

void
power_monitor_update_currents(void)
{
#if R6_CURRENT_SENSE_INSTALLED
    uint16_t ui16Raw[R6_ADC_CURR_CHANNELS];
    uint16_t ui16Mv[R6_ADC_CURR_CHANNELS];
    uint8_t ui8I;

    if(!adc_manager_sample_currents(ui16Raw, ui16Mv))
    {
        g_sPower.bCurrentSampleValid = false;
        g_sPower.ui32CurrentSampleErrors++;
        return;
    }

    g_sPower.bCurrentSampleValid = true;
    g_sPower.ui32CurrentMs = board_millis();

    for(ui8I = 0u; ui8I < 2u; ui8I++)
    {
        uint32_t ui32Den;
        uint32_t ui32Ma;

        g_sPower.ui16CurrentRaw[ui8I] = ui16Raw[ui8I];
        g_sPower.ui16IpropiMv[ui8I] = ui16Mv[ui8I];

        if((R6_IPROPI_R_OHMS != 0u) && (R6_IPROPI_UA_PER_A != 0u))
        {
            ui32Den = R6_IPROPI_R_OHMS * R6_IPROPI_UA_PER_A;
            ui32Ma = ((uint32_t)ui16Mv[ui8I] * 1000000u) / ui32Den;
            g_sPower.ui16CurrentMa[ui8I] =
                (ui32Ma > 0xFFFFu) ? 0xFFFFu : (uint16_t)ui32Ma;
        }
        else
        {
            g_sPower.ui16CurrentMa[ui8I] = 0u;
        }
    }
#else
    /* Do not interpret floating PD2/PD3 inputs as motor current. */
    g_sPower.bCurrentSampleValid = false;
    g_sPower.ui16CurrentMa[0] = 0u;
    g_sPower.ui16CurrentMa[1] = 0u;
    g_sPower.ui16IpropiMv[0] = 0u;
    g_sPower.ui16IpropiMv[1] = 0u;
    g_sPower.ui16CurrentRaw[0] = 0u;
    g_sPower.ui16CurrentRaw[1] = 0u;
#endif
}

const r6_power_state_t *
power_monitor_state(void)
{
    return(&g_sPower);
}
