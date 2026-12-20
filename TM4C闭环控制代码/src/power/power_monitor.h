/******************************************************************************
 * power_monitor.h - optional voltage/current ADC sensing state.
 *****************************************************************************/

#ifndef POWER_POWER_MONITOR_H
#define POWER_POWER_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    bool     bVoltageSenseInstalled;
    bool     bCurrentSenseInstalled;
    uint16_t ui16BatteryAdcMv;     /* valid only when voltage sensing is installed */
    uint16_t ui16BatteryMv;        /* N/A when voltage sensing is disabled */
    uint16_t ui16MotorMv;          /* N/A when voltage sensing is disabled */
    uint16_t ui16LogicMv;          /* N/A when voltage sensing is disabled */
    uint16_t ui16IpropiMv[2];      /* N/A when current sensing is disabled */
    uint16_t ui16CurrentMa[2];      /* N/A when current sensing is disabled */
    uint16_t ui16VoltageRaw[3];  /* last complete BAT / 6V / 5V ADC samples */
    uint16_t ui16CurrentRaw[2];  /* last complete left / right IPROPI samples */
    uint32_t ui32VoltageMs;
    uint32_t ui32CurrentMs;
    uint32_t ui32VoltageSampleErrors;
    uint32_t ui32CurrentSampleErrors;
    bool     bVoltageSampleValid;   /* false when not installed */
    bool     bCurrentSampleValid;   /* false when not installed */
    bool     bBatteryWarn;
    bool     bBatteryCutoff;
    bool     bMotorRailOk;
    bool     bLogicRailOk;
} r6_power_state_t;

void power_monitor_init(void);

/* Optional 10 Hz voltage-sense update; no-op when not installed. */
void power_monitor_update_voltages(void);

/* Optional 100 Hz IPROPI update; no-op when not installed. */
void power_monitor_update_currents(void);

const r6_power_state_t *power_monitor_state(void);

/* Divider helper, exposed so the host-side unit test can check the same math. */
uint16_t power_divider_to_input_mv(uint16_t ui16AdcMv, uint32_t ui32Rtop,
                                   uint32_t ui32Rbot);

#endif /* POWER_POWER_MONITOR_H */
