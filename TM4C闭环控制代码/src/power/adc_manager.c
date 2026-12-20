/******************************************************************************
 * adc_manager.c - optional ADC0 sequences for voltage dividers and IPROPI.
 *
 * Clocking note: on TM4C123 the ADC clock is *not* configurable from software.
 * With the PLL running it is derived as PLL / 25 = 16 MHz by default (SPMS377
 * 13.3.3), which is what the ADC wants. TivaWare 2.0.1 exposes no
 * ADCClockConfigSet() and none is needed at 80 MHz.
 *
 * Analog pins are selected with GPIOPinTypeADC(), which sets AMSEL and clears
 * DEN. AIN10/AIN11 are PB4/PB5 - the same pins the PWM uses. Do not add those
 * two to the analog set or the motors stop.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "inc/hw_types.h"

#include "driverlib/adc.h"
#include "driverlib/gpio.h"
#include "driverlib/sysctl.h"

#include "board_config.h"
#include "bsp/board.h"
#include "power/adc_manager.h"

/* Bounded sequencer helpers are compiled only when a sensor is installed. */
#if (R6_VOLTAGE_SENSE_INSTALLED || R6_CURRENT_SENSE_INSTALLED)
#define R6_ADC_FILTER_LEN       8u
#define R6_ADC_WAIT_TIMEOUT_MS  5u
#define R6_ADC_WAIT_SPIN_LIMIT  500000u

static bool
adc_wait_idle(void)
{
    uint32_t ui32Start = board_millis();
    uint32_t ui32Guard = R6_ADC_WAIT_SPIN_LIMIT;

    while(ADCBusy(R6_ADC_BASE))
    {
        if(board_elapsed(ui32Start, R6_ADC_WAIT_TIMEOUT_MS) ||
           (ui32Guard == 0u))
        {
            return(false);
        }
        ui32Guard--;
    }
    return(true);
}

static bool
adc_wait_sequence(uint32_t ui32Seq)
{
    uint32_t ui32Start = board_millis();
    uint32_t ui32Guard = R6_ADC_WAIT_SPIN_LIMIT;

    while(!ADCIntStatus(R6_ADC_BASE, ui32Seq, false))
    {
        if(board_elapsed(ui32Start, R6_ADC_WAIT_TIMEOUT_MS) ||
           (ui32Guard == 0u))
        {
            return(false);
        }
        ui32Guard--;
    }
    return(true);
}

static void
adc_flush_sequence(uint32_t ui32Seq)
{
    uint32_t ui32Discard[8];

    /* Drain any partial/stale FIFO entries left by a previous failed sample. */
    (void)ADCSequenceDataGet(R6_ADC_BASE, ui32Seq, ui32Discard);
    ADCSequenceOverflowClear(R6_ADC_BASE, ui32Seq);
    ADCSequenceUnderflowClear(R6_ADC_BASE, ui32Seq);
    ADCIntClear(R6_ADC_BASE, ui32Seq);
}

static bool
adc_read_sequence(uint32_t ui32Seq, uint32_t ui32Expected,
                  uint32_t *pui32Buffer)
{
    int32_t i32Count;
    bool bOverflow;
    bool bUnderflow;

    /* A new processor trigger is ignored while the ADC is still converting. */
    if(!adc_wait_idle())
    {
        return(false);
    }

    adc_flush_sequence(ui32Seq);
    ADCProcessorTrigger(R6_ADC_BASE, ui32Seq);

    /* IE is configured only on the final step, so this flag means the entire
     * multi-channel sequence has completed, not merely its first conversion. */
    if(!adc_wait_sequence(ui32Seq))
    {
        /* Let any in-flight conversion finish before draining the FIFO. */
        if(adc_wait_idle())
        {
            adc_flush_sequence(ui32Seq);
        }
        return(false);
    }

    bOverflow = (ADCSequenceOverflow(R6_ADC_BASE, ui32Seq) != 0);
    bUnderflow = (ADCSequenceUnderflow(R6_ADC_BASE, ui32Seq) != 0);
    i32Count = ADCSequenceDataGet(R6_ADC_BASE, ui32Seq, pui32Buffer);
    ADCIntClear(R6_ADC_BASE, ui32Seq);

    if(bOverflow)
    {
        ADCSequenceOverflowClear(R6_ADC_BASE, ui32Seq);
    }
    if(bUnderflow)
    {
        ADCSequenceUnderflowClear(R6_ADC_BASE, ui32Seq);
    }

    return(!bOverflow && !bUnderflow &&
           (i32Count == (int32_t)ui32Expected));
}
#endif /* any ADC sensing installed */

#if R6_VOLTAGE_SENSE_INSTALLED
static uint16_t g_ui16VoltFilt[R6_ADC_VOLT_CHANNELS];
static uint8_t  g_ui8FiltFill = 0u;
#endif

void
adc_manager_init(void)
{
#if (R6_VOLTAGE_SENSE_INSTALLED || R6_CURRENT_SENSE_INSTALLED)
    uint32_t ui32I;

#if R6_VOLTAGE_SENSE_INSTALLED
    uint32_t ui32Channels[R6_ADC_VOLT_CHANNELS] =
    {
        R6_ADC_CH_BATTERY, R6_ADC_CH_VMOTOR, R6_ADC_CH_VLOGIC
    };
#endif
#if R6_CURRENT_SENSE_INSTALLED
    uint32_t ui32Currents[R6_ADC_CURR_CHANNELS] =
    {
        R6_ADC_CH_IPROPI_L, R6_ADC_CH_IPROPI_R
    };
#endif

    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOD) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE))
    {
    }

#if R6_VOLTAGE_SENSE_INSTALLED
    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4);
    ADCSequenceDisable(R6_ADC_BASE, R6_ADC_SEQ_VOLT);
    ADCSequenceConfigure(R6_ADC_BASE, R6_ADC_SEQ_VOLT, ADC_TRIGGER_PROCESSOR, 0);
    for(ui32I = 0u; ui32I < R6_ADC_VOLT_CHANNELS; ui32I++)
    {
        uint32_t ui32Ctl = ui32Channels[ui32I];
        if(ui32I == (R6_ADC_VOLT_CHANNELS - 1u))
        {
            ui32Ctl |= ADC_CTL_IE | ADC_CTL_END;
        }
        ADCSequenceStepConfigure(R6_ADC_BASE, R6_ADC_SEQ_VOLT, ui32I, ui32Ctl);
    }
    ADCSequenceEnable(R6_ADC_BASE, R6_ADC_SEQ_VOLT);

    for(ui32I = 0u; ui32I < R6_ADC_VOLT_CHANNELS; ui32I++)
    {
        g_ui16VoltFilt[ui32I] = 0u;
    }
    g_ui8FiltFill = 0u;
#endif

#if R6_CURRENT_SENSE_INSTALLED
    GPIOPinTypeADC(GPIO_PORTD_BASE, GPIO_PIN_2 | GPIO_PIN_3);
    ADCSequenceDisable(R6_ADC_BASE, R6_ADC_SEQ_CURR);
    ADCSequenceConfigure(R6_ADC_BASE, R6_ADC_SEQ_CURR, ADC_TRIGGER_PROCESSOR, 0);
    for(ui32I = 0u; ui32I < R6_ADC_CURR_CHANNELS; ui32I++)
    {
        uint32_t ui32Ctl = ui32Currents[ui32I];
        if(ui32I == (R6_ADC_CURR_CHANNELS - 1u))
        {
            ui32Ctl |= ADC_CTL_IE | ADC_CTL_END;
        }
        ADCSequenceStepConfigure(R6_ADC_BASE, R6_ADC_SEQ_CURR, ui32I, ui32Ctl);
    }
    ADCSequenceEnable(R6_ADC_BASE, R6_ADC_SEQ_CURR);
#endif
#else
    /* v1.2.1 default: no voltage dividers or confirmed IPROPI connections. */
#endif
}

#if (R6_VOLTAGE_SENSE_INSTALLED || R6_CURRENT_SENSE_INSTALLED)
static uint16_t
adc_raw_to_mv(uint16_t ui16Raw)
{
    return((uint16_t)(((uint32_t)ui16Raw * R6_ADC_VREF_MV) / R6_ADC_FULL_SCALE));
}
#endif

bool
adc_manager_sample_voltages(uint16_t *pui16Raw, uint16_t *pui16Mv)
{
#if R6_VOLTAGE_SENSE_INSTALLED
    uint32_t ui32Buf[8] = {0u};
    uint32_t ui32I;

    if((pui16Raw == 0) || (pui16Mv == 0))
    {
        return(false);
    }
    if(!adc_read_sequence(R6_ADC_SEQ_VOLT, R6_ADC_VOLT_CHANNELS, ui32Buf))
    {
        return(false);
    }
    if(g_ui8FiltFill < R6_ADC_FILTER_LEN)
    {
        g_ui8FiltFill++;
    }
    for(ui32I = 0u; ui32I < R6_ADC_VOLT_CHANNELS; ui32I++)
    {
        uint32_t ui32Raw = ui32Buf[ui32I] & 0x0FFFu;
        uint32_t ui32Sum = ((uint32_t)g_ui16VoltFilt[ui32I] *
                            (g_ui8FiltFill - 1u)) + ui32Raw;
        g_ui16VoltFilt[ui32I] = (uint16_t)(ui32Sum / g_ui8FiltFill);
        pui16Raw[ui32I] = (uint16_t)ui32Raw;
        pui16Mv[ui32I] = adc_raw_to_mv(g_ui16VoltFilt[ui32I]);
    }
    return(true);
#else
    (void)pui16Raw;
    (void)pui16Mv;
    return(false);
#endif
}

bool
adc_manager_sample_currents(uint16_t *pui16Raw, uint16_t *pui16Mv)
{
#if R6_CURRENT_SENSE_INSTALLED
    uint32_t ui32Buf[8] = {0u};
    uint32_t ui32I;

    if((pui16Raw == 0) || (pui16Mv == 0))
    {
        return(false);
    }
    if(!adc_read_sequence(R6_ADC_SEQ_CURR, R6_ADC_CURR_CHANNELS, ui32Buf))
    {
        return(false);
    }
    for(ui32I = 0u; ui32I < R6_ADC_CURR_CHANNELS; ui32I++)
    {
        pui16Raw[ui32I] = (uint16_t)(ui32Buf[ui32I] & 0x0FFFu);
        pui16Mv[ui32I] = adc_raw_to_mv(pui16Raw[ui32I]);
    }
    return(true);
#else
    (void)pui16Raw;
    (void)pui16Mv;
    return(false);
#endif
}
