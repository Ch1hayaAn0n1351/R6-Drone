/******************************************************************************
 * adc_manager.h - ADC0 sampling of the three supply rails and two IPROPI pins.
 *****************************************************************************/

#ifndef POWER_ADC_MANAGER_H
#define POWER_ADC_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

#define R6_ADC_VOLT_CHANNELS    3u      /* battery, 6 V motor, 5 V logic */
#define R6_ADC_CURR_CHANNELS    2u      /* left / right IPROPI          */

void adc_manager_init(void);

/* Optional sensing APIs. In v1.2.1 both features are disabled by default and
 * these calls return false without touching floating ADC pins. When enabled,
 * they wait for the complete sequencer conversion and verify the FIFO count;
 * they return false on timeout, overflow or an incomplete FIFO;
 * output arrays are valid only when the function returns true. Do not call from
 * an interrupt. */
bool adc_manager_sample_voltages(uint16_t *pui16Raw, uint16_t *pui16Mv);
bool adc_manager_sample_currents(uint16_t *pui16Raw, uint16_t *pui16Mv);

#endif /* POWER_ADC_MANAGER_H */
