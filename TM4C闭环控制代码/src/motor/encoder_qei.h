/******************************************************************************
 * encoder_qei.h - two hardware quadrature decoders and speed estimation.
 *****************************************************************************/

#ifndef MOTOR_ENCODER_QEI_H
#define MOTOR_ENCODER_QEI_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    int32_t  i32Position;      /* raw QEI position, free running        */
    int32_t  i32Delta;         /* signed counts since the last update   */
    int32_t  i32CountsPerSec;  /* |delta| / dt, signed                 */
    float    fSpeedRpm;        /* signed, 0.0 while CPR is uncalibrated */
    float    fInstantRpm;      /* unfiltered vehicle-forward RPM */
    bool     bCalibrated;
} r6_encoder_state_t;

void  encoder_init(void);

/* Call every control period (R6_CTRL_PERIOD_MS). */
void  encoder_update(void);

const r6_encoder_state_t *encoder_state(uint8_t ui8Motor);

/* Immutable Phase 2 medians and feedback signs, independent of PH mapping. */
float    encoder_get_cpr(uint8_t motor);
int32_t  encoder_get_sign(uint8_t motor);
uint32_t encoder_sample_ms(void);

/* Drop the accumulated delta (after a manual shaft calibration run). */
void  encoder_reset(void);

#endif /* MOTOR_ENCODER_QEI_H */
