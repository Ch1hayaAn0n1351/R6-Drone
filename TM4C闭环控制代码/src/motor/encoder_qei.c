/******************************************************************************
 * encoder_qei.c - QEI0 on PD6/PD7, QEI1 on PC5/PC6.
 *
 * Speed uses the modular position delta and actual elapsed milliseconds.
 * Each wheel uses its measured output-shaft CPR and vehicle-forward sign.
 * Both unfiltered speed and a 30 ms time-constant low-pass value are exposed.
 *
 * PD7 is the NMI pin on this part. Its GPIOCR commit bit is clear at reset, so
 * GPIOPinConfigure()/GPIOPinTypeQEI() writes to PD7 are dropped until the port
 * is unlocked. This is the single most common reason a TM4C QEI "does not
 * count", and the handover doc calls it out - encoder_init() handles it.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "inc/hw_qei.h"
#include "inc/hw_types.h"

#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/qei.h"
#include "driverlib/sysctl.h"

#include "board_config.h"
#include "bsp/board.h"
#include "motor/encoder_qei.h"

static r6_encoder_state_t g_sEnc[R6_ENC_COUNT];
static const float g_fCpr[2] = {R6_ENC_CPR_LEFT, R6_ENC_CPR_RIGHT};
static const int32_t g_i32Sign[2] = {R6_ENC_SIGN_LEFT, R6_ENC_SIGN_RIGHT};
static uint32_t g_ui32LastMs;
static uint32_t g_ui32SampleMs;

void
encoder_init(void)
{
    uint8_t ui8I;
    g_ui32LastMs = board_millis();
    g_ui32SampleMs = R6_CTRL_PERIOD_MS;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_QEI0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_QEI1);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOC) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOD) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_QEI0) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_QEI1))
    {
    }

    /* Unlock PD7 (NMI) before touching its mux. */
    board_gpio_unlock(GPIO_PORTD_BASE, GPIO_PIN_7);

    GPIOPinConfigure(R6_ENC0_CFG_A);
    GPIOPinConfigure(R6_ENC0_CFG_B);
    GPIOPinTypeQEI(GPIO_PORTD_BASE, GPIO_PIN_6 | GPIO_PIN_7);

    GPIOPinConfigure(R6_ENC1_CFG_A);
    GPIOPinConfigure(R6_ENC1_CFG_B);
    GPIOPinTypeQEI(GPIO_PORTC_BASE, GPIO_PIN_5 | GPIO_PIN_6);

    /* Quadrature A/B, count on both edges, no index reset, free running. */
    QEIConfigure(QEI0_BASE, (QEI_CONFIG_CAPTURE_A_B | QEI_CONFIG_NO_RESET |
                             QEI_CONFIG_QUADRATURE | QEI_CONFIG_NO_SWAP),
                 0xFFFFFFFFu);
    QEIConfigure(QEI1_BASE, (QEI_CONFIG_CAPTURE_A_B | QEI_CONFIG_NO_RESET |
                             QEI_CONFIG_QUADRATURE | QEI_CONFIG_NO_SWAP),
                 0xFFFFFFFFu);

    /* Enable TM4C123 hardware digital input glitch filter (FILTCNT=15 -> 17
     * SysClk cycles = ~212.5 ns @ 80 MHz) to reject 20 kHz PWM switching
     * spikes while passing normal encoder edges cleanly. */
    HWREG(QEI0_BASE + QEI_O_CTL) =
        (HWREG(QEI0_BASE + QEI_O_CTL) & ~QEI_CTL_FILTCNT_M) |
        QEI_CTL_FILTEN | (15u << QEI_CTL_FILTCNT_S);
    HWREG(QEI1_BASE + QEI_O_CTL) =
        (HWREG(QEI1_BASE + QEI_O_CTL) & ~QEI_CTL_FILTCNT_M) |
        QEI_CTL_FILTEN | (15u << QEI_CTL_FILTCNT_S);

    QEIPositionSet(QEI0_BASE, 0);
    QEIPositionSet(QEI1_BASE, 0);
    QEIEnable(QEI0_BASE);
    QEIEnable(QEI1_BASE);

    for(ui8I = 0; ui8I < R6_ENC_COUNT; ui8I++)
    {
        g_sEnc[ui8I].i32Position = 0;
        g_sEnc[ui8I].i32Delta = 0;
        g_sEnc[ui8I].i32CountsPerSec = 0;
        g_sEnc[ui8I].fSpeedRpm = 0.0f;
        g_sEnc[ui8I].fInstantRpm = 0.0f;
        g_sEnc[ui8I].bCalibrated = true;
    }
}

void
encoder_update(void)
{
    static const uint32_t ui32Base[R6_ENC_COUNT] = { QEI0_BASE, QEI1_BASE };
    uint8_t ui8I;
    uint32_t now = board_millis();
    uint32_t dt = now - g_ui32LastMs;
    if(dt == 0u) { return; }
    g_ui32LastMs = now;
    g_ui32SampleMs = dt;
    for(ui8I = 0; ui8I < R6_ENC_COUNT; ui8I++)
    {
        r6_encoder_state_t *e = &g_sEnc[ui8I];
        uint32_t pos = QEIPositionGet(ui32Base[ui8I]);
        /* Unsigned subtraction first: avoid signed-overflow UB at rollover.
         * Convert modular difference explicitly, including INT32_MIN. */
        uint32_t ud = pos - (uint32_t)e->i32Position;
        int32_t delta = (ud <= 0x7fffffffu) ? (int32_t)ud
                          : (-1 - (int32_t)(0xffffffffu - ud));
        float cps = (float)delta * (1000.0f / (float)dt);
        e->i32Position = (pos <= 0x7fffffffu) ? (int32_t)pos
                          : (-1 - (int32_t)(0xffffffffu - pos));
        e->i32Delta = delta;
        /* Raw diagnostic counts/s retain their original electrical sign. */
        e->i32CountsPerSec = (cps > 2147483520.0f) ? 2147483647
                            : ((cps < -2147483520.0f) ? (-2147483647 - 1) : (int32_t)cps);
        e->fInstantRpm = cps * 60.0f * (float)g_i32Sign[ui8I] / g_fCpr[ui8I];
        e->fSpeedRpm += ((float)dt / (R6_SPEED_FILTER_TAU_MS + (float)dt)) *
                       (e->fInstantRpm - e->fSpeedRpm);
        e->bCalibrated = true;
    }
}

uint32_t encoder_sample_ms(void) { return g_ui32SampleMs; }
float encoder_get_cpr(uint8_t m) { return g_fCpr[m & 1u]; }
int32_t encoder_get_sign(uint8_t m) { return g_i32Sign[m & 1u]; }

const r6_encoder_state_t *
encoder_state(uint8_t ui8Motor)
{
    return(&g_sEnc[ui8Motor & 1u]);
}

void
encoder_reset(void)
{
    uint8_t ui8I;

    g_ui32LastMs = board_millis();
    g_ui32SampleMs = R6_CTRL_PERIOD_MS;
    QEIPositionSet(QEI0_BASE, 0);
    QEIPositionSet(QEI1_BASE, 0);
    for(ui8I = 0; ui8I < R6_ENC_COUNT; ui8I++)
    {
        g_sEnc[ui8I].i32Position = 0;
        g_sEnc[ui8I].i32Delta = 0;
        g_sEnc[ui8I].i32CountsPerSec = 0;
        g_sEnc[ui8I].fSpeedRpm = 0.0f;
        g_sEnc[ui8I].fInstantRpm = 0.0f;
    }
}
