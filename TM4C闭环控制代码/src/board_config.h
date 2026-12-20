/******************************************************************************
 * board_config.h - single source of truth for every pin and constant of the
 * R6 Drone main controller (TM4C123GH6PM / EK-TM4C123GXL).
 *
 * Everything here is cross-checked against two documents that ship with this
 * project (see datasheets/):
 *   [UG]  SPMU296  EK-TM4C123GXL LaunchPad user guide, tables 2-3..2-6
 *                  (which MCU pin is on which booster header pin)
 *   [DS]  SPMS377  TM4C123GH6PM datasheet, table 13-1 (ADC AINn -> pin)
 *                  and the pin mux tables (alternate function numbers)
 * and against TivaWare's driverlib/pin_map.h for the GPIOPinConfigure() codes.
 *
 * Changing a pin here MUST be followed by updating docs/01-pin-assignment.md.
 * Do not put a pin number in a .c file.
 *****************************************************************************/

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "driverlib/pwm.h"
#include "driverlib/adc.h"

/*============================================================================*/
/* System                                                                     */
/*============================================================================*/

#define R6_SYSCLK_HZ            80000000u
#define R6_APP_VERSION          "1.3.3"

/*============================================================================*/
/* Motor driver: 2 x DRV8874 in PWM mode.                                    */
/*                                                                            */
/* Behavioural reference is the user's hardware-validated R6_Lab/main.c:      */
/*   EN/IN1 = PWM, PH/IN2 = GPIO; base forward = PH high on left.             */
/*   The mirrored right motor uses R6_M1_DIR_INVERT to reverse its PH level.  */
/*   EN PWM polarity is complemented for PH high so both directions have the */
/*   same effective drive-permille command.                                   */
/*                                                                            */
/* PMODE is not driven by the TM4C. This firmware assumes the purchased       */
/* module PCB straps PMODE high (PWM mode), as required by the validated      */
/* R6_Lab behaviour. Confirm the module's PMODE strap if the board is changed.*/
/* Normal stop uses PWM-mode active brake (PH=1, EN=1, nSLEEP=1); emergency   */
/* stop pulls nSLEEP low to force the bridge into Hi-Z.                       */
/*============================================================================*/

/* PB4 = M0PWM2, PWM0 generator 1, output 2   [UG 1.07] */
/* PB5 = M0PWM3, PWM0 generator 1, output 3   [UG 1.02] */
#define R6_PWM_BASE             PWM0_BASE
#define R6_PWM_GEN              PWM_GEN_1
#define R6_PWM_OUT_L            PWM_OUT_2
#define R6_PWM_OUT_R            PWM_OUT_3
#define R6_PWM_OUT_BITS         (PWM_OUT_2_BIT | PWM_OUT_3_BIT)

#define R6_PWM_FREQ_HZ          20000u
/* TivaWare PWMGenPeriodSet() halves this value internally in UP_DOWN mode;
 * the resulting full up/down period is this value, so 4000 gives 20 kHz at
 * an 80 MHz PWM clock. This matches R6_Lab/main.c. */
#define R6_PWM_PERIOD_COUNTS    (R6_SYSCLK_HZ / R6_PWM_FREQ_HZ)
#define R6_PWM_DUTY_MAX         1000u   /* per-mille, 0..1000 */

/* DRV8874 timing (datasheet electrical characteristics). */
#define R6_DRV_T_WAKE_MS        1u      /* nSLEEP high -> active            */
#define R6_DRV_T_SLEEP_MS       1u      /* nSLEEP low  -> sleep             */
#define R6_DRV_FAULT_SETTLE_MS  2u      /* nFAULT continuous-low filter     */
#define R6_MOTOR_START_DELAY_MS 120u    /* validated R6_Lab pre-start delay  */
#define R6_DRIVER_SETUP_DELAY_MS 2u     /* PH/PWM setup before wake          */
#define R6_DRIVER_WAKE_DELAY_MS  2u     /* delay after nSLEEP rises          */

/* Left driver  (motor 0) */
#define R6_M0_PWM_PORT          GPIO_PORTB_BASE
#define R6_M0_PWM_PIN           GPIO_PIN_4      /* J1.7  M0PWM2 / AIN10 */
#define R6_M0_PWM_CFG           GPIO_PB4_M0PWM2
#define R6_M0_DIR_PORT          GPIO_PORTA_BASE
#define R6_M0_DIR_PIN           GPIO_PIN_2      /* J2.10 -> PH/IN2      */
#define R6_M0_NSLP_PORT         GPIO_PORTA_BASE
#define R6_M0_NSLP_PIN          GPIO_PIN_4      /* J2.8  -> nSLEEP      */
#define R6_M0_FLT_PORT          GPIO_PORTB_BASE
#define R6_M0_FLT_PIN           GPIO_PIN_2      /* J2.2  -> nFAULT      */

/* Right driver (motor 1) */
#define R6_M1_PWM_PORT          GPIO_PORTB_BASE
#define R6_M1_PWM_PIN           GPIO_PIN_5      /* J1.2  M0PWM3 / AIN11 */
#define R6_M1_PWM_CFG           GPIO_PB5_M0PWM3
#define R6_M1_DIR_PORT          GPIO_PORTA_BASE
#define R6_M1_DIR_PIN           GPIO_PIN_3      /* J2.9  -> PH/IN2      */
#define R6_M1_NSLP_PORT         GPIO_PORTA_BASE
#define R6_M1_NSLP_PIN          GPIO_PIN_5      /* J1.8  -> nSLEEP      */
#define R6_M1_FLT_PORT          GPIO_PORTB_BASE
#define R6_M1_FLT_PIN           GPIO_PIN_3      /* J4.3  -> nFAULT      */

/* Phase-3 bench evidence (2026-12-07) established the actual vehicle-forward
 * mapping with the installed motors, leads and QEI wiring:
 *   logical + -> PH low on BOTH bridges.
 * Keep the measured encoder signs unchanged: left +1, right -1.
 * This is a per-assembly electrical mapping, not a statement that both motor
 * shafts rotate in the same physical direction.
 */
#define R6_M0_DIR_INVERT        1u
#define R6_M1_DIR_INVERT        1u

/*============================================================================*/
/* Encoders: 2 x hardware QEI (quadrature, A/B only, no index)                */
/*                                                                            */
/* PD7 is the NMI pin: it must be unlocked through GPIOLOCK/GPIOCR before the */
/* QEI mux is written, otherwise the write is silently ignored and the encoder */
/* never counts. encoder_qei.c does that explicitly.                          */
/*============================================================================*/

/* QEI0: PD6 = PhA0 (J4.8), PD7 = PhB0 (J4.9, NMI) */
#define R6_ENC0_CFG_A           GPIO_PD6_PHA0
#define R6_ENC0_CFG_B           GPIO_PD7_PHB0

/* QEI1: PC5 = PhA1 (J4.5), PC6 = PhB1 (J4.6) */
#define R6_ENC1_CFG_A           GPIO_PC5_PHA1
#define R6_ENC1_CFG_B           GPIO_PC6_PHB1

#define R6_ENC_COUNT            2u

/* Phase 2 measured MEDIANS, counts per gearbox OUTPUT-shaft revolution.
 * Raw QEI remains untouched; speed is normalized to vehicle-forward once. */
#define R6_ENC_CPR_LEFT         4342.3f
#define R6_ENC_CPR_RIGHT        4350.1f
#define R6_ENC_SIGN_LEFT        (-1)
#define R6_ENC_SIGN_RIGHT       1
#define R6_SPEED_FILTER_TAU_MS  30.0f
#define R6_PC_TIMEOUT_MS        750u
#define R6_CTRL_MAX_GAP_MS      50u

/*============================================================================*/
/* Optional ADC sensing                                                       */
/*                                                                            */
/* Scheme B hardware decision: no battery/6 V/5 V divider circuits are fitted. */
/* Therefore voltage sensing is disabled and floating ADC inputs must never  */
/* be used for motor permission, warnings, faults or telemetry values.        */
/*                                                                            */
/* IPROPI wiring/resistor values have also not been confirmed on the actual  */
/* modules. Current sensing is therefore disabled by default. Re-enable only */
/* after verifying both IPROPI outputs, their resistors and MCU connections.  */
/*                                                                            */
/* The ADC implementation and scaling constants remain available for a      */
/* future hardware revision.                                                  */
/*============================================================================*/

#define R6_VOLTAGE_SENSE_INSTALLED  0u
#define R6_CURRENT_SENSE_INSTALLED  0u

#define R6_ADC_BASE             ADC0_BASE
#define R6_ADC_SEQ_VOLT         0u      /* SS0: battery, 6 V, 5 V          */
#define R6_ADC_SEQ_CURR         1u      /* SS1: left/right IPROPI          */

#define R6_ADC_CH_BATTERY       ADC_CTL_CH1     /* PE2  J3.8  AIN1 */
#define R6_ADC_CH_VMOTOR        ADC_CTL_CH0     /* PE3  J3.9  AIN0 */
#define R6_ADC_CH_VLOGIC        ADC_CTL_CH9     /* PE4  J1.5  AIN9 */
#define R6_ADC_CH_IPROPI_L      ADC_CTL_CH5     /* PD2  J3.5  AIN5 */
#define R6_ADC_CH_IPROPI_R      ADC_CTL_CH4     /* PD3  J3.6  AIN4 */

#define R6_ADC_FULL_SCALE       4095u
#define R6_ADC_VREF_MV          3300u           /* confirm against 3V3 rail */

/* Voltage dividers, ohms (handover doc 2.4) */
#define R6_DIV_BAT_RTOP         33000u          /* 12.6 V -> 2.93 V */
#define R6_DIV_BAT_RBOT         10000u
#define R6_DIV_VMOT_RTOP        15000u          /* 6.0 V  -> 2.40 V */
#define R6_DIV_VMOT_RBOT        10000u
#define R6_DIV_VLOG_RTOP        15000u          /* 5.0 V  -> 2.00 V */
#define R6_DIV_VLOG_RBOT        10000u

/* Power thresholds, millivolts. 3S LiPo: 3.5 V/cell warn, 3.3 V/cell cut.
 * These are starting values for bench testing, not gospel. */
#define R6_BAT_WARN_MV          10500u
#define R6_BAT_CUTOFF_MV         9900u
#define R6_BAT_RECOVER_MV       10800u          /* hysteresis to clear a fault */
#define R6_VMOT_MIN_MV           5400u
#define R6_VMOT_MAX_MV           6600u
#define R6_VLOG_MIN_MV           4750u
#define R6_VLOG_MAX_MV           5250u

/* DRV8874 current sense (the modules actually bought are DRV8874, marking
 * "8874 / TI 65T" - NOT the DRV8876 the handover doc assumed).
 *
 * The two chips differ in exactly one number that matters to software:
 *      DRV8874: AIPROPI = 450 uA/A      DRV8876: AIPROPI = 1000 uA/A
 * The firmware uses the DRV8874 PWM-mode truth table, nSLEEP and nFAULT. The
 * module's PMODE strap selects PWM mode; the TM4C does not drive PMODE.
 *
 *   I(mA) = V_IPROPI(mV) * 1000000 / (R_IPROPI * AIPROPI)
 * With R = 2.2k and AIPROPI = 450: 1 mA -> ~0.99 mV, i.e. 1 A reads ~990 mV
 * and the 3.3 V ADC tops out near 3.3 A. Measure the resistor actually fitted
 * on the module (some boards have one already) and put that value here.
 *
 * VREF must NOT float: it sets the cycle-by-cycle current limit. Tying it to
 * 3.3 V with R=2.2k gives ITRIP ~= 3.33 A (a backstop above the software
 * limit); a divider to ~1.45 V gives ~1.5 A of hardware limiting.
 */
#define R6_IPROPI_R_OHMS        2200u
#define R6_IPROPI_UA_PER_A      450u
#define R6_MOT_OVERCURRENT_MA   1500u

/*============================================================================*/
/* Camera nodes: 2 independent UARTs, 115200 8N1, 3.3 V logic                 */
/*                                                                            */
/* PB0/PB1 are UART1 (J1.3/J1.4). WARNING: on the LaunchPad these pins also   */
/* feed the USB ID / VBUS nets through R25/R29. Those must be left open       */
/* (factory default) or the camera link will fight the USB front end.         */
/*============================================================================*/

#define R6_CAM_COUNT            2u
#define R6_CAM_BAUD             115200u

#define R6_CAM1_BASE            UART1_BASE
#define R6_CAM1_RESET_PORT      GPIO_PORTA_BASE
#define R6_CAM1_RESET_PIN       GPIO_PIN_6      /* J1.9  RESET/EN */

#define R6_CAM2_BASE            UART7_BASE
#define R6_CAM2_RESET_PORT      GPIO_PORTA_BASE
#define R6_CAM2_RESET_PIN       GPIO_PIN_7      /* J1.10 RESET/EN */

#define R6_CAM_RX_RING_SIZE     256u
#define R6_CAM_MAX_PAYLOAD      32u
#define R6_CAM_POLL_MS          500u            /* GET_STATUS period */
#define R6_CAM_HB_TIMEOUT_MS    2000u           /* node considered offline */
#define R6_CAM_RESET_LOW_MS     50u
#define R6_CAM_MAX_RESET_TRIES  3u              /* then report, stop retrying */

/* Which camera links exist on this build. Only ONE ESP32-CAM was bought, so
 * channel 2 starts disabled: an absent node must not be reported as a fault.
 * Change to 1 when the second camera arrives, or use the console command
 * "N 2 1" at run time. */
#define R6_CAM1_PRESENT         1u
#define R6_CAM2_PRESENT         0u

/*============================================================================*/
/* Closed-loop speed control                                                  */
/*                                                                            */
/* Starting gains inherited from v1.2.1. They are NOT hardware-tuned.
 * Each side owns its gains and integrator. Validate first with wheels raised. */
/*============================================================================*/

#define R6_CTRL_PERIOD_MS       10u             /* 100 Hz, doc section 3.2 */

/* Remote control (camera-node link). A frame older than this means the WiFi
 * link died, and the wheels must stop on their own. 500 ms = 10 dropped frames
 * at the 20 Hz the ESP32 sends, aligned with the ESP32 500 ms command lease. */
#define R6_RC_TIMEOUT_MS        500u
#define R6_POWER_PERIOD_MS      100u            /* 10 Hz,  doc section 6.2 */
#define R6_CAM_PERIOD_MS        500u
#define R6_LOG_PERIOD_MS        500u

#define R6_MAX_WHEEL_RPM        58.0f           /* full free-run ceiling */
#define R6_PI_KP_DEFAULT        12.0f           /* per-mille per RPM   */
#define R6_PI_KI_DEFAULT        50.0f           /* per-mille per RPM*s */
#define R6_PI_I_LIMIT_PERMILLE  1000.0f         /* allow full 100% torque under heavy load */
#define R6_PI_MIN_RUN_DUTY      1u              /* keep RUNNING; never hit 0-duty brake while target != 0 */
#define R6_DUTY_SLEW_PERMILLE   60u             /* /10 ms -> 0..1000 in ~170 ms */

/* Direction feedback guard. A wheel moving opposite to its commanded logical
 * direction is a wiring/mapping/control fault, not a valid speed error.
 * During a commanded reversal, wait for the old motion to cross zero; if it
 * never does, latch a side-specific direction fault. */
#define R6_DIR_GUARD_MIN_DUTY          80u
#define R6_DIR_GUARD_MIN_RPM           5.0f
#define R6_DIR_GUARD_STARTUP_MS        350u
#define R6_DIR_GUARD_CONFIRM_MS        300u
#define R6_DIR_GUARD_REVERSAL_TIMEOUT_MS 3000u

#define R6_STALL_DUTY_MIN       200u            /* below this, stall check off */
#define R6_STALL_WINDOW_MS      500u
#define R6_STALL_MIN_COUNTS     2

/*============================================================================*/
/* On-board debug: UART0 = ICDI virtual COM port (PA0/PA1), the same port the */
/* LaunchPad's Debug USB exposes. No external wiring needed.                  */
/*============================================================================*/

#define R6_DBG_BASE             UART0_BASE
#define R6_DBG_BAUD             115200u
#define R6_DBG_RX_RING_SIZE     128u
#define R6_DBG_TX_RING_SIZE     2048u   /* one full 'S' status dump fits */
#define R6_DBG_LINE_MAX         64u

/*============================================================================*/
/* On-board RGB LED (active low) and user switches - used for bring-up only   */
/*============================================================================*/

#define R6_LED_PORT             GPIO_PORTF_BASE
#define R6_LED_R                GPIO_PIN_1
#define R6_LED_B                GPIO_PIN_2
#define R6_LED_G                GPIO_PIN_3

/*============================================================================*/

/* Hardware description of one motor channel, filled in by motor_driver.c. */
typedef struct
{
    uint32_t pwm_base;
    uint32_t pwm_out;
    uint32_t dir_port;
    uint8_t  dir_pin;
    uint32_t nslp_port;
    uint8_t  nslp_pin;
    uint32_t flt_port;
    uint8_t  flt_pin;
    uint8_t  invert_dir;        /* assembly-specific PH direction correction */
} r6_motor_hw_t;

extern const r6_motor_hw_t g_r6_motors[R6_ENC_COUNT];

#endif /* BOARD_CONFIG_H */
