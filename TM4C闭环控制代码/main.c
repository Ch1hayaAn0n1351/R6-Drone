/******************************************************************************
 * main.c - R6 Drone main controller, V1.3.3
 *
 * Single cooperative scheduler driven by the 1 ms SysTick. Every task has a
 * fixed period from board_config.h, so the motor loop keeps its 10 ms cadence
 * regardless of how long the console or a camera frame takes:
 *
 *   10 ms : encoders -> optional current sense -> RC -> safety -> motor output
 *  100 ms : optional voltage sensing / drive-permission supervision
 *  500 ms : camera supervision -> telemetry line
 *   free : console commands (never blocks)
 *
 * Startup order keeps both DRV8874 bridges in nSLEEP until the controller,
 * fault inputs and communications are initialized. v1.2.1 has no installed
 * voltage-divider or verified IPROPI sensing circuits, so floating ADC inputs
 * are not used as drive-permission conditions.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"
#include "bsp/board.h"
#include "camera/camera_protocol.h"
#include "control/rc_control.h"
#include "camera/camera_uart.h"
#include "diagnostics/system_status.h"
#include "motor/encoder_qei.h"
#include "motor/motor_control.h"
#include "motor/motor_driver.h"
#include "power/adc_manager.h"
#include "power/power_monitor.h"
#include "safety/safety_manager.h"

static bool g_bDriversEnabled = false;
static uint32_t g_ui32FaultsShown = 0u;

/******************************************************************************
 * Console helpers
 *****************************************************************************/
static const char *
next_token(const char *pchIn, char *pchOut, uint32_t ui32Max)
{
    uint32_t ui32I = 0;

    while((*pchIn == ' ') || (*pchIn == '\t') ||
          (*pchIn == ',') || (*pchIn == ';'))
    {
        pchIn++;
    }
    while((*pchIn != '\0') && (*pchIn != ' ') && (*pchIn != '\t') &&
          (*pchIn != ',') && (*pchIn != ';') && (ui32I < (ui32Max - 1u)))
    {
        pchOut[ui32I++] = *pchIn++;
    }
    pchOut[ui32I] = '\0';
    return(pchIn);
}

/* Decimal integer, optional sign. Returns false if there are no digits. */
static bool
parse_int(const char *pchIn, int32_t *pi32Out)
{
    bool neg = false;
    uint32_t val = 0u;
    uint32_t limit;
    if(*pchIn == '-' || *pchIn == '+') { neg = (*pchIn == '-'); pchIn++; }
    if(*pchIn < '0' || *pchIn > '9') return false;
    limit = neg ? 2147483648u : 2147483647u;
    while(*pchIn >= '0' && *pchIn <= '9')
    {
        uint32_t digit = (uint32_t)(*pchIn++ - '0');
        if(val > (limit - digit) / 10u) return false;
        val = val * 10u + digit;
    }
    if(*pchIn != '\0') return false;
    *pi32Out = neg ? (-1 - (int32_t)(val - 1u)) : (int32_t)val;
    if(val == 0u) *pi32Out = 0;
    return true;
}

static bool parse_pair(const char *s, int32_t *a, int32_t *b)
{
    char tok[24];
    s = next_token(s, tok, sizeof(tok)); if(!parse_int(tok, a)) return false;
    s = next_token(s, tok, sizeof(tok)); if(!parse_int(tok, b)) return false;
    next_token(s, tok, sizeof(tok)); return tok[0] == '\0';
}

static void
print_fault_names(uint32_t ui32Faults)
{
    if(ui32Faults == R6_FAULT_NONE)
    {
        dbg_puts("  (none)\r\n");
        return;
    }
    if(ui32Faults & R6_FAULT_LEFT_DRV)    { dbg_puts("  left driver nFAULT\r\n"); }
    if(ui32Faults & R6_FAULT_RIGHT_DRV)   { dbg_puts("  right driver nFAULT\r\n"); }
    if(ui32Faults & R6_FAULT_BAT_LOW)     { dbg_puts("  battery below warn level\r\n"); }
    if(ui32Faults & R6_FAULT_BAT_CRIT)    { dbg_puts("  battery below cutoff\r\n"); }
    if(ui32Faults & R6_FAULT_VMOTOR)      { dbg_puts("  6 V motor rail out of window\r\n"); }
    if(ui32Faults & R6_FAULT_VLOGIC)      { dbg_puts("  5 V logic rail out of window\r\n"); }
    if(ui32Faults & R6_FAULT_CAM1)        { dbg_puts("  camera node 1 unreachable\r\n"); }
    if(ui32Faults & R6_FAULT_CAM2)        { dbg_puts("  camera node 2 unreachable\r\n"); }
    if(ui32Faults & R6_FAULT_STALL_LEFT)  { dbg_puts("  left motor stall\r\n"); }
    if(ui32Faults & R6_FAULT_STALL_RIGHT) { dbg_puts("  right motor stall\r\n"); }
    if(ui32Faults & R6_FAULT_OVERCURRENT) { dbg_puts("  over-current\r\n"); }
    if(ui32Faults & R6_FAULT_CTRL_TIMING) { dbg_puts("  control timing gap >50ms\r\n"); }
    if(ui32Faults & R6_FAULT_DIR_LEFT)    { dbg_puts("  left wheel direction mismatch\r\n"); }
    if(ui32Faults & R6_FAULT_DIR_RIGHT)   { dbg_puts("  right wheel direction mismatch\r\n"); }
    if(ui32Faults & R6_FAULT_ESTOP)       { dbg_puts("  emergency stop\r\n"); }
    if(ui32Faults & R6_FAULT_ADC_SAMPLE)  { dbg_puts("  ADC sequence incomplete/invalid\r\n"); }
}

static void
print_help(void)
{
    dbg_puts("---- R6 controller console -----------------------------\r\n");
    dbg_puts(" ?            this help\r\n");
    dbg_puts(" S            full status dump\r\n");
    dbg_puts(" T <l> <r>    target wheel speed, RPM, sign = direction\r\n");
    dbg_puts(" M <lin> <trn>drive: linear RPM + turn -100..100 (+=right)\r\n");
    dbg_puts(" D <l> <r>    open-loop duty -1000..1000 per-mille\r\n");
    dbg_puts(" C <0|1>      closed loop off/on\r\n");
    dbg_puts(" X            emergency stop (latches a fault)\r\n");
    dbg_puts(" F            clear faults, re-enable drivers if safe\r\n");
    dbg_puts(" Q            Phase3 machine telemetry; H keepalive (<750ms)\r\n");
    dbg_puts(" GL/GR <kp> <ki> independent gains x100 (stopped only)\r\n");
    dbg_puts(" K <cpr>      read-only calibrated L/R; K writes refused\r\n");
    dbg_puts(" E            zero the encoder counters\r\n");
    dbg_puts(" G <kp> <ki>  PI gains x100 (e.g. G 800 6000 = 8.0 / 60.0)\r\n");
    dbg_puts(" I <0|1> <v>  read-only fixed mapping; I writes refused\r\n");
    dbg_puts(" W            legacy command; no effect (no rail sensing)\r\n");
    dbg_puts(" A            show optional voltage/current sensor installation status\r\n");
    dbg_puts(" R <1|2>      pulse camera node RESET/EN\r\n");
    dbg_puts(" P <1|2>      ping camera node\r\n");
    dbg_puts(" V <1|2> <on|off>  start/stop camera stream\r\n");
    dbg_puts(" N <1|2> <0|1>  camera link fitted / not fitted (no fault if absent)\r\n");
    dbg_puts(" Y <0|1>      remote control from the camera-node link (arm/ disarm)\r\n");
    dbg_puts("---- labword commands (R6_Lab) ------------------------\r\n");
    dbg_puts(" LF/LR/RF/RR <duty%>  one wheel vehicle-forward/reverse, 0..100\r\n");
    dbg_puts(" BF/BR <duty%>        vehicle forward/reverse (PH map in board_config.h)\r\n");
    dbg_puts(" L / R / B            stop left / right / both\r\n");
    dbg_puts(" SL / SR              status dump\r\n");
    dbg_puts("-------------------------------------------------------\r\n");
}

/* ---------------------------------------------------------------------------
 * R6_Lab Word-Command Compatibility Layer
 *
 * The bench test firmware (02_tm4c_lab_ccs, originally in Desktop\R6_Lab) uses
 * word commands in "open-loop duty percentage" style. Translating them here to
 * direct-duty mode allows both command sets to work without maintaining two
 * separate main programs.
 *
 *   LF / LR / RF / RR <duty%>   Left / Right wheel forward / reverse
 *   BF / BR <duty%>             Both wheels forward / reverse
 *   L / R / B                   Stop left / stop right / stop both
 *   SL / SR                     Print detailed status (equivalent to S)
 *
 * duty% ranges 0..100 (matching the bench tool) and is converted to permille
 * for motor_ctrl_set_direct(). Note: L/R updates only one side while keeping
 * the opposite side at its previous direct duty, matching the bench firmware.
 * ------------------------------------------------------------------------- */

static bool
lab_word_equal(const char *pchWord, const char *pchRef)
{
    uint32_t ui32Index = 0U;

    while((pchWord[ui32Index] != '\0') && (pchRef[ui32Index] != '\0'))
    {
        if(pchWord[ui32Index] != pchRef[ui32Index])
        {
            return false;
        }
        ui32Index++;
    }

    return (pchWord[ui32Index] == '\0') && (pchRef[ui32Index] == '\0');
}

static int32_t
lab_duty_permille(const char *pchRest)
{
    int32_t i32Value = 0;
    bool    bSeen = false;

    while((*pchRest == ' ') || (*pchRest == '\t'))
    {
        pchRest++;
    }
    if((*pchRest == '-') || (*pchRest == '+'))
    {
        pchRest++;
    }
    while((*pchRest >= '0') && (*pchRest <= '9'))
    {
        bSeen = true;
        i32Value = (i32Value * 10) + (int32_t)(*pchRest - '0');
        if(i32Value > 1000)
        {
            i32Value = 1000;
        }
        pchRest++;
    }
    (void)bSeen;

    if(i32Value > 100)
    {
        i32Value = 100;
    }

    /* Preserve the R6_Lab legacy commandDuty semantics. In PWM mode the
     * effective drive window was 100% - commandDuty; zero still means stop. */
    if(i32Value == 0)
    {
        return 0;
    }
    return (100 - i32Value) * 10;
}

static const char *
lab_ph_for_log(uint8_t ui8Motor, int32_t i32LogicalCommand)
{
    bool bPhHigh;

    if(i32LogicalCommand == 0)
    {
        return("-");
    }

    /* Positive logical wheel command is vehicle-forward. The driver applies
     * the per-side mirror inversion before writing the physical PH pin. */
    bPhHigh = (i32LogicalCommand > 0);
    if(motor_driver_get_invert(ui8Motor))
    {
        bPhHigh = !bPhHigh;
    }
    return(bPhHigh ? "H" : "L");
}

static void
lab_drive(int32_t i32Left, int32_t i32Right)
{

    motor_ctrl_set_closed_loop(false);
    motor_ctrl_set_direct((int16_t)i32Left, (int16_t)i32Right);

    dbg_printf("legacy R6 logical drive: L %d / R %d per-mille; PH L=%s R=%s\r\n",
               (int)i32Left, (int)i32Right,
               lab_ph_for_log(0u, i32Left), lab_ph_for_log(1u, i32Right));
}

/* Return true if the line was handled by the compatibility layer */
static bool
console_word_command(const char *pchLine)
{
    char     pchWord[8];
    int      i32Len = 0;
    int32_t  i32Duty;
    const char *pchRest = pchLine;

    while(*pchRest == ' ')
    {
        pchRest++;
    }
    while(((pchRest[i32Len] >= 'A') && (pchRest[i32Len] <= 'Z')) ||
          ((pchRest[i32Len] >= 'a') && (pchRest[i32Len] <= 'z')))
    {
        if(i32Len >= ((int)sizeof(pchWord) - 1))
        {
            return false;
        }
        pchWord[i32Len] = (char)(((pchRest[i32Len] >= 'a') && (pchRest[i32Len] <= 'z'))
                                 ? (pchRest[i32Len] - 32)
                                 : pchRest[i32Len]);
        i32Len++;
    }
    pchWord[i32Len] = '\0';
    pchRest += i32Len;

    if(i32Len == 2)
    {
        if(lab_word_equal(pchWord, "GL") || lab_word_equal(pchWord, "GR"))
        {
            int32_t kp, ki;
            if(!parse_pair(pchRest, &kp, &ki) || kp < 0 || kp > 10000 || ki < 0 || ki > 100000 ||
               motor_ctrl_duty(0) || motor_ctrl_duty(1) || rc_control_enabled())
            { dbg_puts("ERR gains/running/RC\r\n"); return true; }
            motor_ctrl_set_gains_side(lab_word_equal(pchWord,"GL")?0u:1u, (float)kp/100.0f, (float)ki/100.0f);
            dbg_puts("OK gains\r\n"); return true;
        }
        if(lab_word_equal(pchWord,"LF") || lab_word_equal(pchWord,"LR") ||
           lab_word_equal(pchWord,"RF") || lab_word_equal(pchWord,"RR") ||
           lab_word_equal(pchWord,"BF") || lab_word_equal(pchWord,"BR"))
        {
            char token[24]; const char *tail;
            int32_t percent;
            tail = next_token(pchRest, token, sizeof(token));
            if(!parse_int(token, &percent) || percent < 0 || percent > 100)
            { dbg_puts("ERR legacy duty 0..100\r\n"); return true; }
            next_token(tail, token, sizeof(token));
            if(token[0] || rc_control_enabled() || (percent != 0 && !safety_motion_allowed()))
            { dbg_puts("ERR args/RC/fault\r\n"); return true; }
        }
        i32Duty = lab_duty_permille(pchRest);

        if(lab_word_equal(pchWord, "LF")) { lab_drive( i32Duty, 0);       return true; }
        if(lab_word_equal(pchWord, "LR")) { lab_drive(-i32Duty, 0);       return true; }
        if(lab_word_equal(pchWord, "RF")) { lab_drive(0,  i32Duty);       return true; }
        if(lab_word_equal(pchWord, "RR")) { lab_drive(0, -i32Duty);       return true; }
        if(lab_word_equal(pchWord, "BF")) { lab_drive( i32Duty,  i32Duty); return true; }
        if(lab_word_equal(pchWord, "BR")) { lab_drive(-i32Duty, -i32Duty); return true; }
        if(lab_word_equal(pchWord, "SL")) { status_print_detail();        return true; }
        if(lab_word_equal(pchWord, "SR")) { status_print_detail();        return true; }
    }

    if(i32Len == 1)
    {
        if(lab_word_equal(pchWord, "L")) { motor_ctrl_stop_side(0); return true; }
        if(lab_word_equal(pchWord, "B")) { rc_control_set_enabled(false); motor_ctrl_stop(); return true; }
        if(lab_word_equal(pchWord, "R"))
        {
            /* "R 1" / "R 2" still reset cameras; bare "R" stops the right wheel */
            const char *pchTail = pchRest;

            while(*pchTail == ' ')
            {
                pchTail++;
            }
            if((*pchTail < '0') || (*pchTail > '9'))
            {
                motor_ctrl_stop_side(1);
                return true;
            }
        }
    }

    return false;
}

static void
console_command(const char *pchLine)
{
    char chCmd;
    char pchTok[24];
    const char *pchRest = pchLine;
    int32_t i32A;
    int32_t i32B;

    /* Try bench word commands first; fall back to single-letter commands */
    if(console_word_command(pchLine))
    {
        return;
    }

    pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
    if(pchTok[0] == '\0')
    {
        return;
    }
    if(pchTok[1] != '\0') { dbg_puts("ERR command token\r\n"); return; }
    chCmd = pchTok[0];

    switch(chCmd)
    {
    case '?':
        print_help();
        break;

    case 'S':
        status_print_detail();
        break;

    case 'Q':
        status_phase3(); break;
    case 'H':
        motor_ctrl_pc_heartbeat(); break;
    case 'J':
        if(rc_control_enabled() || !safety_motion_allowed())
        { dbg_puts("ERR RC/fault\r\n"); break; }
        motor_ctrl_pc_begin(); dbg_puts("OK PC lease\r\n"); break;
    case 'T':
    case 'M':
    case 'D':
        if(!parse_pair(pchRest, &i32A, &i32B))
        { dbg_puts("ERR expected two integers\r\n"); break; }
        if(rc_control_enabled() || !safety_motion_allowed())
        { dbg_puts("ERR RC armed or motion blocked\r\n"); break; }
        if(chCmd == 'D')
        {
            if(i32A < -1000 || i32A > 1000 || i32B < -1000 || i32B > 1000)
            { dbg_puts("ERR duty range -1000..1000\r\n"); break; }
            motor_ctrl_set_closed_loop(false);
            motor_ctrl_set_direct((int16_t)i32A,(int16_t)i32B);
            dbg_puts("OK D\r\n"); break;
        }
        if(i32A < -58 || i32A > 58 || i32B < (chCmd=='M'?-100:-58) || i32B > (chCmd=='M'?100:58))
        { dbg_puts("ERR RPM/mix range\r\n"); break; }
        motor_ctrl_set_closed_loop(true);
        if(chCmd == 'T') motor_ctrl_set_target_rpm((float)i32A,(float)i32B);
        else (void)motor_ctrl_set_mix((float)i32A,(float)i32B);
        motor_ctrl_pc_begin();
        dbg_puts("OK speed; H required within 750ms\r\n"); break;
    case 'C':
        next_token(pchRest,pchTok,sizeof(pchTok));
        if(!parse_int(pchTok,&i32A) || (i32A!=0 && i32A!=1) || rc_control_enabled())
        { dbg_puts("ERR C 0|1, RC must be off\r\n"); break; }
        motor_ctrl_stop(); motor_ctrl_set_closed_loop(i32A!=0);
       
        dbg_puts("OK mode; targets zero\r\n"); break;
    case 'X':
        rc_control_set_enabled(false);
        safety_trigger(R6_FAULT_ESTOP);
        safety_emergency_stop();
        dbg_puts("EMERGENCY STOP (latched, 'F' to clear)\r\n");
        break;

    case 'F':
        rc_control_set_enabled(false);
        motor_ctrl_stop();
        if(safety_try_clear())
        {
            g_bDriversEnabled = false;
            dbg_puts("faults cleared; drive permission restored if hardware faults are clear\r\n");
        }
        else
        {
            dbg_puts("clear refused: "); 
            print_fault_names(safety_faults());
        }
        break;

    case 'K':
    case 'I':
        dbg_puts("ERR calibration/mapping fixed: L 4342.3 +1, R 4350.1 -1; PH inversion 0/1\r\n");
        break;
    case 'E':
        if(motor_ctrl_duty(0) || motor_ctrl_duty(1) || rc_control_enabled())
        { dbg_puts("ERR E requires stopped wheels and RC off\r\n"); break; }
        encoder_reset(); dbg_puts("encoder counters zeroed\r\n"); break;
    case 'G':
        if(!parse_pair(pchRest,&i32A,&i32B) || i32A<0 || i32A>10000 || i32B<0 || i32B>100000 ||
           motor_ctrl_duty(0) || motor_ctrl_duty(1) || rc_control_enabled())
        { dbg_puts("ERR gains/running/RC\r\n"); break; }
        motor_ctrl_set_gains((float)i32A/100.0f,(float)i32B/100.0f);
        dbg_puts("OK gains both\r\n"); break;
    case 'W':
        dbg_puts("W is deprecated in v1.2.1: voltage/current ADC sensing is not installed; no override is needed.\r\n");
        break;

    case 'A':
        {
            const r6_power_state_t *ps = power_monitor_state();

            dbg_printf("voltage sensing: %s\r\n",
                       ps->bVoltageSenseInstalled ? "INSTALLED" : "NOT INSTALLED");
            dbg_printf("current sensing: %s\r\n",
                       ps->bCurrentSenseInstalled ? "INSTALLED" : "NOT INSTALLED");
#if R6_VOLTAGE_SENSE_INSTALLED
            {
                uint16_t pui16Raw[R6_ADC_VOLT_CHANNELS];
                uint16_t pui16Mv[R6_ADC_VOLT_CHANNELS];

                if(adc_manager_sample_voltages(pui16Raw, pui16Mv))
                {
                    dbg_printf("ADC raw BAT/6V/5V: %u/%u/%u\r\n",
                               (unsigned int)pui16Raw[0],
                               (unsigned int)pui16Raw[1],
                               (unsigned int)pui16Raw[2]);
                }
                else
                {
                    dbg_puts("ADC voltage sample FAILED\r\n");
                }
            }
#else
            dbg_puts("ADC voltage values: N/A (divider circuits not fitted)\r\n");
#endif
#if R6_CURRENT_SENSE_INSTALLED
            {
                uint16_t pui16Raw[R6_ADC_CURR_CHANNELS];
                uint16_t pui16Mv[R6_ADC_CURR_CHANNELS];

                if(adc_manager_sample_currents(pui16Raw, pui16Mv))
                {
                    dbg_printf("ADC raw IPROPI L/R: %u/%u\r\n",
                               (unsigned int)pui16Raw[0],
                               (unsigned int)pui16Raw[1]);
                }
                else
                {
                    dbg_puts("ADC current sample FAILED\r\n");
                }
            }
#else
            dbg_puts("ADC current values: N/A (IPROPI wiring not enabled)\r\n");
#endif
        }
        break;

    case 'R':
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32A = 1;
        (void)parse_int(pchTok, &i32A);
        if((i32A == 1) || (i32A == 2))
        {
            camera_uart_set_reset((uint8_t)(i32A - 1), true);
            board_delay_ms(R6_CAM_RESET_LOW_MS);
            camera_uart_set_reset((uint8_t)(i32A - 1), false);
            dbg_printf("camera %d reset pulsed\r\n", (int)i32A);
        }
        break;

    case 'P':
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32A = 1;
        (void)parse_int(pchTok, &i32A);
        if((i32A == 1) || (i32A == 2))
        {
            dbg_printf("ping cam %d: %s\r\n", (int)i32A,
                       camera_protocol_ping((uint8_t)(i32A - 1)) ? "sent" : "FAILED");
        }
        break;

    case 'V':
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32A = 1;
        (void)parse_int(pchTok, &i32A);
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        if((i32A == 1) || (i32A == 2))
        {
            bool bStart = (pchTok[0] == 'o') && (pchTok[1] == 'n');

            dbg_printf("camera %d stream %s: %s\r\n", (int)i32A,
                       bStart ? "start" : "stop",
                       camera_protocol_stream((uint8_t)(i32A - 1), bStart)
                       ? "sent" : "FAILED");
        }
        break;

    case 'Y':
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32A = 0;
        (void)parse_int(pchTok, &i32A);
        rc_control_set_enabled(i32A != 0);
        if(rc_control_enabled())
        {
            dbg_puts("rc: ARMED - joystick frames from the ESP32 now drive the wheels\r\n");
            dbg_puts("rc: 300 ms without a frame stops the robot by itself\r\n");
        }
        else
        {
            dbg_puts("rc: disarmed, wheels stopped\r\n");
        }
        break;

    case 'N':
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32A = 1;
        (void)parse_int(pchTok, &i32A);
        pchRest = next_token(pchRest, pchTok, sizeof(pchTok));
        i32B = 1;
        (void)parse_int(pchTok, &i32B);
        if((i32A == 1) || (i32A == 2))
        {
            camera_protocol_set_enabled((uint8_t)(i32A - 1), i32B != 0);
            dbg_printf("camera %d link %s\r\n", (int)i32A,
                       (i32B != 0) ? "enabled" : "disabled (no poll, no fault)");
        }
        break;

    default:
        dbg_puts("unknown command, '?' for help\r\n");
        break;
    }
}

/* One scheduled control sample; also exercised as ARM code in tests. */
static void phase3_control_tick(void)
{
    encoder_update();
    if(encoder_sample_ms() > R6_CTRL_MAX_GAP_MS &&
       (motor_ctrl_duty(0) || motor_ctrl_duty(1)))
    {
        safety_trigger(R6_FAULT_CTRL_TIMING);
    }
    power_monitor_update_currents();
    /* Safety gates this tick's output before it reaches the driver. */
    camera_protocol_poll();
    safety_update();
    rc_control_task();
    motor_ctrl_update();
}

int
main(void)
{
    char pchLine[R6_DBG_LINE_MAX];
    uint32_t ui32NextCtrl;
    uint32_t ui32NextPower;
    uint32_t ui32NextCam;
    uint32_t ui32NextLog;
    const r6_power_state_t *psPower;

    board_init();
    status_init();
    status_print_banner();
    (void)status_selftest();

    /* Safe state first: nSLEEP low before anything else touches the bridges. */
    motor_driver_init();
    motor_driver_enable(false);

    encoder_init();
    adc_manager_init();
    power_monitor_init();
    motor_ctrl_init();
    safety_init();
    camera_protocol_init();
    rc_control_init();      /* phone ARM or local Y 1; never automatic */

    /* v1.2.1: no voltage dividers or verified IPROPI ADC wiring are fitted.
     * The corresponding ADC features are disabled; drive permission depends
     * on latched hardware/software faults, not floating analog inputs. */
    power_monitor_update_voltages();
    power_monitor_update_currents();
    psPower = power_monitor_state();

    dbg_printf("voltage sensing: %s\r\n",
               psPower->bVoltageSenseInstalled ? "INSTALLED" : "NOT INSTALLED");
    dbg_printf("current sensing: %s\r\n",
               psPower->bCurrentSenseInstalled ? "INSTALLED" : "NOT INSTALLED");
    dbg_puts("wheel direction map: logical forward -> PH low on both bridges; QEI signs L=+1 R=-1\r\n");

    if(safety_motion_allowed())
    {
        motor_driver_enable(true);
        g_bDriversEnabled = true;
        dbg_puts("drive permission enabled; both bridges remain asleep until commanded\r\n");
    }
    else
    {
        dbg_puts("drive permission blocked by active safety fault(s)\r\n");
        dbg_printf("faults: 0x%04x\r\n", (unsigned int)safety_faults());
    }

    ui32NextCtrl = board_millis() + R6_CTRL_PERIOD_MS;
    ui32NextPower = board_millis() + R6_POWER_PERIOD_MS;
    ui32NextCam = board_millis() + R6_CAM_PERIOD_MS;
    ui32NextLog = board_millis() + R6_LOG_PERIOD_MS;

    for(;;)
    {
        uint32_t ui32Now = board_millis();

        /* The motor transition and nFAULT filters use millisecond deadlines;
         * service them continuously so the 2 ms R6 delays are not rounded up
         * to the 10 ms speed-control period. */
        motor_driver_task();
        motor_driver_update();

        if((int32_t)(ui32Now - ui32NextCtrl) >= 0)
        {
            ui32NextCtrl = ui32Now + R6_CTRL_PERIOD_MS;

            phase3_control_tick();
        }

        if((int32_t)(ui32Now - ui32NextPower) >= 0)
        {
            ui32NextPower += R6_POWER_PERIOD_MS;
            power_monitor_update_voltages();

            psPower = power_monitor_state();

            /* Sensor-dependent preconditions are compiled only when the
             * corresponding physical circuits are installed. With v1.2.1
             * defaults, only active fault state controls drive permission. */
            if(!g_bDriversEnabled && safety_motion_allowed())
            {
                motor_driver_enable(true);
                g_bDriversEnabled = true;
                dbg_puts("drive permission enabled; bridges wake on command\r\n");
            }
            else if(g_bDriversEnabled && !safety_motion_allowed())
            {
                motor_driver_emergency_stop();
                g_bDriversEnabled = false;
            }
        }

        if((int32_t)(ui32Now - ui32NextCam) >= 0)
        {
            ui32NextCam += R6_CAM_PERIOD_MS;
            camera_protocol_task();
        }

        if((int32_t)(ui32Now - ui32NextLog) >= 0)
        {
            ui32NextLog += R6_LOG_PERIOD_MS;
            status_log();

            /* Print faults only on state change; otherwise without battery/camera
             * it would spam 4 lines/sec and drown out useful console output. */
            if(safety_faults() != g_ui32FaultsShown)
            {
                g_ui32FaultsShown = safety_faults();
                if(g_ui32FaultsShown != R6_FAULT_NONE)
                {
                    dbg_printf("FAULT 0x%04x\r\n", (unsigned int)g_ui32FaultsShown);
                    print_fault_names(g_ui32FaultsShown);
                }
                else
                {
                    dbg_puts("faults cleared\r\n");
                }
            }
        }

        if(status_console_get_line(pchLine, sizeof(pchLine)))
        {
            console_command(pchLine);
        }
    }
}
