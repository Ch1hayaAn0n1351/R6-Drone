/******************************************************************************
 * system_status.c - debug console on UART0 (the LaunchPad ICDI virtual COM
 * port, no extra wiring), telemetry log and boot self-test.
 *
 * UART0 is used only for human debugging: it is not part of any control path,
 * and it is never read with a blocking call in the main loop.
 *
 * The formatter here is deliberately small instead of printf(): pulling in the
 * TI C library's printf costs several KB of flash and drags in locale tables
 * this board has no use for.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>

#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_ints.h"

#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/pin_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/uart.h"

#include "board_config.h"
#include "bsp/board.h"
#include "camera/camera_protocol.h"
#include "motor/motor_control.h"
#include "motor/motor_driver.h"
#include "motor/encoder_qei.h"
#include "power/power_monitor.h"
#include "safety/safety_manager.h"
#include "diagnostics/system_status.h"
#include "control/rc_control.h"

/* --- RX ring for the console ---------------------------------------------- */
static uint8_t  g_pui8Rx[R6_DBG_RX_RING_SIZE];
static volatile uint16_t g_ui16RxHead;
static volatile uint16_t g_ui16RxTail;

/* --- line accumulator ----------------------------------------------------- */
static char     g_pchLine[R6_DBG_LINE_MAX];
static uint32_t g_ui32LineLen;
static bool g_bLineOverflow;
static volatile bool g_bRxOverflow;

/* --- console TX is interrupt driven --------------------------------------
 * A telemetry line is ~90 characters, i.e. 7.8 ms at 115200 8N1 - most of a
 * 10 ms control period. Writing it with a blocking loop would stall the motor
 * loop once every 500 ms, and an 'S' status dump (~1 KB) would stall it for
 * ~90 ms. Everything therefore goes through a ring buffer and leaves through
 * the UART0 TX interrupt. Output that does not fit is dropped, never waited
 * for: a lost debug line is irrelevant, a late PWM update is not.
 */
static uint8_t  g_pui8Tx[R6_DBG_TX_RING_SIZE];
static volatile uint16_t g_ui16TxHead;
static volatile uint16_t g_ui16TxTail;
static volatile uint32_t g_ui32TxDropped;

static void
dbg_tx_pump(void)
{
    while(g_ui16TxTail != g_ui16TxHead)
    {
        if(!UARTCharPutNonBlocking(R6_DBG_BASE, g_pui8Tx[g_ui16TxTail]))
        {
            /* FIFO full: let the TX interrupt finish the job. */
            UARTIntEnable(R6_DBG_BASE, UART_INT_TX);
            return;
        }
        g_ui16TxTail = (uint16_t)((g_ui16TxTail + 1u) % R6_DBG_TX_RING_SIZE);
    }
    UARTIntDisable(R6_DBG_BASE, UART_INT_TX);
}

static void
dbg_putc(uint8_t ui8Ch)
{
    uint16_t ui16Next = (uint16_t)((g_ui16TxHead + 1u) % R6_DBG_TX_RING_SIZE);

    if(ui16Next == g_ui16TxTail)
    {
        g_ui32TxDropped++;      /* full: drop rather than block */
        return;
    }
    g_pui8Tx[g_ui16TxHead] = ui8Ch;
    g_ui16TxHead = ui16Next;
    dbg_tx_pump();
}

void
UART0IntHandler(void)
{
    uint32_t ui32Status = UARTIntStatus(R6_DBG_BASE, true);

    UARTIntClear(R6_DBG_BASE, ui32Status);

    if((ui32Status & UART_INT_TX) != 0u)
    {
        dbg_tx_pump();
    }

    while(UARTCharsAvail(R6_DBG_BASE))
    {
        int32_t i32Ch = UARTCharGetNonBlocking(R6_DBG_BASE);

        if(i32Ch < 0)
        {
            break;
        }
        if((uint16_t)(g_ui16RxHead + 1u) % R6_DBG_RX_RING_SIZE == g_ui16RxTail)
        {
            g_bRxOverflow = true;
            continue;   /* full: discard entire command */
        }
        g_pui8Rx[g_ui16RxHead] = (uint8_t)i32Ch;
        g_ui16RxHead = (uint16_t)((g_ui16RxHead + 1u) % R6_DBG_RX_RING_SIZE);
    }
}

void
status_init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_UART0) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA))
    {
    }

    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(R6_DBG_BASE, R6_SYSCLK_HZ, R6_DBG_BAUD,
                        (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                         UART_CONFIG_PAR_NONE));
    UARTFIFOLevelSet(R6_DBG_BASE, UART_FIFO_TX4_8, UART_FIFO_RX4_8);
    UARTFIFOEnable(R6_DBG_BASE);
    UARTIntClear(R6_DBG_BASE, 0xFFFFFFFFu);
    UARTIntEnable(R6_DBG_BASE, UART_INT_RX | UART_INT_RT);
    IntEnable(INT_UART0);

    g_ui16RxHead = 0;
    g_ui16RxTail = 0;
    g_ui16TxHead = 0;
    g_ui16TxTail = 0;
    g_ui32TxDropped = 0;
    g_ui32LineLen = 0;
}

void
dbg_puts(const char *pchStr)
{
    while(*pchStr != '\0')
    {
        dbg_putc((uint8_t)*pchStr);
        pchStr++;
    }
}

static void
dbg_put_u32(uint32_t ui32Val, uint32_t ui32Base, bool bSigned,
            uint32_t ui32Width, bool bZeroPad)
{
    char pchBuf[12];
    uint32_t ui32Pos = 0u;
    uint32_t ui32Digits;
    uint32_t ui32Pad;
    bool bNeg = false;

    if(bSigned && ((int32_t)ui32Val < 0))
    {
        bNeg = true;
        /* Unsigned subtraction also handles INT32_MIN without signed overflow. */
        ui32Val = 0u - ui32Val;
    }

    if(ui32Val == 0u)
    {
        pchBuf[ui32Pos++] = '0';
    }
    while((ui32Val != 0u) && (ui32Pos < (uint32_t)sizeof(pchBuf)))
    {
        uint32_t ui32Digit = ui32Val % ui32Base;
        pchBuf[ui32Pos++] = (char)((ui32Digit < 10u) ?
                                   ('0' + ui32Digit) :
                                   ('a' + (ui32Digit - 10u)));
        ui32Val /= ui32Base;
    }

    ui32Digits = ui32Pos + (bNeg ? 1u : 0u);
    ui32Pad = (ui32Width > ui32Digits) ? (ui32Width - ui32Digits) : 0u;

    if(!bZeroPad)
    {
        while(ui32Pad > 0u)
        {
            dbg_putc((uint8_t)' ');
            ui32Pad--;
        }
    }

    if(bNeg)
    {
        dbg_putc((uint8_t)'-');
    }

    if(bZeroPad)
    {
        while(ui32Pad > 0u)
        {
            dbg_putc((uint8_t)'0');
            ui32Pad--;
        }
    }

    while(ui32Pos > 0u)
    {
        dbg_putc((uint8_t)pchBuf[--ui32Pos]);
    }
}

void
dbg_printf(const char *pchFmt, ...)
{
    va_list vaArgs;

    va_start(vaArgs, pchFmt);
    while(*pchFmt != '\0')
    {
        uint32_t ui32Width = 0u;
        bool bZeroPad = false;
        char chSpec;

        if(*pchFmt != '%')
        {
            dbg_putc((uint8_t)*pchFmt++);
            continue;
        }

        pchFmt++;
        if(*pchFmt == '0')
        {
            bZeroPad = true;
            pchFmt++;
        }
        while((*pchFmt >= '0') && (*pchFmt <= '9'))
        {
            ui32Width = (ui32Width * 10u) + (uint32_t)(*pchFmt - '0');
            if(ui32Width > 10u)
            {
                ui32Width = 10u;
            }
            pchFmt++;
        }

        chSpec = *pchFmt;
        switch(chSpec)
        {
        case 'd':
            dbg_put_u32((uint32_t)va_arg(vaArgs, int), 10u, true,
                        ui32Width, bZeroPad);
            break;
        case 'u':
            dbg_put_u32((uint32_t)va_arg(vaArgs, unsigned int), 10u, false,
                        ui32Width, bZeroPad);
            break;
        case 'x':
            dbg_put_u32((uint32_t)va_arg(vaArgs, unsigned int), 16u, false,
                        ui32Width, bZeroPad);
            break;
        case 'c':
            dbg_putc((uint8_t)va_arg(vaArgs, int));
            break;
        case 's':
        {
            const char *pchStr = va_arg(vaArgs, const char *);
            dbg_puts((pchStr != 0) ? pchStr : "(null)");
            break;
        }
        case '%':
            dbg_putc((uint8_t)'%');
            break;
        case '\0':
            dbg_putc((uint8_t)'%');
            va_end(vaArgs);
            return;
        default:
            dbg_putc((uint8_t)'%');
            dbg_putc((uint8_t)chSpec);
            break;
        }

        if(chSpec != '\0')
        {
            pchFmt++;
        }
    }
    va_end(vaArgs);
}

bool
status_console_get_line(char *pchBuf, uint32_t ui32MaxLen)
{
    while(g_ui16RxTail != g_ui16RxHead)
    {
        if(g_bRxOverflow) { g_bLineOverflow=true; g_bRxOverflow=false; }
        uint8_t ui8Ch = g_pui8Rx[g_ui16RxTail];

        g_ui16RxTail = (uint16_t)((g_ui16RxTail + 1u) % R6_DBG_RX_RING_SIZE);

        if((ui8Ch == '\r') || (ui8Ch == '\n'))
        {
            uint32_t ui32I;

            dbg_puts("\r\n");
            if(g_bLineOverflow)
            {
                g_bLineOverflow=false; g_ui32LineLen=0;
                dbg_puts("ERR console line overflow; discarded\r\n");
                continue;
            }
            if(g_ui32LineLen == 0u)
            {
                continue;       /* empty line: ignore, keep reading */
            }
            g_pchLine[g_ui32LineLen] = '\0';
            for(ui32I = 0u; (ui32I < (ui32MaxLen - 1u)) &&
                            (g_pchLine[ui32I] != '\0'); ui32I++)
            {
                pchBuf[ui32I] = g_pchLine[ui32I];
            }
            pchBuf[ui32I] = '\0';
            g_ui32LineLen = 0u;
            return(true);
        }
        if(g_bLineOverflow) { continue; }
        if((ui8Ch == 0x08u) || (ui8Ch == 0x7Fu))
        {
            if(g_ui32LineLen > 0u)
            {
                g_ui32LineLen--;
                dbg_puts("\b \b");
            }
            continue;
        }
        if((ui8Ch < 0x20u) || (ui8Ch > 0x7Eu))
        {
            continue;
        }
        if(g_ui32LineLen < (R6_DBG_LINE_MAX - 1u))
        {
            g_pchLine[g_ui32LineLen++] = (char)ui8Ch;
            dbg_putc(ui8Ch);                 /* echo, non-blocking */
        }
        else { g_bLineOverflow = true; }
    }
    return(false);
}

void
status_print_banner(void)
{
    dbg_puts("\r\n");
    dbg_puts("==============================================\r\n");
    dbg_puts(" R6 DRONE - TM4C123GH6PM MAIN CONTROLLER\r\n");
    dbg_puts(" build " __DATE__ " " __TIME__ "  v" R6_APP_VERSION "\r\n");
    dbg_puts(" 2x DRV8874 PWM-mode / 2x QEI / camera UART / voltage-current ADC sensing OFF\r\n");
    dbg_puts("==============================================\r\n");
    dbg_puts(" cmd '?' for help, 'S' for status\r\n");
}

void
status_print_detail(void)
{
    const r6_power_state_t *psPower = power_monitor_state();
    uint8_t ui8I;

    dbg_printf("uptime      : %u ms\r\n", (unsigned int)board_millis());
    dbg_printf("faults      : 0x%04x\r\n", (unsigned int)safety_faults());
    dbg_printf("motion ok   : %s\r\n", safety_motion_allowed() ? "yes" : "no");
    if(psPower->bVoltageSenseInstalled)
    {
        dbg_printf("battery     : %u mV (%s%s)\r\n",
                   (unsigned int)psPower->ui16BatteryMv,
                   psPower->bBatteryWarn ? "WARN " : "ok ",
                   psPower->bBatteryCutoff ? "CUTOFF" : "");
        dbg_printf("6V rail     : %u mV (%s)\r\n",
                   (unsigned int)psPower->ui16MotorMv,
                   psPower->bMotorRailOk ? "ok" : "BAD");
        dbg_printf("5V rail     : %u mV (%s)\r\n",
                   (unsigned int)psPower->ui16LogicMv,
                   psPower->bLogicRailOk ? "ok" : "BAD");
        dbg_printf("ADC voltage : valid %u raw BAT/6V/5V %u/%u/%u errors %u\r\n",
                   psPower->bVoltageSampleValid ? 1u : 0u,
                   (unsigned int)psPower->ui16VoltageRaw[0],
                   (unsigned int)psPower->ui16VoltageRaw[1],
                   (unsigned int)psPower->ui16VoltageRaw[2],
                   (unsigned int)psPower->ui32VoltageSampleErrors);
    }
    else
    {
        dbg_puts("voltage sense: NOT INSTALLED (battery/6V/5V dividers absent)\r\n");
    }

    if(psPower->bCurrentSenseInstalled)
    {
        dbg_printf("ADC current : valid %u raw L/R %u/%u errors %u\r\n",
                   psPower->bCurrentSampleValid ? 1u : 0u,
                   (unsigned int)psPower->ui16CurrentRaw[0],
                   (unsigned int)psPower->ui16CurrentRaw[1],
                   (unsigned int)psPower->ui32CurrentSampleErrors);
    }
    else
    {
        dbg_puts("current sense: NOT INSTALLED (IPROPI ADC wiring not enabled)\r\n");
    }
    dbg_puts("encoder cpr : L=4342.3 R=4350.1; QEI sign L=+1 R=-1\r\n");
    dbg_printf("loop        : %s\r\n",
               motor_ctrl_get_closed_loop() ? "closed" : "open");

    for(ui8I = 0; ui8I < R6_ENC_COUNT; ui8I++)
    {
        dbg_printf("motor %u     : rpm %d duty %u logical %s PH %s inv %u awake %s drive %s\r\n",
                   (unsigned int)ui8I,
                   (int)motor_ctrl_rpm(ui8I),
                   (unsigned int)motor_ctrl_duty(ui8I),
                   motor_driver_get_dir(ui8I) ? "rev" : "fwd",
                   motor_driver_get_ph_high(ui8I) ? "H" : "L",
                   motor_driver_get_invert(ui8I) ? 1u : 0u,
                   motor_driver_is_awake(ui8I) ? "y" : "n",
                   motor_driver_is_driving(ui8I) ? "yes" : "no");
        dbg_printf("  encoder %u : pos %d delta %d counts/s %d\r\n",
                   (unsigned int)ui8I,
                   (int)encoder_state(ui8I)->i32Position,
                   (int)encoder_state(ui8I)->i32Delta,
                   (int)encoder_state(ui8I)->i32CountsPerSec);
        if(psPower->bCurrentSenseInstalled)
        {
            dbg_printf("  current %u : %u mA (%u mV at IPROPI)\r\n",
                       (unsigned int)ui8I,
                       (unsigned int)psPower->ui16CurrentMa[ui8I],
                       (unsigned int)psPower->ui16IpropiMv[ui8I]);
        }
        else
        {
            dbg_printf("  current %u : N/A (sensor not installed)\r\n",
                       (unsigned int)ui8I);
        }
    }

    {
        int16_t  i16Lin;
        int16_t  i16Turn;
        uint32_t ui32Age;
        uint32_t ui32Frames;
        uint32_t ui32Stops;
        uint32_t ui32Rejects;

        rc_control_get(&i16Lin, &i16Turn, &ui32Age, &ui32Frames, &ui32Stops,
                       &ui32Rejects);
        dbg_printf("rc          : %s%s lin %d turn %d age %u ms ok %u stop %u rej %u\r\n",
                   rc_control_enabled() ? "ARMED" : "off",
                   rc_control_link_live() ? " live" : "",
                   (int)i16Lin,
                   (int)i16Turn,
                   (unsigned int)ui32Age,
                   (unsigned int)ui32Frames,
                   (unsigned int)ui32Stops,
                   (unsigned int)ui32Rejects);
    }

    for(ui8I = 0; ui8I < R6_CAM_COUNT; ui8I++)
    {
        const r6_cam_node_t *psNode = camera_protocol_node(ui8I);

        dbg_printf("camera %u    : %s rx %u crc %u bad %u tries %u err 0x%02x\r\n",
                   (unsigned int)(ui8I + 1u),
                   !psNode->bEnabled ? "DISABLED" :
                   (psNode->bOnline ? "online" : "OFFLINE"),
                   (unsigned int)psNode->ui32RxFrames,
                   (unsigned int)psNode->ui32CrcErrors,
                   (unsigned int)psNode->ui32BadFrames,
                   (unsigned int)psNode->ui8ResetTries,
                   (unsigned int)psNode->ui8ErrCode);
    }
}

void
status_log(void)
{
    const r6_power_state_t *psPower = power_monitor_state();
    const r6_cam_node_t *psCam1 = camera_protocol_node(0);
    const r6_cam_node_t *psCam2 = camera_protocol_node(1);

    dbg_printf("T=%u VS=%s CS=%s L=%d/%u R=%d/%u C=%u%u F=%04x\r\n",
               (unsigned int)(board_millis() / 1000u),
               psPower->bVoltageSenseInstalled ? "ON" : "OFF",
               psPower->bCurrentSenseInstalled ? "ON" : "OFF",
               (int)motor_ctrl_rpm(0),
               (unsigned int)motor_ctrl_duty(0),
               (int)motor_ctrl_rpm(1),
               (unsigned int)motor_ctrl_duty(1),
               psCam1->bOnline ? 1u : 0u,
               psCam2->bOnline ? 1u : 0u,
               (unsigned int)(safety_faults() & 0xFFFFu));
}

bool
status_selftest(void)
{
    static const uint8_t pui8Check[] = "123456789";
    uint16_t ui16Crc;
    uint32_t ui32Bad = 0u;
    uint16_t ui16Mv;
    uint8_t  pui8Frame[16];
    uint32_t ui32Len;

    /* CRC16/CCITT-FALSE check value is 0x29B1 for "123456789". */
    ui16Crc = r6_crc16_ccitt(pui8Check, 9u);
    dbg_printf("selftest crc16 : 0x%04x %s\r\n", (unsigned int)ui16Crc,
               (ui16Crc == 0x29B1u) ? "PASS" : "FAIL");
    if(ui16Crc != 0x29B1u)
    {
        ui32Bad++;
    }

    /* Divider maths: 1.260 V at the tap through 33k/10k is 5.418 V. */
    ui16Mv = power_divider_to_input_mv(1260u, 33000u, 10000u);
    dbg_printf("selftest div math: %u mV %s\r\n", (unsigned int)ui16Mv,
               (ui16Mv == 5418u) ? "PASS" : "FAIL");
    if(ui16Mv != 5418u)
    {
        ui32Bad++;
    }

    /* Frame build: header + payload + CRC, 8 + 1 + 2 = 11 bytes. */
    ui32Len = camera_protocol_build(pui8Frame, 0u, R6_CMD_SET_FPS, (const uint8_t*)"\x0F", 1u, 0x1234u);
    if((ui32Len == 11u) && (pui8Frame[0] == R6_CAM_SOF0) &&
       (pui8Frame[1] == R6_CAM_SOF1) && (pui8Frame[6] == 0x34u) &&
       (pui8Frame[7] == 0x12u))
    {
        dbg_printf("selftest frame : %u bytes PASS\r\n", (unsigned int)ui32Len);
    }
    else
    {
        dbg_printf("selftest frame : %u bytes FAIL\r\n", (unsigned int)ui32Len);
        ui32Bad++;
    }

    return(ui32Bad == 0u);
}

void status_phase3(void)
{
    float l, r, kp0, ki0, kp1, ki1;
    motor_ctrl_get_target_rpm(&l, &r);
    motor_ctrl_get_gains_side(0, &kp0, &ki0);
    motor_ctrl_get_gains_side(1, &kp1, &ki1);
    /* Schema is stable, integer scaling declared in PROTOCOL.md. */
    dbg_printf("Q3 v=133 ms=%u f=%u ok=%u rc=%u cl=%u lease=%u dt=%u "
               "cpL=%u cpR=%u sgL=%d sgR=%d "
               "pL=%d pR=%d dL=%d dR=%d rL=%d rR=%d uL=%d uR=%d "
               "tL=%d tR=%d oL=%u oR=%u aL=%u aR=%u phL=%u phR=%u "
               "runL=%u runR=%u kpL=%d kiL=%d kpR=%d kiR=%d drop=%u\r\n",
               (unsigned)board_millis(), (unsigned)safety_faults(),
               safety_motion_allowed()?1u:0u, rc_control_enabled()?1u:0u,
               motor_ctrl_get_closed_loop()?1u:0u, motor_ctrl_pc_active()?1u:0u,
               (unsigned)encoder_sample_ms(),
               (unsigned)(encoder_get_cpr(0)*10.0f+0.5f), (unsigned)(encoder_get_cpr(1)*10.0f+0.5f),
               (int)encoder_get_sign(0), (int)encoder_get_sign(1),
               (int)encoder_state(0)->i32Position, (int)encoder_state(1)->i32Position,
               (int)encoder_state(0)->i32Delta, (int)encoder_state(1)->i32Delta,
               (int)(motor_ctrl_rpm(0)*100.0f), (int)(motor_ctrl_rpm(1)*100.0f),
               (int)(encoder_state(0)->fInstantRpm*100.0f), (int)(encoder_state(1)->fInstantRpm*100.0f),
               (int)(l*100.0f), (int)(r*100.0f),
               (unsigned)motor_ctrl_duty(0), (unsigned)motor_ctrl_duty(1),
               (unsigned)motor_driver_get_duty(0), (unsigned)motor_driver_get_duty(1),
               motor_driver_get_ph_high(0)?1u:0u, motor_driver_get_ph_high(1)?1u:0u,
               motor_driver_is_driving(0)?1u:0u, motor_driver_is_driving(1)?1u:0u,
               (int)(kp0*100.0f), (int)(ki0*100.0f),
               (int)(kp1*100.0f), (int)(ki1*100.0f), (unsigned)g_ui32TxDropped);
}
