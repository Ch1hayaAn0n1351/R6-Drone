/******************************************************************************
 * camera_uart.c - ring-buffered RX + bounded TX for the two camera links.
 *
 * Wiring (doc section 2.3): TM4C TX -> node RX, TM4C RX <- node TX, common GND,
 * 3.3 V levels. UART1 = PB0/PB1 (J1.3/J1.4); UART7 = PE0/PE1 (J2.3/J3.7).
 *
 * WARNING for PB0/PB1: on the LaunchPad those nets also reach the USB ID/VBUS
 * front end through R25/R29. With those resistors fitted (they are not, from
 * the factory) the pins must stay in USB pin mode or the board can be damaged.
 * See docs/03-open-questions.md, item HW-3.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_ints.h"

#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/pin_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/uart.h"

#include "board_config.h"
#include "camera/camera_uart.h"

typedef struct
{
    uint32_t ui32Base;
    volatile uint8_t ui8Buf[R6_CAM_RX_RING_SIZE];
    volatile uint16_t ui16Head;
    volatile uint16_t ui16Tail;
    volatile uint32_t ui32Overflow;
} r6_cam_ring_t;

static r6_cam_ring_t g_sRing[R6_CAM_COUNT];

static void
camera_uart_isr(uint8_t ui8Node)
{
    r6_cam_ring_t *psRing = &g_sRing[ui8Node];
    uint32_t ui32Status = UARTIntStatus(psRing->ui32Base, true);

    UARTIntClear(psRing->ui32Base, ui32Status);

    while(UARTCharsAvail(psRing->ui32Base))
    {
        int32_t i32Ch = UARTCharGetNonBlocking(psRing->ui32Base);

        if(i32Ch < 0)
        {
            break;
        }
        if((uint16_t)(psRing->ui16Head + 1u) % R6_CAM_RX_RING_SIZE ==
           psRing->ui16Tail)
        {
            /* Ring full: drop the byte and count it. Dropping is safer than
             * overwriting the oldest sample, which would corrupt framing for
             * a whole frame instead of one byte. */
            psRing->ui32Overflow++;
            continue;
        }
        psRing->ui8Buf[psRing->ui16Head] = (uint8_t)i32Ch;
        psRing->ui16Head = (uint16_t)((psRing->ui16Head + 1u) % R6_CAM_RX_RING_SIZE);
    }
}

void
UART1IntHandler(void)
{
    camera_uart_isr(0);
}

void
UART7IntHandler(void)
{
    camera_uart_isr(1);
}

void
camera_uart_init(void)
{
    uint8_t ui8I;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART7);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_UART1) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_UART7) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB) ||
          !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE))
    {
    }

    /* Node 1: UART1 on PB0/PB1 */
    GPIOPinConfigure(GPIO_PB0_U1RX);
    GPIOPinConfigure(GPIO_PB1_U1TX);
    GPIOPinTypeUART(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    /* Node 2: UART7 on PE0/PE1 */
    GPIOPinConfigure(GPIO_PE0_U7RX);
    GPIOPinConfigure(GPIO_PE1_U7TX);
    GPIOPinTypeUART(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    g_sRing[0].ui32Base = R6_CAM1_BASE;
    g_sRing[1].ui32Base = R6_CAM2_BASE;

    for(ui8I = 0; ui8I < R6_CAM_COUNT; ui8I++)
    {
        g_sRing[ui8I].ui16Head = 0;
        g_sRing[ui8I].ui16Tail = 0;
        g_sRing[ui8I].ui32Overflow = 0;

        UARTConfigSetExpClk(g_sRing[ui8I].ui32Base, R6_SYSCLK_HZ, R6_CAM_BAUD,
                            (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                             UART_CONFIG_PAR_NONE));
        UARTFIFOLevelSet(g_sRing[ui8I].ui32Base, UART_FIFO_TX4_8,
                         UART_FIFO_RX4_8);
        UARTFIFOEnable(g_sRing[ui8I].ui32Base);
        UARTIntClear(g_sRing[ui8I].ui32Base, 0xFFFFFFFFu);
        UARTIntEnable(g_sRing[ui8I].ui32Base, UART_INT_RX | UART_INT_RT);
    }

    IntEnable(INT_UART1);
    IntEnable(INT_UART7);

    /* RESET/EN lines, idle high (nodes running). */
    GPIOPinTypeGPIOOutput(R6_CAM1_RESET_PORT,
                          R6_CAM1_RESET_PIN | R6_CAM2_RESET_PIN);
    GPIOPinWrite(R6_CAM1_RESET_PORT,
                 R6_CAM1_RESET_PIN | R6_CAM2_RESET_PIN,
                 R6_CAM1_RESET_PIN | R6_CAM2_RESET_PIN);
}

int
camera_uart_read(uint8_t ui8Node, uint8_t *pui8Byte)
{
    r6_cam_ring_t *psRing = &g_sRing[ui8Node & 1u];

    if(psRing->ui16Tail == psRing->ui16Head)
    {
        return(0);
    }
    *pui8Byte = psRing->ui8Buf[psRing->ui16Tail];
    psRing->ui16Tail = (uint16_t)((psRing->ui16Tail + 1u) % R6_CAM_RX_RING_SIZE);
    return(1);
}

uint32_t
camera_uart_write(uint8_t ui8Node, const uint8_t *pui8Buf, uint32_t ui32Len)
{
    r6_cam_ring_t *psRing = &g_sRing[ui8Node & 1u];
    uint32_t ui32Sent = 0;
    uint32_t ui32Guard;

    while(ui32Sent < ui32Len)
    {
        /* Bounded wait for FIFO space: a stuck node must not hang the firmware.
         * 115200 bps ~ 87 us per byte, so 2000 polls is already generous. */
        ui32Guard = 2000u;
        while(!UARTCharPutNonBlocking(psRing->ui32Base, pui8Buf[ui32Sent]))
        {
            if(--ui32Guard == 0u)
            {
                return(ui32Sent);
            }
        }
        ui32Sent++;
    }
    return(ui32Sent);
}

void
camera_uart_set_reset(uint8_t ui8Node, bool bAssert)
{
    uint8_t ui8Pin = (ui8Node == 0u) ? R6_CAM1_RESET_PIN : R6_CAM2_RESET_PIN;

    /* Active low: assert = drive 0. */
    GPIOPinWrite(R6_CAM1_RESET_PORT, ui8Pin, bAssert ? 0 : ui8Pin);
}

uint32_t
camera_uart_overflow(uint8_t ui8Node)
{
    return(g_sRing[ui8Node & 1u].ui32Overflow);
}
