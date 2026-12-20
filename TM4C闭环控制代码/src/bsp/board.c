/******************************************************************************
 * board.c - clock, 1 ms tick, GPIO unlock helper, RGB LED, delays.
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_gpio.h"
#include "inc/hw_ints.h"

#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"

#include "board_config.h"
#include "bsp/board.h"

static volatile uint32_t g_ui32Millis = 0;

/******************************************************************************
 * SysTick interrupt: the only timebase in the system. Everything else is
 * derived from it, so the whole scheduler stops if this stops.
 *****************************************************************************/
void
SysTickIntHandler(void)
{
    g_ui32Millis++;
}

uint32_t
board_millis(void)
{
    return(g_ui32Millis);
}

bool
board_elapsed(uint32_t ui32Since, uint32_t ui32IntervalMs)
{
    /* Unsigned subtraction is wrap-safe as long as one interval is < 2^31 ms. */
    return((uint32_t)(g_ui32Millis - ui32Since) >= ui32IntervalMs);
}

void
board_delay_ms(uint32_t ui32Ms)
{
    /* SysCtlDelay() burns 3 cycles per loop iteration. */
    SysCtlDelay((R6_SYSCLK_HZ / 3000u) * ui32Ms);
}

void
board_led_set(bool bRed, bool bGreen, bool bBlue)
{
    /* Active low on the LaunchPad. */
    uint8_t ui8Val = 0;

    if(!bRed)
    {
        ui8Val |= R6_LED_R;
    }
    if(!bGreen)
    {
        ui8Val |= R6_LED_G;
    }
    if(!bBlue)
    {
        ui8Val |= R6_LED_B;
    }
    GPIOPinWrite(R6_LED_PORT, R6_LED_R | R6_LED_G | R6_LED_B, ui8Val);
}

/******************************************************************************
 * Unlock one port's commit register.
 *
 * Pins that come out of reset as NMI or JTAG keep their GPIOCR bit clear. While
 * that bit is clear every write to AFSEL/DEN/PUR/PDR of that pin is dropped:
 * the pin just stays an input and the peripheral connected to it is dead. The
 * unlock is a three-write sequence (datasheet GPIOLOCK/GPIOCR), and the port is
 * re-locked afterwards so a stray write cannot break the pin later.
 *
 * Only used for PD7 (NMI, left encoder B) here - call it again if another
 * locked pin is ever added.
 *****************************************************************************/
void
board_gpio_unlock(uint32_t ui32Port, uint8_t ui8Pins)
{
    HWREG(ui32Port + GPIO_O_LOCK) = GPIO_LOCK_KEY;
    HWREG(ui32Port + GPIO_O_CR) |= ui8Pins;
    HWREG(ui32Port + GPIO_O_LOCK) = 0u;
}

void
board_init(void)
{
    /* 80 MHz from the 16 MHz crystal through the PLL, no USB. */
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_OSC_MAIN |
                   SYSCTL_XTAL_16MHZ);

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF))
    {
    }
    GPIOPinTypeGPIOOutput(R6_LED_PORT, R6_LED_R | R6_LED_G | R6_LED_B);
    board_led_set(false, false, false);

    /* 1 ms system tick. */
    SysTickPeriodSet(R6_SYSCLK_HZ / 1000u);
    SysTickIntEnable();
    SysTickEnable();

    IntMasterEnable();
}
