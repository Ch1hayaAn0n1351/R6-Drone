/******************************************************************************
 * rc_control.h - drive the robot from the ESP32-CAM web page.
 *
 * Session-bound phone ARM/DISARM/ESTOP/RESET/STATUS and 20 Hz motion.
 * Phone RC uses the same linear-RPM/turn mix as the local PI controller.
 * Each wheel is closed-loop controlled from calibrated QEI feedback while
 * remotely armed. Status flags report closed-loop capability and active mode.
 ******************************************************************************/

#ifndef CONTROL_RC_CONTROL_H
#define CONTROL_RC_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

#define R6_RC_ARM 1u
#define R6_RC_DISARM 2u
#define R6_RC_ESTOP 3u
#define R6_RC_RESET_ESTOP 4u
#define R6_RC_STATUS 5u
#define R6_RC_STATUS_CL_CAPABLE 0x20u
#define R6_RC_STATUS_CL_ACTIVE  0x40u
void rc_control_receive(uint8_t cmd,const uint8_t *data,uint8_t len,uint16_t seq);
void rc_control_status(void);
void rc_control_init(void);
void rc_control_task(void);

/* Console "Y <0|1>". Disarming actively brakes both motors. */
void rc_control_set_enabled(bool bEnable);
bool rc_control_enabled(void);
bool rc_control_link_live(void);

void rc_control_get(int16_t *pi16LinRpm, int16_t *pi16TurnPercent,
                    uint32_t *pui32AgeMs, uint32_t *pui32Frames,
                    uint32_t *pui32Stops, uint32_t *pui32Rejects);

#endif /* CONTROL_RC_CONTROL_H */
