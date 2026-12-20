/******************************************************************************
 * camera_protocol.h - link layer between the TM4C and the two camera nodes.
 *
 * Frame (doc section 4.2):
 *   offset 0  1   2     3      4     5     6  7    8..      last
 *          A5 5A  VER   NODE   CMD   LEN   SEQ(LE) DATA     CRC16(LE)
 *
 * CRC16 is CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final xor)
 * computed over VER..last data byte. Check value for "123456789" is 0x29B1 -
 * the firmware self-test asserts that, and tests/test_protocol.py checks the
 * same vector on the host.
 *****************************************************************************/

#ifndef CAMERA_CAMERA_PROTOCOL_H
#define CAMERA_CAMERA_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#include "board_config.h"

#define R6_CAM_SOF0             0xA5u
#define R6_CAM_SOF1             0x5Au
#define R6_CAM_VERSION          0x01u
#define R6_CAM_OVERHEAD         8u      /* SOF(2)+VER+NODE+CMD+LEN+SEQ(2) */
#define R6_CAM_CRC_LEN          2u

typedef enum
{
    R6_CMD_PING            = 0x01,
    R6_CMD_CAMERA_INIT     = 0x02,
    R6_CMD_STREAM_START    = 0x03,
    R6_CMD_STREAM_STOP     = 0x04,
    R6_CMD_SET_FPS         = 0x05,
    R6_CMD_SET_RESOLUTION  = 0x06,
    R6_CMD_GET_STATUS      = 0x07,
    R6_CMD_RESET           = 0x08,
    /* Phone v3: 0x90 has exact 13-byte session/epoch motion payload;
     * 0x91 is 9-byte control; 0x92 is 26-byte state confirmation. */
    R6_CMD_RC_STATE        = 0x90,
    R6_CMD_RC_CONTROL      = 0x91,
    R6_REPLY_RC_STATUS     = 0x92,
    R6_REPLY_PONG          = 0x81,
    R6_REPLY_STATUS        = 0x82
} r6_cam_cmd_t;

typedef struct
{
    uint8_t  ui8Version;
    uint8_t  ui8Node;
    uint8_t  ui8Cmd;
    uint8_t  ui8Len;
    uint16_t ui16Seq;
    uint8_t  pui8Data[R6_CAM_MAX_PAYLOAD];
} r6_cam_frame_t;

typedef struct
{
    uint32_t ui32RxFrames;
    uint32_t ui32CrcErrors;
    uint32_t ui32BadFrames;
    uint32_t ui32TxFrames;
    uint32_t ui32LastRxMs;
    uint32_t ui32ResetStartMs;
    uint16_t ui16SeqTx;
    uint8_t  ui8InitState;
    uint8_t  ui8StreamState;
    uint8_t  ui8WifiState;
    uint8_t  ui8ErrCode;
    uint8_t  ui8ResetTries;
    bool     bOnline;
    bool     bResetting;
    bool     bEnabled;          /* false = link not fitted: no poll, no fault */
    uint8_t  ui8Fps;
    uint8_t  ui8Resolution;
} r6_cam_node_t;

void     camera_protocol_init(void);

/* 500 ms task: parse received bytes, poll status, watch heartbeats, reset. */
void     camera_protocol_task(void);

/* Consume everything the UART rings hold (also called from the 10 ms task so a
 * slow main loop cannot overflow a 256 byte ring). */
void     camera_protocol_poll(void);

/* Fit or remove a camera link at run time (console "N <1|2> <0|1>").
 * A disabled node is not polled, not reset and never raises a fault, which is
 * what you want while only one ESP32-CAM is on the bench. */
void     camera_protocol_set_enabled(uint8_t ui8Node, bool bEnabled);
bool     camera_protocol_is_enabled(uint8_t ui8Node);

bool     camera_protocol_send(uint8_t ui8Node, uint8_t ui8Cmd,
                              const uint8_t *pui8Data, uint8_t ui8Len);

/* Convenience wrappers for the commands the doc requires. */
bool     camera_protocol_ping(uint8_t ui8Node);
bool     camera_protocol_status(uint8_t ui8Node);
bool     camera_protocol_stream(uint8_t ui8Node, bool bStart);
bool     camera_protocol_camera_init(uint8_t ui8Node);
bool     camera_protocol_reset(uint8_t ui8Node);
bool     camera_protocol_set_fps(uint8_t ui8Node, uint8_t ui8Fps);
bool     camera_protocol_set_resolution(uint8_t ui8Node, uint8_t ui8Mode);

const r6_cam_node_t *camera_protocol_node(uint8_t ui8Node);

/* Pure helpers - used by the boot self-test and the host-side test script. */
uint16_t r6_crc16_ccitt(const uint8_t *pui8Data, uint32_t ui32Len);
uint32_t camera_protocol_build(uint8_t *pui8Out, uint8_t ui8Node, uint8_t ui8Cmd,
                               const uint8_t *pui8Data, uint8_t ui8Len,
                               uint16_t ui16Seq);

#endif /* CAMERA_CAMERA_PROTOCOL_H */
