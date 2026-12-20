/******************************************************************************
 * camera_protocol.c - frame codec, node state and failure handling.
 *
 * Failure policy (doc 4.3), implemented exactly:
 *   - no answer to a poll       -> poll again next cycle (no immediate reset)
 *   - heartbeat older than 2 s  -> node offline -> one RESET/EN pulse
 *   - still offline after N     -> stop resetting, raise a fault and report
 *     pulses                       (never restart forever)
 *   - valid frame received      -> clear the offline state and the retry count
 *****************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "board_config.h"
#include "bsp/board.h"
#include "camera/camera_uart.h"
#include "camera/camera_protocol.h"
#include "safety/safety_manager.h"
#include "control/rc_control.h"

/* Per-node receive state machine. */
typedef enum
{
    RX_SOF0 = 0,
    RX_SOF1,
    RX_VER,
    RX_NODE,
    RX_CMD,
    RX_LEN,
    RX_SEQ_L,
    RX_SEQ_H,
    RX_DATA,
    RX_CRC_L,
    RX_CRC_H
} rx_state_t;

typedef struct
{
    rx_state_t eState;
    uint8_t  ui8Ver;
    uint8_t  ui8Node;
    uint8_t  ui8Cmd;
    uint8_t  ui8Len;
    uint8_t  ui8Idx;
    uint8_t  ui8CrcCalc;
    uint16_t ui16Seq;
    uint16_t ui16CrcRx;
    uint8_t  pui8Data[R6_CAM_MAX_PAYLOAD];
    /* bytes of the frame seen so far, for CRC calculation without a copy */
    uint8_t  pui8Raw[R6_CAM_OVERHEAD + R6_CAM_MAX_PAYLOAD];
    uint8_t  ui8RawLen;
    uint32_t ui32ByteMs;
} rx_ctx_t;

static r6_cam_node_t g_sNode[R6_CAM_COUNT];

/* Decoded RC/control frames are consumed synchronously by rc_control. */
static rx_ctx_t      g_sRx[R6_CAM_COUNT];
static uint32_t      g_ui32LastPollMs[R6_CAM_COUNT];
static uint32_t      g_ui32LastOverflow[R6_CAM_COUNT];

uint16_t
r6_crc16_ccitt(const uint8_t *pui8Data, uint32_t ui32Len)
{
    uint16_t ui16Crc = 0xFFFFu;
    uint32_t ui32I;
    uint8_t  ui8Bit;

    for(ui32I = 0; ui32I < ui32Len; ui32I++)
    {
        ui16Crc ^= (uint16_t)((uint16_t)pui8Data[ui32I] << 8);
        for(ui8Bit = 0; ui8Bit < 8u; ui8Bit++)
        {
            if(ui16Crc & 0x8000u)
            {
                ui16Crc = (uint16_t)((ui16Crc << 1) ^ 0x1021u);
            }
            else
            {
                ui16Crc = (uint16_t)(ui16Crc << 1);
            }
        }
    }
    return(ui16Crc);
}

uint32_t
camera_protocol_build(uint8_t *pui8Out, uint8_t ui8Node, uint8_t ui8Cmd,
                      const uint8_t *pui8Data, uint8_t ui8Len, uint16_t ui16Seq)
{
    uint32_t ui32I;
    uint32_t ui32Pos = 0;
    uint16_t ui16Crc;

    if(!pui8Out || ui8Node>=R6_CAM_COUNT || (ui8Len && !pui8Data) || ui8Len > R6_CAM_MAX_PAYLOAD)
    {
        return(0);
    }

    pui8Out[ui32Pos++] = R6_CAM_SOF0;
    pui8Out[ui32Pos++] = R6_CAM_SOF1;
    pui8Out[ui32Pos++] = R6_CAM_VERSION;
    pui8Out[ui32Pos++] = ui8Node;
    pui8Out[ui32Pos++] = ui8Cmd;
    pui8Out[ui32Pos++] = ui8Len;
    pui8Out[ui32Pos++] = (uint8_t)(ui16Seq & 0xFFu);
    pui8Out[ui32Pos++] = (uint8_t)((ui16Seq >> 8) & 0xFFu);
    for(ui32I = 0; ui32I < ui8Len; ui32I++)
    {
        pui8Out[ui32Pos++] = pui8Data[ui32I];
    }

    ui16Crc = r6_crc16_ccitt(&pui8Out[2], ui32Pos - 2u);
    pui8Out[ui32Pos++] = (uint8_t)(ui16Crc & 0xFFu);
    pui8Out[ui32Pos++] = (uint8_t)((ui16Crc >> 8) & 0xFFu);
    return(ui32Pos);
}

void
camera_protocol_init(void)
{
    uint8_t ui8I;

    camera_uart_init();

    memset(g_sNode, 0, sizeof(g_sNode));
    memset(g_sRx, 0, sizeof(g_sRx));
    memset(g_ui32LastOverflow, 0, sizeof(g_ui32LastOverflow));

    for(ui8I = 0; ui8I < R6_CAM_COUNT; ui8I++)
    {
        g_sRx[ui8I].eState = RX_SOF0;
        g_sNode[ui8I].bOnline = false;
        g_sNode[ui8I].ui16SeqTx = 0;
        g_sNode[ui8I].bEnabled = (ui8I == 0u) ? (R6_CAM1_PRESENT != 0u)
                                              : (R6_CAM2_PRESENT != 0u);
        g_sNode[ui8I].ui32LastRxMs = board_millis();
        g_ui32LastPollMs[ui8I] = board_millis();
    }
}

void
camera_protocol_set_enabled(uint8_t ui8Node, bool bEnabled)
{
    r6_cam_node_t *psNode = &g_sNode[ui8Node & 1u];

    psNode->bEnabled = bEnabled;
    if(!bEnabled)
    {
        if(ui8Node==0u) { rc_control_set_enabled(false); }
        psNode->bOnline = false;
        psNode->bResetting = false;
        psNode->ui8ErrCode = 0u;
        camera_uart_set_reset(ui8Node & 1u, false);
    }
    psNode->ui32LastRxMs = board_millis();
}

bool
camera_protocol_is_enabled(uint8_t ui8Node)
{
    return(g_sNode[ui8Node & 1u].bEnabled);
}

/******************************************************************************
 * Feed one byte through the frame state machine. Returns true when a frame
 * with a valid CRC completed and has been applied.
 *****************************************************************************/
static bool
camera_protocol_byte(uint8_t ui8NodeIdx, uint8_t ui8Byte)
{
    rx_ctx_t *psRx = &g_sRx[ui8NodeIdx];
    r6_cam_node_t *psNode = &g_sNode[ui8NodeIdx];
    uint16_t ui16CrcCalc;

    if(psRx->eState!=RX_SOF0 && (uint32_t)(board_millis()-psRx->ui32ByteMs)>50u)
    { psRx->eState=RX_SOF0; psRx->ui8RawLen=0; }
    psRx->ui32ByteMs=board_millis();
    switch(psRx->eState)
    {
    case RX_SOF0:
        if(ui8Byte == R6_CAM_SOF0)
        {
            psRx->pui8Raw[0] = ui8Byte;
            psRx->ui8RawLen = 1;
            psRx->eState = RX_SOF1;
        }
        break;

    case RX_SOF1:
        if(ui8Byte == R6_CAM_SOF1)
        {
            psRx->pui8Raw[1] = ui8Byte;
            psRx->ui8RawLen = 2;
            psRx->eState = RX_VER;
        }
        else if(ui8Byte == R6_CAM_SOF0)
        {
            /* A5 A5 ... : stay here, the second byte may still start a frame */
            psRx->ui8RawLen = 1;
        }
        else
        {
            psRx->eState = RX_SOF0;
            psRx->ui8RawLen = 0;
        }
        break;

    case RX_VER:
        psRx->ui8Ver = ui8Byte;
        psRx->pui8Raw[2] = ui8Byte;     /* CRC covers VER..data: this byte counts */
        psRx->ui8RawLen = 3;
        psRx->eState = (ui8Byte == R6_CAM_VERSION) ? RX_NODE : RX_SOF0;
        if(ui8Byte != R6_CAM_VERSION)
        {
            psNode->ui32BadFrames++;
            psRx->ui8RawLen = 0;
        }
        break;

    case RX_NODE:
        psRx->ui8Node = ui8Byte;
        psRx->pui8Raw[3] = ui8Byte;
        psRx->ui8RawLen = 4;
        psRx->eState = (ui8Byte == (ui8NodeIdx)) ? RX_CMD : RX_SOF0;
        if(ui8Byte != (uint8_t)ui8NodeIdx)
        {
            /* Frame from the other link or a mis-addressed node. */
            psNode->ui32BadFrames++;
            psRx->ui8RawLen = 0;
        }
        break;

    case RX_CMD:
        psRx->ui8Cmd = ui8Byte;
        psRx->pui8Raw[4] = ui8Byte;
        psRx->ui8RawLen = 5;
        psRx->eState = RX_LEN;
        break;

    case RX_LEN:
        psRx->ui8Len = ui8Byte;
        psRx->pui8Raw[5] = ui8Byte;
        psRx->ui8RawLen = 6;
        if(ui8Byte > R6_CAM_MAX_PAYLOAD)
        {
            psNode->ui32BadFrames++;
            psRx->eState = RX_SOF0;
            psRx->ui8RawLen = 0;
            break;
        }
        psRx->ui8Idx = 0;
        psRx->eState = RX_SEQ_L;
        break;

    case RX_SEQ_L:
        psRx->ui16Seq = ui8Byte;
        psRx->pui8Raw[6] = ui8Byte;
        psRx->ui8RawLen = 7;
        psRx->eState = RX_SEQ_H;
        break;

    case RX_SEQ_H:
        psRx->ui16Seq |= (uint16_t)((uint16_t)ui8Byte << 8);
        psRx->pui8Raw[7] = ui8Byte;
        psRx->ui8RawLen = 8;
        psRx->eState = (psRx->ui8Len == 0u) ? RX_CRC_L : RX_DATA;
        break;

    case RX_DATA:
        psRx->pui8Data[psRx->ui8Idx] = ui8Byte;
        psRx->pui8Raw[R6_CAM_OVERHEAD + psRx->ui8Idx] = ui8Byte;
        psRx->ui8Idx++;
        psRx->ui8RawLen = (uint8_t)(R6_CAM_OVERHEAD + psRx->ui8Idx);
        if(psRx->ui8Idx >= psRx->ui8Len)
        {
            psRx->eState = RX_CRC_L;
        }
        break;

    case RX_CRC_L:
        psRx->ui16CrcRx = ui8Byte;
        psRx->eState = RX_CRC_H;
        break;

    case RX_CRC_H:
        psRx->ui16CrcRx |= (uint16_t)((uint16_t)ui8Byte << 8);
        psRx->eState = RX_SOF0;

        /* CRC covers VER..last data byte, i.e. everything after the two SOF
         * bytes and before the CRC itself. pui8Raw[2] is the VERSION byte: it
         * has to have been stored, or every frame fails CRC. */
        ui16CrcCalc = r6_crc16_ccitt(&psRx->pui8Raw[2],
                                     (uint32_t)psRx->ui8RawLen - 2u);
        if(ui16CrcCalc != psRx->ui16CrcRx)
        {
            psNode->ui32CrcErrors++;
            return(false);
        }

        /* --- valid frame: apply it ------------------------------------ */
        psNode->ui32RxFrames++;
        psNode->ui32LastRxMs = board_millis();
        psNode->bOnline = true;
        psNode->ui8ResetTries = 0;

        switch(psRx->ui8Cmd)
        {
        case R6_REPLY_STATUS:
            if(psRx->ui8Len >= 4u)
            {
                psNode->ui8InitState = psRx->pui8Data[0];
                psNode->ui8StreamState = psRx->pui8Data[1];
                psNode->ui8WifiState = psRx->pui8Data[2];
                psNode->ui8ErrCode = psRx->pui8Data[3];
            }
            break;

        case R6_REPLY_PONG:
            break;

        case R6_CMD_RC_CONTROL:
        case R6_CMD_RC_STATE:
            if(ui8NodeIdx==0u) { rc_control_receive(psRx->ui8Cmd,psRx->pui8Data,psRx->ui8Len,psRx->ui16Seq); }
            break;

        default:
            /* Unknown but well-formed reply: counted, ignored. */
            break;
        }
        return(true);
    }

    return(false);
}

void
camera_protocol_poll(void)
{
    uint8_t ui8Node;
    uint32_t ui32Budget;
    uint32_t ui32Now = board_millis();

    for(ui8Node = 0; ui8Node < R6_CAM_COUNT; ui8Node++)
    {
        uint8_t ui8Byte;
        r6_cam_node_t *psNode = &g_sNode[ui8Node];

        if(!psNode->bEnabled)
        {
            continue;
        }

        /* Release a RESET/EN pulse as soon as it has been held long enough.
         * This lives here (10 ms task) and not in the 500 ms supervision task,
         * otherwise the pulse would last a full half second. */
        if(psNode->bResetting &&
           ((uint32_t)(ui32Now - psNode->ui32ResetStartMs) >= R6_CAM_RESET_LOW_MS))
        {
            camera_uart_set_reset(ui8Node, false);
            psNode->bResetting = false;
            psNode->ui32LastRxMs = ui32Now;   /* fresh heartbeat window */
        }

        if(camera_uart_overflow(ui8Node)!=g_ui32LastOverflow[ui8Node])
        {
            g_ui32LastOverflow[ui8Node]=camera_uart_overflow(ui8Node);
            g_sRx[ui8Node].eState=RX_SOF0;
            if(ui8Node==0u) { rc_control_set_enabled(false); }
        }
        /* Bounded per call so a chatty/garbage node cannot starve the loop. */
        ui32Budget = R6_CAM_RX_RING_SIZE;
        while((ui32Budget-- > 0u) && camera_uart_read(ui8Node, &ui8Byte))
        {
            (void)camera_protocol_byte(ui8Node, ui8Byte);
        }
    }
}

bool
camera_protocol_send(uint8_t ui8Node, uint8_t ui8Cmd, const uint8_t *pui8Data,
                     uint8_t ui8Len)
{
    uint8_t pui8Frame[R6_CAM_OVERHEAD + R6_CAM_MAX_PAYLOAD + R6_CAM_CRC_LEN];
    uint32_t ui32Len;
    uint32_t ui32Sent;
    r6_cam_node_t *psNode = &g_sNode[ui8Node & 1u];

    ui32Len = camera_protocol_build(pui8Frame, ui8Node, ui8Cmd, pui8Data,
                                    ui8Len, psNode->ui16SeqTx);
    if(ui32Len == 0u)
    {
        return(false);
    }

    ui32Sent = camera_uart_write(ui8Node, pui8Frame, ui32Len);
    if(ui32Sent == ui32Len)
    {
        psNode->ui32TxFrames++;
        psNode->ui16SeqTx++;
        return(true);
    }
    return(false);
}

bool camera_protocol_ping(uint8_t ui8Node)      { return(camera_protocol_send(ui8Node, R6_CMD_PING, 0, 0)); }
bool camera_protocol_status(uint8_t ui8Node)    { return(camera_protocol_send(ui8Node, R6_CMD_GET_STATUS, 0, 0)); }
bool camera_protocol_camera_init(uint8_t ui8Node){ return(camera_protocol_send(ui8Node, R6_CMD_CAMERA_INIT, 0, 0)); }
bool camera_protocol_reset(uint8_t ui8Node)     { return(camera_protocol_send(ui8Node, R6_CMD_RESET, 0, 0)); }

bool
camera_protocol_stream(uint8_t ui8Node, bool bStart)
{
    return(camera_protocol_send(ui8Node,
                                bStart ? R6_CMD_STREAM_START : R6_CMD_STREAM_STOP,
                                0, 0));
}

bool
camera_protocol_set_fps(uint8_t ui8Node, uint8_t ui8Fps)
{
    return(camera_protocol_send(ui8Node, R6_CMD_SET_FPS, &ui8Fps, 1));
}

bool
camera_protocol_set_resolution(uint8_t ui8Node, uint8_t ui8Mode)
{
    return(camera_protocol_send(ui8Node, R6_CMD_SET_RESOLUTION, &ui8Mode, 1));
}

const r6_cam_node_t *
camera_protocol_node(uint8_t ui8Node)
{
    return(&g_sNode[ui8Node & 1u]);
}

/******************************************************************************
 * 500 ms supervision task.
 *****************************************************************************/
void
camera_protocol_task(void)
{
    uint8_t ui8I;
    uint32_t ui32Now = board_millis();

    camera_protocol_poll();

    for(ui8I = 0; ui8I < R6_CAM_COUNT; ui8I++)
    {
        r6_cam_node_t *psNode = &g_sNode[ui8I];

        if(!psNode->bEnabled)
        {
            continue;
        }

        /* A pulse still in progress is finished by camera_protocol_poll(). */
        if(psNode->bResetting)
        {
            continue;
        }

        /* Heartbeat check. */
        if((uint32_t)(ui32Now - psNode->ui32LastRxMs) > R6_CAM_HB_TIMEOUT_MS)
        {
            bool bWasOnline = psNode->bOnline;

            psNode->bOnline = false;

            if(psNode->ui8ResetTries < R6_CAM_MAX_RESET_TRIES)
            {
                camera_uart_set_reset(ui8I, true);
                psNode->bResetting = true;
                psNode->ui32ResetStartMs = ui32Now;
                psNode->ui8ResetTries++;
                psNode->ui32LastRxMs = ui32Now;
            }
            else if(bWasOnline || (psNode->ui8ErrCode == 0u))
            {
                /* Retries exhausted: stop touching the node and raise a fault
                 * that only an operator can clear (doc 4.3: no infinite
                 * restart). */
                psNode->ui8ErrCode = (uint8_t)(0xF0u | ui8I);
                safety_trigger((ui8I == 0u) ? R6_FAULT_CAM1 : R6_FAULT_CAM2);
            }
            continue;
        }

        /* Normal operation: one status poll per supervision cycle. */
        if((uint32_t)(ui32Now - g_ui32LastPollMs[ui8I]) >= R6_CAM_POLL_MS)
        {
            g_ui32LastPollMs[ui8I] = ui32Now;
            (void)camera_protocol_status(ui8I);
        }
    }
}

