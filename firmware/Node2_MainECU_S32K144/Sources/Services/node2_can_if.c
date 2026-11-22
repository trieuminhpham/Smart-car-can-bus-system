/* Services/node2_can_if.c */
#include "node2_can_if.h"
#include "ptmcan_driver.h"
#include "can_codec.h"
#include "sdk_project_config.h"

#define MB_RX_CRASH             (0U)    /* 0x020 */
#define MB_RX_AEB               (1U)    /* 0x050 */
#define MB_RX_MANUAL            (2U)    /* 0x100 */
#define MB_RX_MODE              (3U)    /* 0x120 */
#define MB_TX_HEARTBEAT         (8U)    /* 0x701 */

static volatile can_msg_manual_t s_latestManual = { 0U, 0, DRIVE_DIR_STOP };
static volatile uint32_t         s_lastManualTick = 0U;
static volatile bool             s_hasNewManual   = false;

static void can0_rx_isr_callback(uint8_t instance, uint8_t mb_idx, const ptmcan_msgbuff_t *rx_msg)
{
    (void)instance;
    (void)mb_idx;

    if (rx_msg->msg_id == CAN_ID_MANUAL_CONTROL)
    {
        can_msg_manual_t tmp;
        if (CAN_Unpack_ManualControl(rx_msg->data, rx_msg->data_len, &tmp))
        {
            s_latestManual   = tmp;
            s_lastManualTick = OSIF_GetMilliseconds();
            s_hasNewManual   = true;
        }
    }
}

bool Node2_CAN_Init(void)
{
    ptmcan_user_config_t cfg = {
        .max_num_mb          = 16U,
        .clk_src             = PTMCAN_CLK_SRC_OSC,
        .bitrate             = PTMCAN_BITRATE_500KBPS_8MHz,
        .enable_loopback     = false,
        .enable_abort        = true,
        .enable_rx_interrupt = true
    };

    if (PTMCAN_Init(PTMCAN_INSTANCE_0, &cfg) != STATUS_SUCCESS)
    {
        return false;
    }

    PTMCAN_RegisterRxCallback(PTMCAN_INSTANCE_0, can0_rx_isr_callback);

    /* Gom cau hinh cac Mailbox trong 1 lan Freeze Mode */
    (void)PTMCAN_Stop(PTMCAN_INSTANCE_0);
    (void)PTMCAN_ConfigRxMB(PTMCAN_INSTANCE_0, MB_RX_CRASH,  CAN_ID_CRASH_EVENT);
    (void)PTMCAN_ConfigRxMB(PTMCAN_INSTANCE_0, MB_RX_AEB,    CAN_ID_AEB_TRIGGER);
    (void)PTMCAN_ConfigRxMB(PTMCAN_INSTANCE_0, MB_RX_MANUAL, CAN_ID_MANUAL_CONTROL);
    (void)PTMCAN_ConfigRxMB(PTMCAN_INSTANCE_0, MB_RX_MODE,   CAN_ID_AUTO_MODE_CMD);
    (void)PTMCAN_ConfigTxMB(PTMCAN_INSTANCE_0, MB_TX_HEARTBEAT);
    (void)PTMCAN_Start(PTMCAN_INSTANCE_0);

    return true;
}

bool Node2_CAN_GetManualCmd(can_msg_manual_t *out_cmd, uint32_t *out_rx_tick_ms)
{
    if (out_rx_tick_ms != NULL)
    {
        *out_rx_tick_ms = s_lastManualTick;
    }

    if (!s_hasNewManual)
    {
        return false;
    }

    /* Doc atomic du lieu chia se voi ISR */
    INT_SYS_DisableIRQGlobal();
    *out_cmd       = s_latestManual;
    s_hasNewManual = false;
    INT_SYS_EnableIRQGlobal();

    return true;
}

void Node2_CAN_SendHeartbeat(uint8_t status_code)
{
    if (PTMCAN_IsMBBusy(PTMCAN_INSTANCE_0, MB_TX_HEARTBEAT))
    {
        return;
    }

    ptmcan_msgbuff_t hb = {
        .msg_id   = CAN_ID_HEARTBEAT_ECU,
        .data_len = 1U,
        .data     = { status_code }
    };
    (void)PTMCAN_Transmit(PTMCAN_INSTANCE_0, MB_TX_HEARTBEAT, &hb);
}

void Node2_CAN_CheckAndRecoverBus(void)
{
    uint32_t esr1 = PTMCAN_GetErrorStatus(PTMCAN_INSTANCE_0);
    if ((esr1 & PTMCAN_BOFFINT_MASK) != 0U)
    {
        (void)PTMCAN_RecoverBusOff(PTMCAN_INSTANCE_0);
    }
}