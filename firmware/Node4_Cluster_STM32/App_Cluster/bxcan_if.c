/**
 * @file    bxcan_if.c
 */
#include "bxcan_if.h"
#include "node4_config.h"
#include <string.h>

#define RX_RING_SIZE    32U                     /* Phai la luy thua cua 2 */
#define RX_RING_MASK    (RX_RING_SIZE - 1U)
#define URGENT_WAIT_MS  2U

static CAN_HandleTypeDef *s_hcan;
static can_frame_t        s_rx_ring[RX_RING_SIZE];
static volatile uint16_t  s_rx_head;            /* Ghi boi ngat  */
static volatile uint16_t  s_rx_tail;            /* Ghi boi main  */
static bxcan_stats_t    s_stats;

/* Danh sach ID Node 4 can nghe. Moi bank bo loc (16 bit, IDLIST) chua 4 ID. */
static const uint16_t k_rx_ids[] = {
    CAN_ID_AEB_TRIGGER,
    CAN_ID_MANUAL_CONTROL,
    CAN_ID_AUTO_MODE_CMD,
    CAN_ID_CRUISE_SET,
    CAN_ID_ODOMETRY_SPEED,
    CAN_ID_DISTANCE_OBSTACLE,
    CAN_ID_HEARTBEAT_GW,
    CAN_ID_HEARTBEAT_ECU,
    CAN_ID_HEARTBEAT_ADAS,
#if CFG_CAN_LOOPBACK
    /* Che do tu test: nhan lai chinh ban tin minh gui de dem trong s_stats.rx_frames */
    CAN_ID_CRASH_EVENT,
    CAN_ID_INCLINE_DATA,
    CAN_ID_YAW_DATA,
    CAN_ID_BATTERY_STATUS,
    CAN_ID_HEARTBEAT_BCM,
#endif
};
#define K_RX_IDS_N  (sizeof(k_rx_ids) / sizeof(k_rx_ids[0]))

static bool config_filters(void)
{
    for (uint32_t bank = 0U; (bank * 4U) < K_RX_IDS_N; bank++)
    {
        uint32_t id[4];
        for (uint32_t k = 0U; k < 4U; k++)
        {
            uint32_t idx = (bank * 4U) + k;
            /* O trong cuoi bank: lap lai ID dau bank (khong anh huong) */
            id[k] = (idx < K_RX_IDS_N) ? k_rx_ids[idx] : k_rx_ids[bank * 4U];
        }

        CAN_FilterTypeDef flt;
        memset(&flt, 0, sizeof(flt));
        flt.FilterBank           = bank;
        flt.FilterMode           = CAN_FILTERMODE_IDLIST;
        flt.FilterScale          = CAN_FILTERSCALE_16BIT;
        /* Dinh dang 16 bit: STDID[10:0] o bit 15..5, RTR bit 4, IDE bit 3 */
        flt.FilterIdHigh         = id[0] << 5;
        flt.FilterIdLow          = id[1] << 5;
        flt.FilterMaskIdHigh     = id[2] << 5;
        flt.FilterMaskIdLow      = id[3] << 5;
        flt.FilterFIFOAssignment = CAN_FILTER_FIFO0;
        flt.FilterActivation     = ENABLE;
        flt.SlaveStartFilterBank = 14U;

        if (HAL_CAN_ConfigFilter(s_hcan, &flt) != HAL_OK)
        {
            return false;
        }
    }
    return true;
}

bool bxcan_if_start(CAN_HandleTypeDef *h)
{
    s_hcan    = h;
    s_rx_head = 0U;
    s_rx_tail = 0U;
    memset(&s_stats, 0, sizeof(s_stats));

#if CFG_CAN_LOOPBACK
    /* MX_CAN_Init() (CubeMX sinh) luon de CAN_MODE_NORMAL -> khoi tao lai o che do loopback */
    s_hcan->Init.Mode = CAN_MODE_LOOPBACK;
#endif

    /* Lan thu truoc that bai (vd HAL_CAN_Start timeout vi bus khong ranh luc khoi dong)
     * -> HAL ket o trang thai ERROR: khoi tao lai tu dau de thu lai. */
    if ((HAL_CAN_GetState(s_hcan) != HAL_CAN_STATE_READY) || (CFG_CAN_LOOPBACK != 0))
    {
        (void)HAL_CAN_DeInit(s_hcan);
        if (HAL_CAN_Init(s_hcan) != HAL_OK) { return false; }
    }

    if (!config_filters())                 { return false; }
    if (HAL_CAN_Start(s_hcan) != HAL_OK)   { return false; }

    /* Chi bat ngat nhan + tran FIFO. KHONG bat ngat loi LEC: khi dung 1 minh tren bus
     * (khong ai ACK) ngat loi se ban lien tuc lam treo CPU. Trang thai loi doc bang polling. */
    if (HAL_CAN_ActivateNotification(s_hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
                                             CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK)
    {
        return false;
    }
    return true;
}

static bool tx_now(const can_frame_t *f)
{
    if ((s_hcan == NULL) || (f->dlc > 8U)) { return false; }

    if (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U)
    {
        s_stats.tx_dropped++;
        return false;
    }

    CAN_TxHeaderTypeDef hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.StdId              = f->id & 0x7FFU;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = f->dlc;
    hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(s_hcan, &hdr, f->data, &mailbox) != HAL_OK)
    {
        s_stats.tx_dropped++;
        return false;
    }
    s_stats.tx_frames++;
    return true;
}

bool bxcan_if_send(const can_frame_t *f)
{
    return tx_now(f);
}

bool bxcan_if_send_urgent(const can_frame_t *f)
{
    if (s_hcan == NULL) { return false; }

    if (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U)
    {
        /* Tim mailbox dang cho gui co ID lon nhat (uu tien thap nhat) */
        uint32_t worst_idx = 0xFFU;
        uint32_t worst_id  = 0U;
        for (uint32_t i = 0U; i < 3U; i++)
        {
            uint32_t mb = (uint32_t)CAN_TX_MAILBOX0 << i;
            if (HAL_CAN_IsTxMessagePending(s_hcan, mb) != 0U)
            {
                uint32_t id = (s_hcan->Instance->sTxMailBox[i].TIR >> CAN_TI0R_STID_Pos) & 0x7FFU;
                if (id > worst_id)
                {
                    worst_id  = id;
                    worst_idx = i;
                }
            }
        }

        if ((worst_idx != 0xFFU) && (worst_id > f->id))
        {
            (void)HAL_CAN_AbortTxRequest(s_hcan, (uint32_t)CAN_TX_MAILBOX0 << worst_idx);
            s_stats.tx_aborted++;

            uint32_t t0 = HAL_GetTick();
            while ((HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U) &&
                   ((uint32_t)(HAL_GetTick() - t0) < URGENT_WAIT_MS))
            {
            }
        }
    }
    /* bxCAN dang cau hinh TXFP = 0 -> trong cac mailbox cho gui, ID nho nhat ra bus truoc */
    return tx_now(f);
}

bool bxcan_if_receive(can_frame_t *f)
{
    uint16_t tail = s_rx_tail;
    if (tail == s_rx_head) { return false; }

    *f = s_rx_ring[tail];
    __DMB();                                    /* Doc xong du lieu roi moi nha o nho */
    s_rx_tail = (uint16_t)((tail + 1U) & RX_RING_MASK);
    return true;
}

bxcan_state_t bxcan_if_get_state(void)
{
    if (s_hcan == NULL) { return BXCAN_STATE_BUS_OFF; }

    uint32_t esr = s_hcan->Instance->ESR;
    s_stats.tec = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
    s_stats.rec = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);

    if ((esr & CAN_ESR_BOFF) != 0U)                    { return BXCAN_STATE_BUS_OFF; }
    if ((esr & (CAN_ESR_EPVF | CAN_ESR_EWGF)) != 0U)   { return BXCAN_STATE_WARNING; }
    return BXCAN_STATE_OK;
}

const bxcan_stats_t *bxcan_if_get_stats(void)
{
    return &s_stats;
}

/*===========================================================
 * Callback ngat cua HAL (ghi de ham weak)
 *===========================================================*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t             data[8];

    while (HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
        {
            break;
        }
        if ((hdr.IDE != CAN_ID_STD) || (hdr.RTR != CAN_RTR_DATA))
        {
            continue;
        }

        uint16_t head = s_rx_head;
        uint16_t next = (uint16_t)((head + 1U) & RX_RING_MASK);
        if (next == s_rx_tail)
        {
            s_stats.rx_ring_overflow++;
            continue;
        }

        can_frame_t *slot = &s_rx_ring[head];
        slot->id  = hdr.StdId;
        slot->dlc = (uint8_t)((hdr.DLC > 8U) ? 8U : hdr.DLC);
        memcpy(slot->data, data, 8U);
        __DMB();                                /* Ghi xong du lieu roi moi cong bo head */
        s_rx_head = next;
        s_stats.rx_frames++;
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
    if ((h->ErrorCode & HAL_CAN_ERROR_RX_FOV0) != 0U)
    {
        s_stats.rx_fifo_overrun++;
    }
    (void)HAL_CAN_ResetError(h);
}
