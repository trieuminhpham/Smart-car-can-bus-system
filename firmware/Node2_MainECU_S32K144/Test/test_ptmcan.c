/**
 * @file test_ptmcan.c
 * @brief Chương trình kiểm thử toàn diện độc lập cho PTM_CAN_Driver (S32K144)
 */

#include "test_ptmcan.h"
#include <string.h>

#include "sdk_project_config.h"
#include "interrupt_manager.h"

/* Khai báo nguyên mẫu hàm ISR từ driver */
void CAN0_ORed_0_15_MB_IRQHandler(void);

test_report_t g_testReport;

static volatile bool             s_isr_received     = false;
static volatile uint8_t          s_isr_mb_idx       = 0xFFU;
static volatile ptmcan_msgbuff_t s_isr_rx_buffer;

static void test_delay_cycles(volatile uint32_t count)
{
    while (count > 0U)
    {
        count--;
        __asm volatile ("nop");
    }
}

static void test_can_rx_callback(uint8_t instance, uint8_t mb_idx, const ptmcan_msgbuff_t *rx_msg)
{
    (void)instance;
    g_testReport.diag_isr_call_count++;
    g_testReport.diag_last_isr_mb = mb_idx;

    if (rx_msg != NULL)
    {
        s_isr_mb_idx    = mb_idx;
        s_isr_rx_buffer = *rx_msg;
        s_isr_received  = true;
    }
}

static bool test_case_1_init_and_config(void)
{
    ptmcan_user_config_t cfg = {
        .max_num_mb          = 16U,
        .clk_src             = PTMCAN_CLK_SRC_OSC,
        .bitrate             = PTMCAN_BITRATE_500KBPS_8MHz,
        .enable_loopback     = true,
        .enable_abort        = true,
        .enable_rx_interrupt = true
    };

    if (PTMCAN_Init(TEST_CAN_INSTANCE, &cfg) != STATUS_SUCCESS)
    {
        return false;
    }

    /* Đăng ký ngắt trực tiếp vào RAM Vector Table của S32K144 SDK */
    INT_SYS_InstallHandler(CAN0_ORed_0_15_MB_IRQn, CAN0_ORed_0_15_MB_IRQHandler, NULL);
    INT_SYS_SetPriority(CAN0_ORed_0_15_MB_IRQn, 0U);
    INT_SYS_EnableIRQ(CAN0_ORed_0_15_MB_IRQn);
    INT_SYS_EnableIRQGlobal();

    PTMCAN_RegisterRxCallback(TEST_CAN_INSTANCE, test_can_rx_callback);

    if (PTMCAN_Stop(TEST_CAN_INSTANCE) != STATUS_SUCCESS)
    {
        return false;
    }

    if (PTMCAN_ConfigTxMB(TEST_CAN_INSTANCE, TEST_MB_TX) != STATUS_SUCCESS)
    {
        return false;
    }

    if (PTMCAN_ConfigRxMB(TEST_CAN_INSTANCE, TEST_MB_RX_POLL,    0x123U) != STATUS_SUCCESS) return false;
    if (PTMCAN_ConfigRxMB(TEST_CAN_INSTANCE, TEST_MB_RX_INT,     0x150U) != STATUS_SUCCESS) return false;
    if (PTMCAN_ConfigRxMB(TEST_CAN_INSTANCE, TEST_MB_RX_FILTER,  0x200U) != STATUS_SUCCESS) return false;
    if (PTMCAN_ConfigRxMB(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_A, 0x310U) != STATUS_SUCCESS) return false;
    if (PTMCAN_ConfigRxMB(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_B, 0x320U) != STATUS_SUCCESS) return false;

    if (PTMCAN_Start(TEST_CAN_INSTANCE) != STATUS_SUCCESS)
    {
        return false;
    }

    /* Mặc định tắt ngắt trên tất cả MB để Polling không bị ISR can thiệp */
    CAN0->IMASK1 = 0x00000000U;

    return true;
}

static bool test_case_2_polling_tx_rx(void)
{
    CAN0->IMASK1 = 0x00000000U;

    ptmcan_msgbuff_t tx_frame = {
        .msg_id   = 0x123U,
        .data_len = 8U,
        .data     = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 }
    };
    g_testReport.last_tx_msg = tx_frame;

    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &tx_frame) != STATUS_SUCCESS)
    {
        return false;
    }

    uint32_t timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) return false;
    }

    ptmcan_msgbuff_t rx_frame;
    timeout = 100000U;
    status_t rx_status;
    do {
        rx_status = PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_POLL, &rx_frame);
    } while ((rx_status == PTMCAN_STATUS_NO_DATA) && (--timeout > 0U));

    if (rx_status != STATUS_SUCCESS)
    {
        return false;
    }

    g_testReport.last_rx_msg = rx_frame;

    if (rx_frame.msg_id != tx_frame.msg_id) return false;
    if (rx_frame.data_len != tx_frame.data_len) return false;
    if (memcmp(rx_frame.data, tx_frame.data, tx_frame.data_len) != 0) return false;

    return true;
}

static bool test_case_3_interrupt_rx(void)
{
    s_isr_received = false;
    s_isr_mb_idx   = 0xFFU;

    /* Chờ MB_TX rảnh */
    uint32_t timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc3_err = 10U; return false; }
    }

    /* Xóa cờ ngắt cũ và chỉ bật ngắt cho MB_RX_INT */
    CAN0->IFLAG1 = (1UL << TEST_MB_RX_INT);
    CAN0->IMASK1 = (1UL << TEST_MB_RX_INT);

    ptmcan_msgbuff_t tx_frame = {
        .msg_id   = 0x150U,
        .data_len = 4U,
        .data     = { 0xAA, 0xBB, 0xCC, 0xDD }
    };

    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &tx_frame) != STATUS_SUCCESS)
    {
        g_testReport.diag_tc3_err = 1U;
        return false;
    }

    timeout = 5000000U;
    while (!s_isr_received)
    {
        if (--timeout == 0U)
        {
            g_testReport.diag_tc3_err            = 2U;
            g_testReport.diag_iflag1_snapshot    = CAN0->IFLAG1;
            g_testReport.diag_imask1_snapshot    = CAN0->IMASK1;
            return false;
        }
    }

    CAN0->IMASK1 = 0x00000000U; /* Tắt ngắt sau khi test xong */

    if (s_isr_mb_idx != TEST_MB_RX_INT) { g_testReport.diag_tc3_err = 3U; return false; }
    if (s_isr_rx_buffer.msg_id != tx_frame.msg_id) { g_testReport.diag_tc3_err = 4U; return false; }
    if (s_isr_rx_buffer.data_len != tx_frame.data_len) { g_testReport.diag_tc3_err = 5U; return false; }
    if (memcmp((const void*)s_isr_rx_buffer.data, tx_frame.data, tx_frame.data_len) != 0)
    {
        g_testReport.diag_tc3_err = 6U;
        return false;
    }

    return true;
}

static bool test_case_4_id_filtering(void)
{
    CAN0->IMASK1 = 0x00000000U;

    uint32_t timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc4_err = 10U; return false; }
    }

    /* 4A: Gửi đúng ID 0x200 vào MB_RX_FILTER */
    ptmcan_msgbuff_t match_frame = {
        .msg_id   = 0x200U,
        .data_len = 2U,
        .data     = { 0x12, 0x34 }
    };

    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &match_frame) != STATUS_SUCCESS)
    {
        g_testReport.diag_tc4_err = 1U;
        return false;
    }

    timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc4_err = 2U; return false; }
    }

    ptmcan_msgbuff_t rx_frame;
    timeout = 100000U;
    status_t rx_status;
    do {
        rx_status = PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_FILTER, &rx_frame);
    } while ((rx_status == PTMCAN_STATUS_NO_DATA) && (--timeout > 0U));

    if (rx_status != STATUS_SUCCESS)
    {
        g_testReport.diag_tc4_err         = 3U;
        g_testReport.diag_iflag1_snapshot = CAN0->IFLAG1;
        g_testReport.diag_mb2_cs          = CAN0->RAMn[TEST_MB_RX_FILTER * 4U];
        return false;
    }
    if (rx_frame.msg_id != 0x200U)
    {
        g_testReport.diag_tc4_err = 4U;
        return false;
    }

    /* 4B: Gửi sai ID 0x205 -> MB_RX_FILTER phải chặn */
    ptmcan_msgbuff_t mismatch_frame = {
        .msg_id   = 0x205U,
        .data_len = 2U,
        .data     = { 0x99, 0x88 }
    };

    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &mismatch_frame) != STATUS_SUCCESS)
    {
        g_testReport.diag_tc4_err = 5U;
        return false;
    }

    timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc4_err = 6U; return false; }
    }

    test_delay_cycles(20000U);

    status_t st = PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_FILTER, &rx_frame);
    if (st != PTMCAN_STATUS_NO_DATA)
    {
        g_testReport.diag_tc4_err = 7U;
        return false;
    }

    return true;
}

static bool test_case_5_multi_mailbox_isolation(void)
{
    CAN0->IMASK1 = 0x00000000U;

    uint32_t timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc5_err = 10U; return false; }
    }

    ptmcan_msgbuff_t frame_a = { .msg_id = 0x310U, .data_len = 1U, .data = { 0x55 } };
    ptmcan_msgbuff_t frame_b = { .msg_id = 0x320U, .data_len = 1U, .data = { 0x66 } };
    ptmcan_msgbuff_t rx_tmp;
    status_t rx_status;

    /* 5A: Gửi ID 0x310 vào MB_A */
    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &frame_a) != STATUS_SUCCESS)
    {
        g_testReport.diag_tc5_err = 1U;
        return false;
    }
    
    timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc5_err = 2U; return false; }
    }

    timeout = 100000U;
    do {
        rx_status = PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_A, &rx_tmp);
    } while ((rx_status == PTMCAN_STATUS_NO_DATA) && (--timeout > 0U));

    if (rx_status != STATUS_SUCCESS) { g_testReport.diag_tc5_err = 3U; return false; }
    if (rx_tmp.data[0] != 0x55U)     { g_testReport.diag_tc5_err = 4U; return false; }

    if (PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_B, &rx_tmp) != PTMCAN_STATUS_NO_DATA)
    {
        g_testReport.diag_tc5_err = 5U;
        return false;
    }

    /* 5B: Gửi ID 0x320 vào MB_B */
    if (PTMCAN_Transmit(TEST_CAN_INSTANCE, TEST_MB_TX, &frame_b) != STATUS_SUCCESS)
    {
        g_testReport.diag_tc5_err = 6U;
        return false;
    }

    timeout = 100000U;
    while (PTMCAN_IsMBBusy(TEST_CAN_INSTANCE, TEST_MB_TX))
    {
        if (--timeout == 0U) { g_testReport.diag_tc5_err = 7U; return false; }
    }

    timeout = 100000U;
    do {
        rx_status = PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_B, &rx_tmp);
    } while ((rx_status == PTMCAN_STATUS_NO_DATA) && (--timeout > 0U));

    if (rx_status != STATUS_SUCCESS) { g_testReport.diag_tc5_err = 8U; return false; }
    if (rx_tmp.data[0] != 0x66U)     { g_testReport.diag_tc5_err = 9U; return false; }

    if (PTMCAN_Receive(TEST_CAN_INSTANCE, TEST_MB_RX_MULTI_A, &rx_tmp) != PTMCAN_STATUS_NO_DATA)
    {
        g_testReport.diag_tc5_err = 11U;
        return false;
    }

    return true;
}

static bool test_case_6_abort_tx(void)
{
    status_t st = PTMCAN_AbortTx(TEST_CAN_INSTANCE, TEST_MB_TX);
    return (st == STATUS_SUCCESS);
}

static bool test_case_7_diagnostics_and_errors(void)
{
    uint32_t esr1 = PTMCAN_GetErrorStatus(TEST_CAN_INSTANCE);
    if (esr1 == 0xFFFFFFFFU)
    {
        return false;
    }

    uint8_t fltconf = (uint8_t)((esr1 & CAN_ESR1_FLTCONF_MASK) >> CAN_ESR1_FLTCONF_SHIFT);
    if (fltconf >= 2U)
    {
        return false;
    }

    if (PTMCAN_ClearErrorStatus(TEST_CAN_INSTANCE, PTMCAN_ERR_CLEARABLE_MASK) != STATUS_SUCCESS)
    {
        return false;
    }

    return true;
}

void Test_PTMCAN_RunAll(void)
{
    memset(&g_testReport, 0, sizeof(test_report_t));
    g_testReport.total_tests = 7U;

    g_testReport.tc1_init_pass = test_case_1_init_and_config();
    if (g_testReport.tc1_init_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc2_polling_pass = test_case_2_polling_tx_rx();
    if (g_testReport.tc2_polling_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc3_interrupt_pass = test_case_3_interrupt_rx();
    if (g_testReport.tc3_interrupt_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc4_filter_pass = test_case_4_id_filtering();
    if (g_testReport.tc4_filter_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc5_multi_mb_pass = test_case_5_multi_mailbox_isolation();
    if (g_testReport.tc5_multi_mb_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc6_abort_pass = test_case_6_abort_tx();
    if (g_testReport.tc6_abort_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.tc7_diagnostics_pass = test_case_7_diagnostics_and_errors();
    if (g_testReport.tc7_diagnostics_pass) { g_testReport.passed_tests++; }
    else { g_testReport.failed_tests++; }

    g_testReport.all_passed = (g_testReport.passed_tests == g_testReport.total_tests);

    volatile uint32_t heartbeat_counter = 0U;
    while (1)
    {
        heartbeat_counter++;
        test_delay_cycles(1000000U);
    }
}

const test_report_t* Test_PTMCAN_GetReport(void)
{
    return &g_testReport;
}
