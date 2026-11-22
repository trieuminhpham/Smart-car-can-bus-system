/**
 * @file test_ptmcan.h
 * @brief Bộ kiểm thử độc lập (Isolated Unit Test) cho PTM_CAN_Driver trên S32K144
 */

#ifndef TEST_PTMCAN_H_
#define TEST_PTMCAN_H_

#include <stdint.h>
#include <stdbool.h>
#include "ptmcan_driver.h"

#define TEST_CAN_INSTANCE           PTMCAN_INSTANCE_0
#define TEST_MB_TX                  (8U)
#define TEST_MB_RX_POLL             (0U)
#define TEST_MB_RX_INT              (1U)
#define TEST_MB_RX_FILTER           (2U)
#define TEST_MB_RX_MULTI_A          (3U)
#define TEST_MB_RX_MULTI_B          (4U)

typedef struct {
    uint32_t total_tests;
    uint32_t passed_tests;
    uint32_t failed_tests;

    bool tc1_init_pass;
    bool tc2_polling_pass;
    bool tc3_interrupt_pass;
    bool tc4_filter_pass;
    bool tc5_multi_mb_pass;
    bool tc6_abort_pass;
    uint32_t diag_tc3_err;          /* 1: Tx fail, 2: Timeout ISR, 3: MB sai, 4: Data sai */
    uint32_t diag_tc4_err;          /* 1: Tx fail, 2: Busy timeout, 3: Rx match fail, 4: ID sai, 5: Mismatch fail */
    uint32_t diag_tc5_err;          /* Mã lỗi cụ thể của TC5 */

    uint32_t diag_isr_call_count;   /* Số lần Callback ISR được gọi */
    uint32_t diag_last_isr_mb;      /* MB index kích hoạt ngắt gần nhất */
    uint32_t diag_iflag1_snapshot;  /* Giá trị thanh ghi IFLAG1 */
    uint32_t diag_imask1_snapshot;  /* Giá trị thanh ghi IMASK1 */
    uint32_t diag_mb2_cs;           /* Giá trị CS word của MB 2 */

    bool tc7_diagnostics_pass;
    bool all_passed;

    ptmcan_msgbuff_t last_tx_msg;
    ptmcan_msgbuff_t last_rx_msg;
} test_report_t;

void Test_PTMCAN_RunAll(void);
const test_report_t* Test_PTMCAN_GetReport(void);

#endif /* TEST_PTMCAN_H_ */
