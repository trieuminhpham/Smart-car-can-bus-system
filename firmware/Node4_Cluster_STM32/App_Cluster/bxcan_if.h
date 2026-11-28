/**
 * @file    bxcan_if.h
 * @brief   Giao tiep bxCAN cua STM32F103 (HAL): bo loc ID, ngat nhan vao vong dem, gui uu tien.
 *          Node 3 (cung STM32F103, cung chan PB8/PB9) dung lai duoc file nay, chi doi danh sach ID
 *          trong k_rx_ids[] cua bxcan_if.c.
 */
#ifndef BXCAN_IF_H_
#define BXCAN_IF_H_

#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "can_codec_ext.h"

typedef enum {
    BXCAN_STATE_OK = 0,
    BXCAN_STATE_WARNING,        /* TEC/REC >= 96 hoac Error Passive (thuong do khong ai ACK) */
    BXCAN_STATE_BUS_OFF
} bxcan_state_t;

typedef struct {
    uint32_t rx_frames;
    uint32_t rx_ring_overflow;  /* Vong dem phan mem day (main loop xu ly cham) */
    uint32_t rx_fifo_overrun;   /* FIFO phan cung bi tran */
    uint32_t tx_frames;
    uint32_t tx_dropped;        /* Khong con mailbox trong */
    uint32_t tx_aborted;        /* Ban tin uu tien thap bi huy de nhuong cho ban tin khan */
    uint8_t  tec;
    uint8_t  rec;
} bxcan_stats_t;

/** Cau hinh bo loc + bat CAN + bat ngat nhan. Goi sau MX_CAN_Init(). */
bool                 bxcan_if_start(CAN_HandleTypeDef *hcan_p);

/** Gui binh thuong: het mailbox thi bo ban tin (tra false). */
bool                 bxcan_if_send(const can_frame_t *f);

/** Gui khan (0x020 CRASH): neu het mailbox thi huy ban tin dang cho co ID lon hon de gui ngay. */
bool                 bxcan_if_send_urgent(const can_frame_t *f);

/** Lay 1 khung tu vong dem nhan (goi tu main loop). false = rong. */
bool                 bxcan_if_receive(can_frame_t *f);

bxcan_state_t        bxcan_if_get_state(void);
const bxcan_stats_t *bxcan_if_get_stats(void);

#endif /* BXCAN_IF_H_ */
