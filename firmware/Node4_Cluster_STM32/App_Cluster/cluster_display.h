/**
 * @file    cluster_display.h
 * @brief   Noi dung dong ho tap-lo theo ICD v2.1. Thuan logic (khong HAL).
 *
 *  - Mode / trang thai lay tu 0x210 ECU_STATUS (trang thai THAT cua ECU, khong suy tu lenh).
 *  - Toc do / quang duong chi hien khi 0x200 + 0x210 con moi va ECU bao encoder valid.
 *  - Khong hien thi pin (0x350 da ngung dung).
 *
 *  LCD 1602 (16 x 2):
 *    Dong 0:  MN RUN   25 1234     mode(2) trang thai(4) toc do cm/s(4) heartbeat 4 node
 *    Dong 1:  P:+12.5 Y:+090       goc doc + goc Yaw, hoac canh bao (CRASH / AEB / CAN / FAILSAFE)
 *
 *  LCD 2004 (20 x 4):
 *    Dong 0:  MANUAL RUN    25cm/s
 *    Dong 1:  P:+12.5  Y:+090
 *    Dong 2:  ODO:  150cm         (hoac canh bao)
 *    Dong 3:  1:OK 2:OK 3:OK 4:OK
 *
 *  Heartbeat 1 ky tu: so cua node = OK, '.' = offline, 'E' = loi, '?' = chua biet,
 *  Node 4: 'C' = IMU dang hieu chinh, 'E' = loi IMU.
 */
#ifndef CLUSTER_DISPLAY_H
#define CLUSTER_DISPLAY_H

#include <stdint.h>
#include "vehicle_state.h"
#include "lcd_fb.h"

typedef char cluster_lines_t[LCD_ROWS][LCD_COLS + 1U];

void cluster_display_render(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out);
void cluster_display_render_1602(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out);

void cluster_display_splash(cluster_lines_t out);
void cluster_display_splash_1602(cluster_lines_t out);

#endif /* CLUSTER_DISPLAY_H */
