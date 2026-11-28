/**
 * @file    cluster_display.h
 * @brief   Dung 4 dong noi dung dong ho tap-lo (20 ky tu) tu trang thai xe. Thuan logic.
 *
 *   Dong 0:  MANUAL  V:  25cm/s      (mode + toc do tu 0x200)
 *   Dong 1:  B:11.8V  87% P:+12.5    (pin + goc doc Pitch)
 *   Dong 2:  ODO:  150cm Y:+090      (hoac canh bao: CRASH / AEB / pin yeu / loi CAN)
 *   Dong 3:  1:OK 2:OK 3:OK 4:OK     (heartbeat 4 node: OK / -- / OF / ER / CA)
 */
#ifndef CLUSTER_DISPLAY_H
#define CLUSTER_DISPLAY_H

#include <stdint.h>
#include "vehicle_state.h"
#include "lcd_fb.h"

typedef char cluster_lines_t[LCD_ROWS][LCD_COLS + 1U];

void cluster_display_render(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out);

/** Man hinh chao luc khoi dong */
void cluster_display_splash(cluster_lines_t out);

/* ----- LCD 1602 (16 x 2) -----
 *   Dong 0:  MAN  25cm/s  87%     (mode + toc do + % pin)
 *   Dong 1:  canh bao (CRASH / AEB / loi CAN / pin yeu), neu khong co thi doi trang moi 2 s:
 *            B:11.8V P:+12.5  ->  1OK 2OK 3OF 4ER  ->  ODO:  150 Y:+090
 */
void cluster_display_render_1602(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out);
void cluster_display_splash_1602(cluster_lines_t out);

#endif /* CLUSTER_DISPLAY_H */
