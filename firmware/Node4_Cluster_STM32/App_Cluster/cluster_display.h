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
 *   Dong 0:  MAN  25cm/s  87%     (mode + toc do + % pin; khong dung pin: "MAN  25cm/s")
 *   Dong 1:  canh bao (CRASH / AEB / loi CAN / pin yeu), neu khong co thi doi trang moi 2 s:
 *            B:11.8V P:+12.5  ->  1OK 2OK 3OF 4ER  ->  ODO:  150 Y:+090
 *            (khong dung pin: trang 1 la "Goc doc P:+12.5")
 */
/* CFG_LCD_PAGE_MS = 0 (mac dinh): dong 2 KHONG doi trang:
 *   Dong 0:  MAN  25cm/s 1.34     (khong dung pin: them trang thai 4 node, '.' = offline)
 *   Dong 1:  P:+12.5 Y:+090       (goc doc + goc Yaw), hoac canh bao neu co
 */
void cluster_display_render_1602(const vehicle_state_t *vs, uint32_t now_ms, cluster_lines_t out);

/** Doi chu ky doi trang dong 2 cua LCD 1602 (0 = co dinh). Mac dinh = CFG_LCD_PAGE_MS */
void cluster_display_set_page_ms(uint32_t page_ms);
void cluster_display_splash_1602(cluster_lines_t out);

#endif /* CLUSTER_DISPLAY_H */
