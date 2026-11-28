/**
 * @file    crash_detect.h
 * @brief   Phat hien va cham tui khi gia lap: gia toc doc truc xe a_x < nguong (mac dinh -2.5 g).
 *          Thuan logic, khong phu thuoc HAL.
 */
#ifndef CRASH_DETECT_H
#define CRASH_DETECT_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float   threshold_g;    /* Am, vd -2.5 */
    uint8_t confirm_needed; /* So mau lien tiep vuot nguong */
    uint8_t count;
    bool    latched;        /* Da xay ra va cham, giu cho toi khi clear */
    float   peak_g;         /* Gia toc am lon nhat (tri tuyet doi) ghi nhan duoc */
} crash_detect_t;

void crash_detect_init(crash_detect_t *c, float threshold_g, uint8_t confirm_needed);

/** Nap 1 mau a_fwd (g). Tra ve true DUY NHAT 1 LAN khi va cham moi duoc xac nhan. */
bool crash_detect_update(crash_detect_t *c, float a_fwd_g);

void crash_detect_clear(crash_detect_t *c);

/** Gia toc dinh theo don vi 0.1 g (gia tri duong, bao hoa 255) - dung cho B1 cua 0x020 */
uint8_t crash_detect_peak_0p1g(const crash_detect_t *c);

#endif /* CRASH_DETECT_H */
