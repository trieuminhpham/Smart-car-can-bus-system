/**
 * @file    lcd_fb.h
 * @brief   Bo dem khung hinh LCD 20x4: chi ghi ra man hinh nhung ky tu THAY DOI,
 *          moi lan mot doan ngan -> khong chiem bus I2C lau (MPU-6050 dung chung bus).
 *          Thuan logic, khong phu thuoc HAL.
 */
#ifndef LCD_FB_H
#define LCD_FB_H

#include <stdint.h>
#include <stdbool.h>

#define LCD_COLS    20U     /* Kich thuoc TOI DA (LCD 2004). LCD 1602 dung 16 x 2 */
#define LCD_ROWS    4U

typedef struct {
    char    target[LCD_ROWS][LCD_COLS]; /* Noi dung mong muon */
    char    shown[LCD_ROWS][LCD_COLS];  /* Noi dung dang hien tren LCD */
    int8_t  cur_row;                    /* Vi tri con tro LCD, -1 = khong biet */
    int8_t  cur_col;
    uint8_t cols;                       /* Kich thuoc thuc te cua LCD */
    uint8_t rows;
} lcd_fb_t;

typedef struct {
    uint8_t row;
    uint8_t col;
    uint8_t len;
    bool    need_cursor;    /* Phai gui lenh dat con tro truoc khi ghi */
} lcd_run_t;

/** Khoi tao sau khi LCD vua duoc xoa (clear): shown = toan dau cach. Kich thuoc 20 x 4 */
void lcd_fb_init(lcd_fb_t *fb);

/** Nhu lcd_fb_init nhung chon kich thuoc (vd 16 x 2 cho LCD 1602) */
void lcd_fb_init_size(lcd_fb_t *fb, uint8_t cols, uint8_t rows);

/** Danh dau toan bo man hinh can ve lai (vd sau khi LCD bi reset) */
void lcd_fb_invalidate(lcd_fb_t *fb);

/** Dat noi dung 1 dong (tu cat / them dau cach cho du so cot cua LCD) */
void lcd_fb_set_line(lcd_fb_t *fb, uint8_t row, const char *text);

/** Tim doan tiep theo can ghi (toi da max_len ky tu, cung 1 dong). false = khong con gi */
bool lcd_fb_next_run(const lcd_fb_t *fb, uint8_t max_len, lcd_run_t *run);

/** Xac nhan da ghi xong doan run (cap nhat shown va vi tri con tro) */
void lcd_fb_commit_run(lcd_fb_t *fb, const lcd_run_t *run);

/** Dia chi DDRAM cua (row, col) tren LCD 2004 */
uint8_t lcd_fb_ddram_addr(uint8_t row, uint8_t col);

#endif /* LCD_FB_H */
