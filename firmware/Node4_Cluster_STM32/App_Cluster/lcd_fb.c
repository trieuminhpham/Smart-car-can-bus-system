/**
 * @file    lcd_fb.c
 */
#include "lcd_fb.h"
#include <string.h>

void lcd_fb_init_size(lcd_fb_t *fb, uint8_t cols, uint8_t rows)
{
    memset(fb->target, ' ', sizeof(fb->target));
    memset(fb->shown,  ' ', sizeof(fb->shown));
    fb->cols    = ((cols == 0U) || (cols > LCD_COLS)) ? LCD_COLS : cols;
    fb->rows    = ((rows == 0U) || (rows > LCD_ROWS)) ? LCD_ROWS : rows;
    fb->cur_row = 0;
    fb->cur_col = 0;
}

void lcd_fb_init(lcd_fb_t *fb)
{
    lcd_fb_init_size(fb, LCD_COLS, LCD_ROWS);
}

void lcd_fb_invalidate(lcd_fb_t *fb)
{
    /* 0x00 khong bao gio co trong target (da thay bang dau cach) -> moi o deu "ban" */
    memset(fb->shown, 0, sizeof(fb->shown));
    fb->cur_row = -1;
    fb->cur_col = -1;
}

void lcd_fb_set_line(lcd_fb_t *fb, uint8_t row, const char *text)
{
    if (row >= fb->rows) { return; }
    uint8_t i = 0U;
    if (text != NULL)
    {
        for (; (i < fb->cols) && (text[i] != '\0'); i++)
        {
            char c = text[i];
            fb->target[row][i] = ((c < 0x20) || (c > 0x7E)) ? ' ' : c;  /* Chi ASCII in duoc */
        }
    }
    for (; i < fb->cols; i++)
    {
        fb->target[row][i] = ' ';
    }
}

bool lcd_fb_next_run(const lcd_fb_t *fb, uint8_t max_len, lcd_run_t *run)
{
    if (max_len == 0U) { return false; }

    for (uint8_t r = 0U; r < fb->rows; r++)
    {
        for (uint8_t c = 0U; c < fb->cols; c++)
        {
            if (fb->target[r][c] == fb->shown[r][c]) { continue; }

            /* Doan bat dau tu o ban dau tien, keo dai toi max_len trong cung dong,
             * sau do cat bot cac o "sach" o cuoi doan. */
            uint8_t end = (uint8_t)(c + max_len);
            if (end > fb->cols) { end = fb->cols; }
            uint8_t last_dirty = c;
            for (uint8_t k = c; k < end; k++)
            {
                if (fb->target[r][k] != fb->shown[r][k]) { last_dirty = k; }
            }
            run->row         = r;
            run->col         = c;
            run->len         = (uint8_t)(last_dirty - c + 1U);
            run->need_cursor = !((fb->cur_row == (int8_t)r) && (fb->cur_col == (int8_t)c));
            return true;
        }
    }
    return false;
}

void lcd_fb_commit_run(lcd_fb_t *fb, const lcd_run_t *run)
{
    memcpy(&fb->shown[run->row][run->col], &fb->target[run->row][run->col], run->len);

    uint8_t next = (uint8_t)(run->col + run->len);
    if (next >= fb->cols)
    {
        /* Het dong: con tro LCD khong nhay sang dong ke tiep theo thu tu -> coi nhu khong biet */
        fb->cur_row = -1;
        fb->cur_col = -1;
    }
    else
    {
        fb->cur_row = (int8_t)run->row;
        fb->cur_col = (int8_t)next;
    }
}

uint8_t lcd_fb_ddram_addr(uint8_t row, uint8_t col)
{
    /* Dung chung cho LCD 1602 (chi dung dong 0, 1) va 2004 */
    static const uint8_t k_row_base[LCD_ROWS] = { 0x00U, 0x40U, 0x14U, 0x54U };
    if (row >= LCD_ROWS) { row = 0U; }
    if (col >= LCD_COLS) { col = 0U; }
    return (uint8_t)(k_row_base[row] + col);
}
