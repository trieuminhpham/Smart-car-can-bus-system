/**
 * @file    lcd2004_dash.h
 * @brief   LCD 2004 (HD44780) qua module I2C PCF8574, ghi khong chan (moi lan vai ky tu).
 *
 * Module I2C thong dung: P0 = RS, P1 = RW, P2 = EN, P3 = den nen, P4..P7 = D4..D7.
 */
#ifndef LCD2004_H
#define LCD2004_H

#include <stdint.h>
#include <stdbool.h>

/** Do dia chi (0x27 / 0x3F), khoi tao che do 4 bit, xoa man hinh. */
bool    lcd2004_init(void);
bool    lcd2004_ok(void);
uint8_t lcd2004_addr(void);

/** Dat noi dung 1 dong vao bo dem (chua ghi ra man hinh) */
void    lcd2004_set_line(uint8_t row, const char *text);

/** Ghi toi da max_chars ky tu da thay doi ra LCD. Loi I2C -> lcd2004_ok() = false. */
void    lcd2004_task(uint8_t max_chars);

#endif /* LCD2004_H */
