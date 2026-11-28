/**
 * @file    lcd2004_dash.c
 */
#include "lcd2004_dash.h"
#include "lcd_fb.h"
#include "i2c_bus.h"
#include "node4_config.h"
#include "main.h"

#define PCF_RS          0x01U
#define PCF_EN          0x04U
#define PCF_BL          0x08U

#define CMD_CLEAR       0x01U
#define CMD_ENTRY_INC   0x06U
#define CMD_DISPLAY_ON  0x0CU
#define CMD_DISPLAY_OFF 0x08U
#define CMD_FUNC_4BIT2L 0x28U
#define CMD_SET_DDRAM   0x80U

#define MAX_BURST_CHARS 8U
#define I2C_TIMEOUT_MS  10U

static uint8_t  s_addr;
static bool     s_ok;
static lcd_fb_t s_fb;

/* Moi byte LCD = 2 nua (nibble), moi nua can 1 xung EN: (data|EN) roi (data) -> 4 byte I2C */
static uint8_t pack_byte(uint8_t *buf, uint8_t value, uint8_t mode)
{
    uint8_t hi = (uint8_t)(value & 0xF0U);
    uint8_t lo = (uint8_t)((value << 4) & 0xF0U);
    buf[0] = (uint8_t)(hi | mode | PCF_BL | PCF_EN);
    buf[1] = (uint8_t)(hi | mode | PCF_BL);
    buf[2] = (uint8_t)(lo | mode | PCF_BL | PCF_EN);
    buf[3] = (uint8_t)(lo | mode | PCF_BL);
    return 4U;
}

static bool send_cmd(uint8_t cmd)
{
    uint8_t buf[4];
    (void)pack_byte(buf, cmd, 0U);
    return i2c_bus_write(s_addr, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static bool send_nibble_init(uint8_t nibble_hi)
{
    uint8_t buf[2] = {
        (uint8_t)(nibble_hi | PCF_BL | PCF_EN),
        (uint8_t)(nibble_hi | PCF_BL),
    };
    return i2c_bus_write(s_addr, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

bool lcd2004_init(void)
{
    s_ok = false;

    if (i2c_bus_probe(CFG_LCD_ADDR_PRIMARY))        { s_addr = CFG_LCD_ADDR_PRIMARY; }
    else if (i2c_bus_probe(CFG_LCD_ADDR_SECONDARY)) { s_addr = CFG_LCD_ADDR_SECONDARY; }
    else                                            { return false; }

    HAL_Delay(50U);                                 /* LCD can > 40 ms sau khi cap nguon */

    /* Trinh tu dua HD44780 ve che do 4 bit (datasheet Figure 24) */
    bool ok = send_nibble_init(0x30U);
    HAL_Delay(5U);
    ok = ok && send_nibble_init(0x30U);
    HAL_Delay(1U);
    ok = ok && send_nibble_init(0x30U);
    HAL_Delay(1U);
    ok = ok && send_nibble_init(0x20U);
    HAL_Delay(1U);

    ok = ok && send_cmd(CMD_FUNC_4BIT2L);
    ok = ok && send_cmd(CMD_DISPLAY_OFF);
    ok = ok && send_cmd(CMD_CLEAR);
    HAL_Delay(2U);                                  /* Lenh Clear can 1.52 ms */
    ok = ok && send_cmd(CMD_ENTRY_INC);
    ok = ok && send_cmd(CMD_DISPLAY_ON);

    if (!ok) { return false; }

    lcd_fb_init_size(&s_fb, (uint8_t)CFG_LCD_COLS, (uint8_t)CFG_LCD_ROWS);
    s_ok = true;
    return true;
}

bool lcd2004_ok(void)
{
    return s_ok;
}

uint8_t lcd2004_addr(void)
{
    return s_addr;
}

void lcd2004_set_line(uint8_t row, const char *text)
{
    lcd_fb_set_line(&s_fb, row, text);
}

void lcd2004_task(uint8_t max_chars)
{
    if (!s_ok) { return; }
    if (max_chars > MAX_BURST_CHARS) { max_chars = MAX_BURST_CHARS; }

    lcd_run_t run;
    if (!lcd_fb_next_run(&s_fb, max_chars, &run)) { return; }

    /* Gop lenh dat con tro + cac ky tu vao 1 giao dich I2C */
    uint8_t  buf[4U * (MAX_BURST_CHARS + 1U)];
    uint16_t n = 0U;

    if (run.need_cursor)
    {
        n += pack_byte(&buf[n], (uint8_t)(CMD_SET_DDRAM | lcd_fb_ddram_addr(run.row, run.col)), 0U);
    }
    for (uint8_t i = 0U; i < run.len; i++)
    {
        n += pack_byte(&buf[n], (uint8_t)s_fb.target[run.row][run.col + i], PCF_RS);
    }

    if (i2c_bus_write(s_addr, buf, n, I2C_TIMEOUT_MS))
    {
        lcd_fb_commit_run(&s_fb, &run);
    }
    else
    {
        s_ok = false;                               /* Tang app se thu khoi tao lai sau */
    }
}
