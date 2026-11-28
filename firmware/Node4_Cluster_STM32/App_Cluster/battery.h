/**
 * @file    battery.h
 * @brief   Quy doi ADC cau chia ap -> dien ap pin 3S -> % dung luong. Thuan logic.
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float   v_filt;     /* Dien ap pin da loc (V) */
    bool    has_value;
    uint8_t percent;
    bool    low;
} battery_t;

void    battery_init(battery_t *b);

/** ADC 12 bit (0..4095) -> dien ap pin (V) theo cau chia ap trong node4_config.h */
float   battery_adc_to_volts(uint16_t adc_raw);

/** Nap 1 mau dien ap (V) da quy doi, cap nhat loc EMA, % va co pin yeu */
void    battery_update(battery_t *b, float v_pack);

/** % dung luong tu dien ap ca khoi pin (noi suy theo duong cong Li-ion) */
uint8_t battery_percent_from_voltage(float v_pack, uint8_t cells);

/** Dien ap theo don vi 0.1 V (bao hoa 0..255) cho B0 cua 0x350 */
uint8_t battery_voltage_x10(float v_pack);

#endif /* BATTERY_H */
