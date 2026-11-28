/**
 * @file    bcm_io.h
 * @brief   Vao/ra phan cung cua BCM: den xi-nhan / phanh, coi, LED PC13, ADC do pin (PA0).
 *          Logic bat/tat nam o bcm_lights.c (thuan logic, co unit test).
 */
#ifndef BCM_IO_H_
#define BCM_IO_H_

#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "bcm_lights.h"

/** Ghi trang thai den / coi ra PA1..PA4 */
void     bcm_io_write(const bcm_outputs_t *out);

/** LED PC13 tren Blue Pill (muc 0 = sang) */
void     bcm_io_status_led(bool on);

/** Doc ADC pin (trung binh n mau). Tra ve 0..4095, hoac 0xFFFF neu loi */
uint16_t bcm_io_read_batt_adc(ADC_HandleTypeDef *hadc, uint8_t samples);

#endif /* BCM_IO_H_ */
