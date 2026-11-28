/**
 * @file    dwt_time.h
 * @brief   Bo dem chu ky CPU (DWT CYCCNT cua Cortex-M3): do dt chinh xac cho bo loc IMU,
 *          delay micro-giay cho viec giai phong bus I2C.
 */
#ifndef DWT_TIME_H_
#define DWT_TIME_H_

#include <stdint.h>

void     dwt_time_init(void);
uint32_t dwt_cycles(void);
float    dwt_cycles_to_s(uint32_t cycles);
void     dwt_delay_us(uint32_t us);

#endif /* DWT_TIME_H_ */
