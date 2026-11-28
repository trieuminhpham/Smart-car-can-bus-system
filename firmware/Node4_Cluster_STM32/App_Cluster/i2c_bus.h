/**
 * @file    i2c_bus.h
 * @brief   Bus I2C2 dung chung cho LCD 2004 va MPU-6050: dem loi, tu giai phong bus khi bi treo
 *          (loi BUSY kinh dien cua STM32F1 - errata 2.13.7, hoac slave giu SDA muc 0).
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

typedef void (*i2c_reinit_fn_t)(void);

void     i2c_bus_init(I2C_HandleTypeDef *hi2c, i2c_reinit_fn_t reinit);

bool     i2c_bus_write(uint8_t addr7, const uint8_t *data, uint16_t len, uint32_t timeout_ms);
bool     i2c_bus_mem_read(uint8_t addr7, uint8_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms);
bool     i2c_bus_mem_write(uint8_t addr7, uint8_t reg, uint8_t value, uint32_t timeout_ms);
bool     i2c_bus_probe(uint8_t addr7);

/** Giai phong bus: 9 xung SCL + STOP + reset khoi I2C + khoi tao lai */
void     i2c_bus_recover(void);

uint32_t i2c_bus_error_count(void);

#endif /* I2C_BUS_H */
