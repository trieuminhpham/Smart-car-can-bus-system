/**
  *
  * Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

#include "platform.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

#define VL53L5CX_I2C_TIMEOUT_MS  100
#define VL53L5CX_I2C_CHUNK_SIZE  512

static inline uint8_t _get_i2c_7bit_addr(VL53L5CX_Platform *p_platform)
{
    uint16_t addr = p_platform->address;
    if (addr == 0) {
        return 0x29;
    }
    /* ST default address is 0x52 (8-bit shifted), ESP-IDF expects 0x29 (7-bit) */
    if (addr == 0x52 || addr > 0x7F) {
        return (uint8_t)(addr >> 1);
    }
    return (uint8_t)addr;
}

uint8_t VL53L5CX_RdByte(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_value)
{
    uint8_t reg_buf[2] = {
        (uint8_t)(RegisterAdress >> 8),
        (uint8_t)(RegisterAdress & 0xFF)
    };
    if (p_platform->i2c_dev) {
        p_platform->i2c_dev->addr = _get_i2c_7bit_addr(p_platform);
        esp_err_t err = i2c_dev_read(p_platform->i2c_dev, reg_buf, 2, p_value, 1);
        return (err == ESP_OK) ? 0U : 255U;
    }
    esp_err_t err = i2c_master_write_read_device(
        p_platform->i2c_port,
        _get_i2c_7bit_addr(p_platform),
        reg_buf,
        2,
        p_value,
        1,
        pdMS_TO_TICKS(VL53L5CX_I2C_TIMEOUT_MS)
    );
    return (err == ESP_OK) ? 0U : 255U;
}

uint8_t VL53L5CX_WrByte(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t value)
{
    uint8_t reg_buf[2] = {
        (uint8_t)(RegisterAdress >> 8),
        (uint8_t)(RegisterAdress & 0xFF)
    };
    if (p_platform->i2c_dev) {
        p_platform->i2c_dev->addr = _get_i2c_7bit_addr(p_platform);
        esp_err_t err = i2c_dev_write(p_platform->i2c_dev, reg_buf, 2, &value, 1);
        return (err == ESP_OK) ? 0U : 255U;
    }
    uint8_t write_buf[3] = { reg_buf[0], reg_buf[1], value };
    esp_err_t err = i2c_master_write_to_device(
        p_platform->i2c_port,
        _get_i2c_7bit_addr(p_platform),
        write_buf,
        3,
        pdMS_TO_TICKS(VL53L5CX_I2C_TIMEOUT_MS)
    );
    return (err == ESP_OK) ? 0U : 255U;
}

uint8_t VL53L5CX_WrMulti(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_values,
        uint32_t size)
{
    uint8_t dev_addr = _get_i2c_7bit_addr(p_platform);
    uint32_t offset = 0;

    if (p_platform->i2c_dev) {
        p_platform->i2c_dev->addr = dev_addr;
        while (offset < size) {
            uint32_t chunk_len = size - offset;
            if (chunk_len > VL53L5CX_I2C_CHUNK_SIZE) {
                chunk_len = VL53L5CX_I2C_CHUNK_SIZE;
            }
            uint16_t curr_reg = (uint16_t)(RegisterAdress + offset);
            uint8_t reg_buf[2] = {
                (uint8_t)(curr_reg >> 8),
                (uint8_t)(curr_reg & 0xFF)
            };
            esp_err_t err = i2c_dev_write(p_platform->i2c_dev, reg_buf, 2, &p_values[offset], chunk_len);
            if (err != ESP_OK) {
                return 255U;
            }
            offset += chunk_len;
        }
        return 0U;
    }

    uint8_t chunk_buf[VL53L5CX_I2C_CHUNK_SIZE + 2];
    while (offset < size) {
        uint32_t chunk_len = size - offset;
        if (chunk_len > VL53L5CX_I2C_CHUNK_SIZE) {
            chunk_len = VL53L5CX_I2C_CHUNK_SIZE;
        }
        uint16_t curr_reg = (uint16_t)(RegisterAdress + offset);
        chunk_buf[0] = (uint8_t)(curr_reg >> 8);
        chunk_buf[1] = (uint8_t)(curr_reg & 0xFF);
        memcpy(&chunk_buf[2], &p_values[offset], chunk_len);

        esp_err_t err = i2c_master_write_to_device(
            p_platform->i2c_port,
            dev_addr,
            chunk_buf,
            chunk_len + 2,
            pdMS_TO_TICKS(VL53L5CX_I2C_TIMEOUT_MS)
        );
        if (err != ESP_OK) {
            return 255U;
        }
        offset += chunk_len;
    }
    return 0U;
}

uint8_t VL53L5CX_RdMulti(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_values,
        uint32_t size)
{
    uint8_t dev_addr = _get_i2c_7bit_addr(p_platform);
    uint32_t offset = 0;

    if (p_platform->i2c_dev) {
        p_platform->i2c_dev->addr = dev_addr;
    }

    while (offset < size) {
        uint32_t chunk_len = size - offset;
        if (chunk_len > VL53L5CX_I2C_CHUNK_SIZE) {
            chunk_len = VL53L5CX_I2C_CHUNK_SIZE;
        }
        uint16_t curr_reg = (uint16_t)(RegisterAdress + offset);
        uint8_t reg_buf[2] = {
            (uint8_t)(curr_reg >> 8),
            (uint8_t)(curr_reg & 0xFF)
        };

        esp_err_t err;
        if (p_platform->i2c_dev) {
            err = i2c_dev_read(p_platform->i2c_dev, reg_buf, 2, &p_values[offset], chunk_len);
        } else {
            err = i2c_master_write_read_device(
                p_platform->i2c_port,
                dev_addr,
                reg_buf,
                2,
                &p_values[offset],
                chunk_len,
                pdMS_TO_TICKS(VL53L5CX_I2C_TIMEOUT_MS)
            );
        }
        if (err != ESP_OK) {
            return 255U;
        }
        offset += chunk_len;
    }
    return 0U;
}

uint8_t VL53L5CX_Reset_Sensor(
        VL53L5CX_Platform *p_platform)
{
    if (p_platform->lpn_pin >= 0) {
        gpio_set_level(p_platform->lpn_pin, 0);
        VL53L5CX_WaitMs(p_platform, 100);
        gpio_set_level(p_platform->lpn_pin, 1);
        VL53L5CX_WaitMs(p_platform, 100);
    }
    return 0U;
}

void VL53L5CX_SwapBuffer(
        uint8_t         *buffer,
        uint16_t         size)
{
    uint32_t i, tmp;

    for (i = 0; i < size; i = i + 4)
    {
        tmp = (
          ((uint32_t)buffer[i] << 24)
        | ((uint32_t)buffer[i+1] << 16)
        | ((uint32_t)buffer[i+2] << 8)
        | ((uint32_t)buffer[i+3]));

        memcpy(&(buffer[i]), &tmp, 4);
    }
}

uint8_t VL53L5CX_WaitMs(
        VL53L5CX_Platform *p_platform,
        uint32_t TimeMs)
{
    (void)p_platform;
    TickType_t ticks = pdMS_TO_TICKS(TimeMs);
    if (ticks == 0 && TimeMs > 0) {
        ticks = 1;
    }
    vTaskDelay(ticks);
    return 0U;
}
