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

#ifndef _PLATFORM_H_
#define _PLATFORM_H_
#pragma once

#include <stdint.h>
#include <string.h>
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "i2cdev.h"

/**
 * @brief Structure VL53L5CX_Platform needs to be filled by the customer,
 * depending on his platform. At least, it contains the VL53L5CX I2C address.
 */
typedef struct
{
    /* I2C address of sensor (7-bit: 0x29, or 8-bit: 0x52) */
    uint16_t            address;
    /* ESP-IDF I2C port number (default I2C_NUM_0) */
    i2c_port_t          i2c_port;
    /* Optional LPn GPIO pin for hardware reset */
    gpio_num_t          lpn_pin;
    /* Pointer to thread-safe i2c_dev_t descriptor (using i2cdev library) */
    i2c_dev_t           *i2c_dev;

} VL53L5CX_Platform;

#define VL53L5CX_NB_TARGET_PER_ZONE     1U

uint8_t VL53L5CX_RdByte(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_value);

uint8_t VL53L5CX_WrByte(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t value);

uint8_t VL53L5CX_RdMulti(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_values,
        uint32_t size);

uint8_t VL53L5CX_WrMulti(
        VL53L5CX_Platform *p_platform,
        uint16_t RegisterAdress,
        uint8_t *p_values,
        uint32_t size);

uint8_t VL53L5CX_Reset_Sensor(
        VL53L5CX_Platform *p_platform);

void VL53L5CX_SwapBuffer(
        uint8_t         *buffer,
        uint16_t         size);

uint8_t VL53L5CX_WaitMs(
        VL53L5CX_Platform *p_platform,
        uint32_t TimeMs);

#endif  // _PLATFORM_H_
