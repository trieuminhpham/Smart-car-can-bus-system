/**
 * @file vl53l0x.h
 * @brief VL53L0X / VL53L0CX Time-of-Flight Ranging Sensor Driver for ESP-IDF using i2cdev
 *
 * Tham khảo Datasheet VL53L0X (DocID029104 Rev 1):
 * - Địa chỉ mặc định 7-bit: 0x29 (8-bit: 0x52)
 * - Thanh ghi tham chiếu (Table 4): 0xC0 = 0xEE, 0xC1 = 0xAA, 0xC2 = 0x10
 * - Đổi địa chỉ I2C qua thanh ghi I2C_SLAVE_DEVICE_ADDRESS (0x8A)
 */

#ifndef __VL53L0X_H__
#define __VL53L0X_H__

#include <stdint.h>
#include <stdbool.h>
#include <esp_err.h>
#include "i2cdev.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53L0X_DEFAULT_ADDR                        0x29

/* Các thanh ghi của VL53L0X */
#define VL53L0X_REG_SYSRANGE_START                  0x00
#define VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG          0x01
#define VL53L0X_REG_SYSTEM_INTERMEASUREMENT_PERIOD  0x04
#define VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO    0x0A
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR          0x0B
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS         0x13
#define VL53L0X_REG_RESULT_RANGE_STATUS             0x14
#define VL53L0X_REG_ALGO_PART_TO_PART_RANGE_OFFSET  0x28
#define VL53L0X_REG_I2C_SLAVE_DEVICE_ADDRESS        0x8A
#define VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH         0x84
#define VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV 0x89
#define VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 0xB0
#define VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT 0xB6
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID         0xC0
#define VL53L0X_REG_IDENTIFICATION_REVISION_ID      0xC2
#define VL53L0X_REG_OSC_CALIBRATE_VAL               0xF8

#define VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD   0x50
#define VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI 0x51
#define VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD 0x70
#define VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI 0x71
#define VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP      0x46
#define VL53L0X_REG_MSRC_CONFIG_CONTROL             0x60
#define VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD 0x4E
#define VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET 0x4F

typedef struct {
    i2c_dev_t i2c_dev;
    uint8_t stop_variable;
    uint32_t measurement_timing_budget_us;
    uint16_t timeout_ms;
    bool is_initialized;
} vl53l0x_dev_t;

/**
 * @brief Khởi tạo descriptor I2C cho cảm biến VL53L0X
 */
esp_err_t vl53l0x_init_desc(vl53l0x_dev_t *dev, i2c_port_t port, uint8_t addr, gpio_num_t sda_gpio, gpio_num_t scl_gpio);

/**
 * @brief Đổi địa chỉ I2C (7-bit) cho cảm biến VL53L0X đang bật trên bus
 */
esp_err_t vl53l0x_set_address(vl53l0x_dev_t *dev, uint8_t new_addr_7bit);

/**
 * @brief Khởi tạo phần cứng, nạp cấu hình tuning, hiệu chuẩn SPAD, VHV/Phase và Timing Budget cho VL53L0X
 */
esp_err_t vl53l0x_init(vl53l0x_dev_t *dev, bool io_2v8);

/**
 * @brief Bắt đầu chế độ đo liên tục (Continuous Ranging)
 * @param period_ms Chu kỳ đo (0 = đo liên tục back-to-back nhanh nhất có thể)
 */
esp_err_t vl53l0x_start_continuous(vl53l0x_dev_t *dev, uint32_t period_ms);

/**
 * @brief Dừng chế độ đo liên tục
 */
esp_err_t vl53l0x_stop_continuous(vl53l0x_dev_t *dev);

/**
 * @brief Kiểm tra xem dữ liệu đo mới đã sẵn sàng chưa (không gây block)
 */
esp_err_t vl53l0x_data_ready(vl53l0x_dev_t *dev, bool *ready);

/**
 * @brief Đọc kết quả khoảng cách (mm) trong chế độ đo liên tục
 */
esp_err_t vl53l0x_read_range_continuous_mm(vl53l0x_dev_t *dev, uint16_t *distance_mm);

/**
 * @brief Đọc kết quả khoảng cách (mm) chế độ Single Shot
 */
esp_err_t vl53l0x_read_range_single_mm(vl53l0x_dev_t *dev, uint16_t *distance_mm);

#ifdef __cplusplus
}
#endif

#endif /* __VL53L0X_H__ */

