/**
 * @file vl53l0x.c
 * @brief VL53L0X / VL53L0CX Time-of-Flight Ranging Sensor Driver for ESP-IDF using i2cdev
 */

#include "vl53l0x.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "VL53L0X";

/* Helper đọc/ghi thanh ghi 8-bit, 16-bit, 32-bit (Big-Endian theo Table 5 Datasheet VL53L0X) */
static esp_err_t write_reg8(vl53l0x_dev_t *dev, uint8_t reg, uint8_t val)
{
    return i2c_dev_write_reg(&dev->i2c_dev, reg, &val, 1);
}

static esp_err_t write_reg16(vl53l0x_dev_t *dev, uint8_t reg, uint16_t val)
{
    uint8_t buf[2] = { (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_dev_write_reg(&dev->i2c_dev, reg, buf, 2);
}

static esp_err_t write_reg32(vl53l0x_dev_t *dev, uint8_t reg, uint32_t val)
{
    uint8_t buf[4] = {
        (uint8_t)(val >> 24),
        (uint8_t)(val >> 16),
        (uint8_t)(val >> 8),
        (uint8_t)(val & 0xFF)
    };
    return i2c_dev_write_reg(&dev->i2c_dev, reg, buf, 4);
}

static esp_err_t read_reg8(vl53l0x_dev_t *dev, uint8_t reg, uint8_t *val)
{
    return i2c_dev_read_reg(&dev->i2c_dev, reg, val, 1);
}

static esp_err_t read_reg16(vl53l0x_dev_t *dev, uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = { 0 };
    esp_err_t err = i2c_dev_read_reg(&dev->i2c_dev, reg, buf, 2);
    if (err == ESP_OK) {
        *val = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return err;
}

static esp_err_t write_multi(vl53l0x_dev_t *dev, uint8_t reg, const uint8_t *src, size_t count)
{
    return i2c_dev_write_reg(&dev->i2c_dev, reg, src, count);
}

static esp_err_t read_multi(vl53l0x_dev_t *dev, uint8_t reg, uint8_t *dst, size_t count)
{
    return i2c_dev_read_reg(&dev->i2c_dev, reg, dst, count);
}

esp_err_t vl53l0x_init_desc(vl53l0x_dev_t *dev, i2c_port_t port, uint8_t addr, gpio_num_t sda_gpio, gpio_num_t scl_gpio)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(vl53l0x_dev_t));
    dev->i2c_dev.port = port;
    dev->i2c_dev.addr = addr;
    dev->i2c_dev.cfg.mode = I2C_MODE_MASTER;
    dev->i2c_dev.cfg.sda_io_num = sda_gpio;
    dev->i2c_dev.cfg.scl_io_num = scl_gpio;
    dev->i2c_dev.cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    dev->i2c_dev.cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    dev->i2c_dev.cfg.master.clk_speed = 100000; /* 100 kHz Standard Mode để ổn định khi dùng chung 3 cảm biến */
    dev->timeout_ms = 500;
    return i2c_dev_create_mutex(&dev->i2c_dev);
}

esp_err_t vl53l0x_set_address(vl53l0x_dev_t *dev, uint8_t new_addr_7bit)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    esp_err_t err = write_reg8(dev, VL53L0X_REG_I2C_SLAVE_DEVICE_ADDRESS, new_addr_7bit & 0x7F);
    if (err == ESP_OK) {
        dev->i2c_dev.addr = new_addr_7bit & 0x7F;
    }
    return err;
}

/* Lấy thông tin Reference SPADs từ NVM của cảm biến */
static bool get_spad_info(vl53l0x_dev_t *dev, uint8_t *count, bool *type_is_aperture)
{
    uint8_t tmp;

    write_reg8(dev, 0x80, 0x01);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);

    write_reg8(dev, 0xFF, 0x06);
    read_reg8(dev, 0x83, &tmp);
    write_reg8(dev, 0x83, tmp | 0x04);
    write_reg8(dev, 0xFF, 0x07);
    write_reg8(dev, 0x81, 0x01);

    write_reg8(dev, 0x80, 0x01);

    write_reg8(dev, 0x94, 0x6B);
    write_reg8(dev, 0x83, 0x00);

    int64_t start_ms = esp_timer_get_time() / 1000;
    while (1) {
        if (read_reg8(dev, 0x83, &tmp) != ESP_OK) return false;
        if (tmp != 0x00) break;
        if ((esp_timer_get_time() / 1000 - start_ms) > dev->timeout_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    write_reg8(dev, 0x83, 0x01);
    read_reg8(dev, 0x92, &tmp);

    *count = tmp & 0x7F;
    *type_is_aperture = (tmp >> 7) & 0x01;

    write_reg8(dev, 0x81, 0x00);
    write_reg8(dev, 0xFF, 0x06);
    read_reg8(dev, 0x83, &tmp);
    write_reg8(dev, 0x83, tmp & ~0x04);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x01);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x00);

    return true;
}

/* Hiệu chuẩn nhiệt độ VHV và Phase (Section 2.3.1 Datasheet VL53L0X) */
static bool perform_single_ref_calibration(vl53l0x_dev_t *dev, uint8_t vhv_init_byte)
{
    write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x01 | vhv_init_byte);

    int64_t start_ms = esp_timer_get_time() / 1000;
    uint8_t status = 0;
    while (1) {
        if (read_reg8(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &status) != ESP_OK) return false;
        if ((status & 0x07) != 0) break;
        if ((esp_timer_get_time() / 1000 - start_ms) > dev->timeout_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    write_reg8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x00);
    return true;
}

esp_err_t vl53l0x_init(vl53l0x_dev_t *dev, bool io_2v8)
{
    if (!dev) return ESP_ERR_INVALID_ARG;

    /* 1. Kiểm tra thanh ghi nhận diện Model ID (0xC0 == 0xEE theo Table 4 Datasheet) */
    uint8_t model_id = 0;
    esp_err_t err = read_reg8(dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (err != ESP_OK || model_id != 0xEE) {
        ESP_LOGE(TAG, "[0x%02X] VL53L0X Model ID mismatch (read 0x%02X, expected 0xEE)",
                 dev->i2c_dev.addr, model_id);
        return ESP_FAIL;
    }

    /* 2. Thiết lập chế độ IOVDD 2V8 (nếu dùng 2.8V/3.3V) */
    if (io_2v8) {
        uint8_t vhv = 0;
        read_reg8(dev, VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, &vhv);
        write_reg8(dev, VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, vhv | 0x01);
    }

    /* 3. Thiết lập chế độ I2C Standard Mode và đọc biến stop_variable */
    write_reg8(dev, 0x88, 0x00);
    write_reg8(dev, 0x80, 0x01);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);
    read_reg8(dev, 0x91, &dev->stop_variable);
    write_reg8(dev, 0x00, 0x01);
    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x00);

    /* Tắt SIGNAL_RATE_MSRC và SIGNAL_RATE_PRE_RANGE limit checks */
    uint8_t msrc = 0;
    read_reg8(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, &msrc);
    write_reg8(dev, VL53L0X_REG_MSRC_CONFIG_CONTROL, msrc | 0x12);

    /* Đặt ngưỡng signal rate limit = 0.25 MCPS (Q9.7 format = 32) */
    write_reg16(dev, VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, 32);
    write_reg8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0xFF);

    /* 4. Cấu hình Reference SPADs (Section 2.3.1 Datasheet) */
    uint8_t spad_count = 0;
    bool spad_type_is_aperture = false;
    if (!get_spad_info(dev, &spad_count, &spad_type_is_aperture)) {
        ESP_LOGE(TAG, "[0x%02X] Failed to get SPAD info", dev->i2c_dev.addr);
        return ESP_FAIL;
    }

    uint8_t ref_spad_map[6] = { 0 };
    read_multi(dev, VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    write_reg8(dev, VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    uint8_t first_spad_to_enable = spad_type_is_aperture ? 12 : 0;
    uint8_t spads_enabled = 0;

    for (uint8_t i = 0; i < 48; i++) {
        if (i < first_spad_to_enable || spads_enabled == spad_count) {
            ref_spad_map[i / 8] &= ~(1 << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x1) {
            spads_enabled++;
        }
    }
    write_multi(dev, VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    /* 5. Nạp bảng Tuning Settings mặc định từ ST API */
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x09, 0x00);
    write_reg8(dev, 0x10, 0x00);
    write_reg8(dev, 0x11, 0x00);

    write_reg8(dev, 0x24, 0x01);
    write_reg8(dev, 0x25, 0xFF);
    write_reg8(dev, 0x75, 0x00);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x4E, 0x2C);
    write_reg8(dev, 0x48, 0x00);
    write_reg8(dev, 0x30, 0x20);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x30, 0x09);
    write_reg8(dev, 0x54, 0x00);
    write_reg8(dev, 0x31, 0x04);
    write_reg8(dev, 0x32, 0x03);
    write_reg8(dev, 0x40, 0x83);
    write_reg8(dev, 0x46, 0x25);
    write_reg8(dev, 0x60, 0x00);
    write_reg8(dev, 0x27, 0x00);
    write_reg8(dev, 0x50, 0x06);
    write_reg8(dev, 0x51, 0x00);
    write_reg8(dev, 0x52, 0x96);
    write_reg8(dev, 0x56, 0x08);
    write_reg8(dev, 0x57, 0x30);
    write_reg8(dev, 0x61, 0x00);
    write_reg8(dev, 0x62, 0x00);
    write_reg8(dev, 0x64, 0x00);
    write_reg8(dev, 0x65, 0x00);
    write_reg8(dev, 0x66, 0xA0);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x22, 0x32);
    write_reg8(dev, 0x47, 0x14);
    write_reg8(dev, 0x49, 0xFF);
    write_reg8(dev, 0x4A, 0x00);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x7A, 0x0A);
    write_reg8(dev, 0x7B, 0x00);
    write_reg8(dev, 0x78, 0x21);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x23, 0x34);
    write_reg8(dev, 0x42, 0x00);
    write_reg8(dev, 0x44, 0xFF);
    write_reg8(dev, 0x45, 0x26);
    write_reg8(dev, 0x46, 0x05);
    write_reg8(dev, 0x40, 0x40);
    write_reg8(dev, 0x0E, 0x06);
    write_reg8(dev, 0x20, 0x1A);
    write_reg8(dev, 0x43, 0x40);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x34, 0x03);
    write_reg8(dev, 0x35, 0x44);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x31, 0x04);
    write_reg8(dev, 0x4B, 0x09);
    write_reg8(dev, 0x4C, 0x05);
    write_reg8(dev, 0x4D, 0x04);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x44, 0x00);
    write_reg8(dev, 0x45, 0x20);
    write_reg8(dev, 0x47, 0x08);
    write_reg8(dev, 0x48, 0x28);
    write_reg8(dev, 0x67, 0x00);
    write_reg8(dev, 0x70, 0x04);
    write_reg8(dev, 0x71, 0x01);
    write_reg8(dev, 0x72, 0xFE);
    write_reg8(dev, 0x76, 0x00);
    write_reg8(dev, 0x77, 0x00);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x0D, 0x01);

    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x01);
    write_reg8(dev, 0x01, 0xF8);

    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x8E, 0x01);
    write_reg8(dev, 0x00, 0x01);
    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x00);

    /* 6. Cấu hình ngắt GPIO1 khi có mẫu dữ liệu mới (New Sample Ready) */
    write_reg8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    uint8_t gpio_hv = 0;
    read_reg8(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, &gpio_hv);
    write_reg8(dev, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, gpio_hv & ~0x10);
    write_reg8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    /* Bật MSRC, PRE-RANGE, FINAL-RANGE (0xE8) */
    write_reg8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    /* 7. Thực hiện hiệu chuẩn nhiệt độ VHV và Phase */
    write_reg8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!perform_single_ref_calibration(dev, 0x40)) {
        ESP_LOGE(TAG, "[0x%02X] VHV calibration failed", dev->i2c_dev.addr);
        return ESP_FAIL;
    }

    write_reg8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!perform_single_ref_calibration(dev, 0x00)) {
        ESP_LOGE(TAG, "[0x%02X] Phase calibration failed", dev->i2c_dev.addr);
        return ESP_FAIL;
    }

    /* Khôi phục cấu hình chuỗi đo chuẩn (~33ms timing budget mặc định) */
    write_reg8(dev, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    dev->is_initialized = true;
    ESP_LOGI(TAG, "VL53L0X at 0x%02X initialized successfully", dev->i2c_dev.addr);
    return ESP_OK;
}

esp_err_t vl53l0x_start_continuous(vl53l0x_dev_t *dev, uint32_t period_ms)
{
    if (!dev || !dev->is_initialized) return ESP_ERR_INVALID_STATE;

    write_reg8(dev, 0x80, 0x01);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);
    write_reg8(dev, 0x91, dev->stop_variable);
    write_reg8(dev, 0x00, 0x01);
    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x00);

    if (period_ms != 0) {
        /* Chế độ Timed Continuous Ranging */
        uint16_t osc_calibrate_val = 0;
        read_reg16(dev, VL53L0X_REG_OSC_CALIBRATE_VAL, &osc_calibrate_val);
        if (osc_calibrate_val != 0) {
            period_ms *= osc_calibrate_val;
        }
        write_reg32(dev, VL53L0X_REG_SYSTEM_INTERMEASUREMENT_PERIOD, period_ms);
        return write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x04);
    } else {
        /* Chế độ Back-to-Back Continuous Ranging */
        return write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x02);
    }
}

esp_err_t vl53l0x_stop_continuous(vl53l0x_dev_t *dev)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x01);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);
    write_reg8(dev, 0x91, 0x00);
    write_reg8(dev, 0x00, 0x01);
    write_reg8(dev, 0xFF, 0x00);
    return ESP_OK;
}

esp_err_t vl53l0x_data_ready(vl53l0x_dev_t *dev, bool *ready)
{
    if (!dev || !ready) return ESP_ERR_INVALID_ARG;
    uint8_t status = 0;
    esp_err_t err = read_reg8(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &status);
    if (err == ESP_OK) {
        *ready = ((status & 0x07) != 0);
    } else {
        *ready = false;
    }
    return err;
}

esp_err_t vl53l0x_read_range_continuous_mm(vl53l0x_dev_t *dev, uint16_t *distance_mm)
{
    if (!dev || !distance_mm) return ESP_ERR_INVALID_ARG;

    int64_t start_ms = esp_timer_get_time() / 1000;
    uint8_t status = 0;
    while (1) {
        esp_err_t err = read_reg8(dev, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &status);
        if (err != ESP_OK) return err;
        if ((status & 0x07) != 0) break;
        if ((esp_timer_get_time() / 1000 - start_ms) > dev->timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    /* Khoảng cách (mm) nằm tại thanh ghi RESULT_RANGE_STATUS + 10 (0x14 + 10 = 0x1E) */
    esp_err_t err = read_reg16(dev, VL53L0X_REG_RESULT_RANGE_STATUS + 10, distance_mm);
    write_reg8(dev, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    return err;
}

esp_err_t vl53l0x_read_range_single_mm(vl53l0x_dev_t *dev, uint16_t *distance_mm)
{
    if (!dev || !distance_mm) return ESP_ERR_INVALID_ARG;

    write_reg8(dev, 0x80, 0x01);
    write_reg8(dev, 0xFF, 0x01);
    write_reg8(dev, 0x00, 0x00);
    write_reg8(dev, 0x91, dev->stop_variable);
    write_reg8(dev, 0x00, 0x01);
    write_reg8(dev, 0xFF, 0x00);
    write_reg8(dev, 0x80, 0x00);

    write_reg8(dev, VL53L0X_REG_SYSRANGE_START, 0x01);

    int64_t start_ms = esp_timer_get_time() / 1000;
    uint8_t sysrange = 1;
    while (sysrange & 0x01) {
        if (read_reg8(dev, VL53L0X_REG_SYSRANGE_START, &sysrange) != ESP_OK) return ESP_FAIL;
        if ((esp_timer_get_time() / 1000 - start_ms) > dev->timeout_ms) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    return vl53l0x_read_range_continuous_mm(dev, distance_mm);
}

