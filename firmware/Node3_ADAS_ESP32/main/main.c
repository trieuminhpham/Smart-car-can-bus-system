/**
 * @file main.c
 * @brief Firmware Node 3 (ADAS / Safety) trên ESP32-S3 SuperMini:
 *        1. Đọc 2 cảm biến VL53L0X (Trái 0x2A, Phải 0x2B - trực tiếp) và ma trận 4x4 VL53L5CX (Trước 0x29 - lọc trung bình 10 mẫu).
 *        2. Xử lý ma trận 4x4 và các ngưỡng an toàn y hệt thuật toán trên Python Visualizer:
 *           - Lật gương ma trận 4x4 theo chiều ngang (Trái <-> Phải: cột c <-> cột 3 - c).
 *           - Hàng dưới cùng (Row 3: Z12..Z15): Kiểm tra VỰC với ngưỡng > 15 cm (> 150 mm -> Cảnh báo VỰC).
 *           - Hàng thứ 2 từ dưới lên (Row 2: Z8..Z11): Bỏ qua không xét cảnh báo.
 *           - Hai hàng trên cao nhất (Row 0, Row 1: Z0..Z7): Kiểm tra VẬT CẢN TRƯỚC với ngưỡng < 10 cm (< 100 mm -> DỪNG).
 *           - Hai cảm biến VL53L0X (Trái #1, Phải #2): Kiểm tra VẬT CẢN TRÁI / PHẢI với ngưỡng < 10 cm (< 100 mm -> DỪNG).
 *        3. Truyền các bản tin lên mạng CAN Bus (500 kbps, GPIO 10 TX, GPIO 11 RX) theo chuẩn của nhóm:
 *           - CAN ID 0x050 (AEB_TRIGGER, DLC=2): Phát ngay lập tức khi có sự kiện DỪNG (Vật cản < 10cm hoặc Vực > 15cm) và định kỳ.
 *           - CAN ID 0x250 (DISTANCE_OBSTACLE, DLC=5, 100ms):
 *             + B0: Vật cản trước VL53L5CX (cm)
 *             + B1: Vật cản trái VL53L0X #1 (cm)
 *             + B2: Vật cản phải VL53L0X #2 (cm)
 *             + B3: Khoảng cách vực VL53L5CX hàng dưới cùng (cm)
 *             + B4: Cờ cảnh báo bitmask (bit0: Front<10cm, bit1: Left<10cm, bit2: Right<10cm, bit3: Cliff>15cm)
 *           - CAN ID 0x702 (HEARTBEAT_ADAS, DLC=1, 200ms): Báo trạng thái hoạt động của Node 3.
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "i2cdev.h"
#include "vl53l0x.h"
#include "vl53l5cx_api.h"
#include "node_adas_can_if.h"

static const char *TAG = "TOF_ADAS_CAN";

/* ================= ĐỊNH NGHĨA CHÂN GPIO & I2C / CAN (THEO SODONOICHAN.MD) ================= */
#define I2C_MASTER_PORT             I2C_NUM_0
#define DEFAULT_SDA_IO              GPIO_NUM_8
#define DEFAULT_SCL_IO              GPIO_NUM_9
#define I2C_MASTER_FREQ_HZ          100000

#define PIN_XSHUT_L0X_1             GPIO_NUM_1  /* Chân X (XSHUT) của VL53L0X #1 (Trái) */
#define PIN_XSHUT_L0X_2             GPIO_NUM_2  /* Chân X (XSHUT) của VL53L0X #2 (Phải) */
#define PIN_LPN_L5CX                GPIO_NUM_4  /* Chân LPn của VL53L5CX (Ma trận Trước) */

#define PIN_CAN_TX                  ADAS_CAN_TX_GPIO_DEFAULT /* GPIO 10 -> CTX của SN65HVD230 */
#define PIN_CAN_RX                  ADAS_CAN_RX_GPIO_DEFAULT /* GPIO 11 -> CRX của SN65HVD230 */

/* Địa chỉ I2C 7-bit sau khi phân bổ */
#define ADDR_L0X_DEFAULT_7BIT       0x29        /* 0x52 (8-bit) */
#define ADDR_L0X_1_7BIT             0x2A        /* 0x54 (8-bit) */
#define ADDR_L0X_2_7BIT             0x2B        /* 0x56 (8-bit) */
#define ADDR_L5CX_DEFAULT_7BIT      0x29        /* 0x52 (8-bit) */

/* ================= CẤU HÌNH MA TRẬN 4x4 & CÁC NGƯỠNG CẢNH BÁO (ĐỒNG BỘ VỚI PYTHON) ================= */
#define L5CX_MATRIX_DIM             4
#define L5CX_NUM_ZONES              16          /* VL53L5CX_RESOLUTION_4X4 = 16 zones */
#define FILTER_WINDOW_SIZE          10          /* 10 mẫu trung bình trượt trên ESP32-S3 */

/* Ngưỡng an toàn tính bằng mm & cm (đồng bộ 100% với visualize_tof.py) */
#define THRESHOLD_L0X_STOP_MM       100         /* 2x VL53L0X (Trái/Phải) < 10 cm (100 mm) -> Vật cản, DỪNG */
#define THRESHOLD_L5CX_OBST_MM      100         /* Hàng 3,4 trên cao nhất (Row 0, Row 1) < 10 cm (100 mm) -> Vật cản, DỪNG */
#define THRESHOLD_L5CX_CLIFF_MM     150         /* Hàng dưới cùng (Row 3) > 15 cm (150 mm) -> Cảnh báo VỰC */
#define THRESHOLD_AEB_RELEASE_MM    130         /* Ngưỡng trễ nhả phanh vật cản (>= 13 cm) để chống dao động đóng/ngắt */

/* Chu kỳ truyền UART & CAN Bus */
#define UART_And_CAN250_PERIOD_US   100000      /* 100 ms (10 Hz) cho UART TOF_DATA và CAN 0x250 */
#define CAN_HEARTBEAT_PERIOD_US     200000      /* 200 ms (5 Hz) cho CAN Heartbeat 0x702 */

/* ================= CẤU TRÚC BỘ LỌC TRUNG BÌNH TRƯỢT CẮT NHIỄU GAI (TRIMMED MOVING AVERAGE) ================= */
typedef struct {
    int32_t buf[FILTER_WINDOW_SIZE];
    int     head;
    int     count;
} moving_avg_filter_t;

static void filter_reset(moving_avg_filter_t *f)
{
    memset(f, 0, sizeof(moving_avg_filter_t));
}

static int32_t filter_push(moving_avg_filter_t *f, int32_t new_val)
{
    f->buf[f->head] = new_val;
    f->head = (f->head + 1) % FILTER_WINDOW_SIZE;
    if (f->count < FILTER_WINDOW_SIZE) {
        f->count++;
    }

    if (f->count >= 5) {
        int32_t min_v = f->buf[0];
        int32_t max_v = f->buf[0];
        int64_t sum = 0;
        for (int i = 0; i < f->count; i++) {
            int32_t v = f->buf[i];
            sum += v;
            if (v < min_v) min_v = v;
            if (v > max_v) max_v = v;
        }
        sum -= (min_v + max_v);
        int valid_cnt = f->count - 2;
        return (int32_t)((sum + (valid_cnt / 2)) / valid_cnt);
    }

    int64_t sum = 0;
    for (int i = 0; i < f->count; i++) {
        sum += f->buf[i];
    }
    return (int32_t)((sum + (f->count / 2)) / f->count);
}

/* Hệ số bù góc quang học (Radial Cosine Correction) cho ma trận 4x4 */
static const uint16_t s_zone_optical_scale_x1000[16] = {
    955,  978,  978,  955,
    978, 1000, 1000,  978,
    978, 1000, 1000,  978,
    955,  978,  978,  955
};

static const uint8_t s_nearest_inner_zone[16] = {
    5,  5,  6,  6,
    5,  5,  6,  6,
    9,  9, 10, 10,
    9,  9, 10, 10
};

/* ================= BIẾN TOÀN CỤC (BSS) ================= */
static gpio_num_t             s_active_sda = DEFAULT_SDA_IO;
static gpio_num_t             s_active_scl = DEFAULT_SCL_IO;

static vl53l0x_dev_t          s_l0x_1_dev;
static vl53l0x_dev_t          s_l0x_2_dev;
static i2c_dev_t              s_l5cx_i2c_dev;
static VL53L5CX_Configuration s_l5cx_dev;
static VL53L5CX_ResultsData   s_l5cx_results;

static bool s_l0x_1_online = false;
static bool s_l0x_2_online = false;
static bool s_l5cx_online  = false;

static moving_avg_filter_t s_filter_l5cx[L5CX_NUM_ZONES];

/* s_raw_filtered_mm: Ma trận 4x4 sau khi lọc trung bình (chưa lật gương, để gửi UART cho Python tự lật) */
static int16_t s_raw_filtered_mm[L5CX_NUM_ZONES];
/* s_mirrored_matrix_mm: Ma trận 4x4 ĐÃ LẬT GƯƠNG NGANG (Trái <-> Phải) trên ESP32-S3 để xét ngưỡng CAN Bus */
static int16_t s_mirrored_matrix_mm[L5CX_MATRIX_DIM][L5CX_MATRIX_DIM];

static char s_tx_buf[512];

/* Cấu trúc lưu kết quả đánh giá ngưỡng an toàn để gửi lên CAN Bus */
typedef struct {
    uint8_t front_obstacle_cm;  /* Khoảng cách vật cản gần nhất ở 2 hàng trên cao nhất (R0, R1) */
    uint8_t left_l0x_cm;        /* Khoảng cách VL53L0X #1 (Trái) */
    uint8_t right_l0x_cm;       /* Khoảng cách VL53L0X #2 (Phải) */
    uint8_t cliff_max_cm;       /* Khoảng cách lớn nhất ở hàng dưới cùng (R3 - phát hiện vực) */
    uint8_t alert_flags;        /* Bitmask: CAN_OBS_FLAG_FRONT_STOP | LEFT_STOP | RIGHT_STOP | CLIFF_DETECT */
    uint8_t aeb_state;          /* CAN_AEB_RELEASE (0), CAN_AEB_STOP_OBSTACLE (1), CAN_AEB_STOP_CLIFF (2) */
    uint8_t aeb_trigger_cm;     /* Giá trị khoảng cách gây kích hoạt AEB (cm) */
} adas_evaluation_t;

static inline uint8_t mm_to_cm_u8(int32_t mm_val)
{
    if (mm_val < 0) {
        return 255U; /* 255 cm = Không có vật cản / Out of range */
    }
    int32_t cm = (mm_val + 5) / 10;
    if (cm > 254) {
        cm = 254;
    }
    return (uint8_t)cm;
}

/**
 * @brief Phát 9 xung clock trên SCL để giải phóng bus I2C nếu có slave bị kẹt
 */
static void i2c_bus_clear_and_diagnose(gpio_num_t sda_pin, gpio_num_t scl_pin)
{
    i2cdev_done();
    i2cdev_init();

    gpio_config_t diag_conf = {
        .pin_bit_mask = (1ULL << sda_pin) | (1ULL << scl_pin),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&diag_conf);

    gpio_set_level(sda_pin, 1);
    gpio_set_level(scl_pin, 1);
    esp_rom_delay_us(50);

    int sda_before = gpio_get_level(sda_pin);
    int scl_before = gpio_get_level(scl_pin);

    for (int i = 0; i < 9; i++) {
        gpio_set_level(scl_pin, 0);
        esp_rom_delay_us(10);
        gpio_set_level(scl_pin, 1);
        esp_rom_delay_us(10);
    }
    gpio_set_level(sda_pin, 0);
    esp_rom_delay_us(10);
    gpio_set_level(scl_pin, 1);
    esp_rom_delay_us(10);
    gpio_set_level(sda_pin, 1);
    esp_rom_delay_us(10);

    int sda_after = gpio_get_level(sda_pin);
    int scl_after = gpio_get_level(scl_pin);

    ESP_LOGI(TAG, "[Bus Diagnose] Pin levels: SDA(GPIO%d)=%d->%d | SCL(GPIO%d)=%d->%d",
             sda_pin, sda_before, sda_after, scl_pin, scl_before, scl_after);
}

static int scan_i2c_bus_on_pins(const char *stage_name, gpio_num_t sda_pin, gpio_num_t scl_pin)
{
    ESP_LOGI(TAG, "--- I2C Bus Scan [%s] (SDA=GPIO%d, SCL=GPIO%d @ %d Hz) ---",
             stage_name, sda_pin, scl_pin, I2C_MASTER_FREQ_HZ);
    i2c_dev_t probe_dev;
    memset(&probe_dev, 0, sizeof(probe_dev));
    probe_dev.port = I2C_MASTER_PORT;
    probe_dev.cfg.mode = I2C_MODE_MASTER;
    probe_dev.cfg.sda_io_num = sda_pin;
    probe_dev.cfg.scl_io_num = scl_pin;
    probe_dev.cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    probe_dev.cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    probe_dev.cfg.master.clk_speed = I2C_MASTER_FREQ_HZ;

    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        probe_dev.addr = addr;
        if (i2c_dev_probe(&probe_dev, I2C_DEV_WRITE) == ESP_OK) {
            ESP_LOGI(TAG, "  -> [FOUND] I2C device at 0x%02X (7-bit) / 0x%02X (8-bit)", addr, addr << 1);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "  -> No I2C device found on (SDA=GPIO%d, SCL=GPIO%d)!", sda_pin, scl_pin);
    }
    return found;
}

static void detect_and_select_i2c_pins(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_XSHUT_L0X_1) |
                        (1ULL << PIN_XSHUT_L0X_2) |
                        (1ULL << PIN_LPN_L5CX),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    gpio_set_level(PIN_XSHUT_L0X_1, 1);
    gpio_set_level(PIN_XSHUT_L0X_2, 1);
    gpio_set_level(PIN_LPN_L5CX, 1);
    vTaskDelay(pdMS_TO_TICKS(30));

    i2c_bus_clear_and_diagnose(DEFAULT_SDA_IO, DEFAULT_SCL_IO);
    if (scan_i2c_bus_on_pins("Probe Normal (SDA=8, SCL=9)", DEFAULT_SDA_IO, DEFAULT_SCL_IO) > 0) {
        s_active_sda = DEFAULT_SDA_IO;
        s_active_scl = DEFAULT_SCL_IO;
        return;
    }

    i2c_bus_clear_and_diagnose(DEFAULT_SCL_IO, DEFAULT_SDA_IO);
    if (scan_i2c_bus_on_pins("Probe Swapped (SDA=9, SCL=8)", DEFAULT_SCL_IO, DEFAULT_SDA_IO) > 0) {
        s_active_sda = DEFAULT_SCL_IO;
        s_active_scl = DEFAULT_SDA_IO;
        return;
    }

    s_active_sda = DEFAULT_SDA_IO;
    s_active_scl = DEFAULT_SCL_IO;
}

static void init_control_pins_all_low(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_XSHUT_L0X_1) |
                        (1ULL << PIN_XSHUT_L0X_2) |
                        (1ULL << PIN_LPN_L5CX),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    gpio_set_level(PIN_XSHUT_L0X_1, 0);
    gpio_set_level(PIN_XSHUT_L0X_2, 0);
    gpio_set_level(PIN_LPN_L5CX, 0);

    vTaskDelay(pdMS_TO_TICKS(30));
}

static void setup_all_sensors(void)
{
    s_l0x_1_online = false;
    s_l0x_2_online = false;
    s_l5cx_online  = false;

    for (int i = 0; i < L5CX_NUM_ZONES; i++) {
        filter_reset(&s_filter_l5cx[i]);
    }

    detect_and_select_i2c_pins();

    ESP_LOGI(TAG, "Step 0: Putting all 3 ToF sensors into Standby (XSHUT/LPn = LOW)...");
    init_control_pins_all_low();

    /* BƯỚC 1: VL53L0X #1 (Trái - GPIO 1) -> 0x2A */
    ESP_LOGI(TAG, "Step 1: Powering up VL53L0X #1 [LEFT] (GPIO %d)...", PIN_XSHUT_L0X_1);
    gpio_set_level(PIN_XSHUT_L0X_1, 1);
    vTaskDelay(pdMS_TO_TICKS(25));

    vl53l0x_init_desc(&s_l0x_1_dev, I2C_MASTER_PORT, ADDR_L0X_DEFAULT_7BIT,
                      s_active_sda, s_active_scl);

    bool l0x1_present = (i2c_dev_probe(&s_l0x_1_dev.i2c_dev, I2C_DEV_WRITE) == ESP_OK);
    if (l0x1_present) {
        vl53l0x_set_address(&s_l0x_1_dev, ADDR_L0X_1_7BIT);
    } else {
        s_l0x_1_dev.i2c_dev.addr = ADDR_L0X_1_7BIT;
        l0x1_present = (i2c_dev_probe(&s_l0x_1_dev.i2c_dev, I2C_DEV_WRITE) == ESP_OK);
    }

    if (l0x1_present && vl53l0x_init(&s_l0x_1_dev, true) == ESP_OK) {
        vl53l0x_start_continuous(&s_l0x_1_dev, 0);
        s_l0x_1_online = true;
        ESP_LOGI(TAG, "  -> VL53L0X #1 [LEFT] READY at 0x%02X", ADDR_L0X_1_7BIT);
    } else {
        ESP_LOGW(TAG, "  -> VL53L0X #1 [LEFT] not detected!");
    }

    /* BƯỚC 2: VL53L0X #2 (Phải - GPIO 2) -> 0x2B */
    ESP_LOGI(TAG, "Step 2: Powering up VL53L0X #2 [RIGHT] (GPIO %d)...", PIN_XSHUT_L0X_2);
    gpio_set_level(PIN_XSHUT_L0X_2, 1);
    vTaskDelay(pdMS_TO_TICKS(25));

    vl53l0x_init_desc(&s_l0x_2_dev, I2C_MASTER_PORT, ADDR_L0X_DEFAULT_7BIT,
                      s_active_sda, s_active_scl);

    bool l0x2_present = (i2c_dev_probe(&s_l0x_2_dev.i2c_dev, I2C_DEV_WRITE) == ESP_OK);
    if (l0x2_present) {
        vl53l0x_set_address(&s_l0x_2_dev, ADDR_L0X_2_7BIT);
    } else {
        s_l0x_2_dev.i2c_dev.addr = ADDR_L0X_2_7BIT;
        l0x2_present = (i2c_dev_probe(&s_l0x_2_dev.i2c_dev, I2C_DEV_WRITE) == ESP_OK);
    }

    if (l0x2_present && vl53l0x_init(&s_l0x_2_dev, true) == ESP_OK) {
        vl53l0x_start_continuous(&s_l0x_2_dev, 0);
        s_l0x_2_online = true;
        ESP_LOGI(TAG, "  -> VL53L0X #2 [RIGHT] READY at 0x%02X", ADDR_L0X_2_7BIT);
    } else {
        ESP_LOGW(TAG, "  -> VL53L0X #2 [RIGHT] not detected!");
    }

    /* BƯỚC 3: VL53L5CX (Ma trận Trước 4x4 - GPIO 4) -> 0x29 */
    ESP_LOGI(TAG, "Step 3: Enabling VL53L5CX [FRONT MATRIX 4x4] (LPn GPIO %d = HIGH)...", PIN_LPN_L5CX);
    gpio_set_level(PIN_LPN_L5CX, 1);
    vTaskDelay(pdMS_TO_TICKS(35));

    scan_i2c_bus_on_pins("After powering all 3 sensors", s_active_sda, s_active_scl);

    memset(&s_l5cx_i2c_dev, 0, sizeof(i2c_dev_t));
    s_l5cx_i2c_dev.port = I2C_MASTER_PORT;
    s_l5cx_i2c_dev.addr = ADDR_L5CX_DEFAULT_7BIT;
    s_l5cx_i2c_dev.cfg.mode = I2C_MODE_MASTER;
    s_l5cx_i2c_dev.cfg.sda_io_num = s_active_sda;
    s_l5cx_i2c_dev.cfg.scl_io_num = s_active_scl;
    s_l5cx_i2c_dev.cfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    s_l5cx_i2c_dev.cfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    s_l5cx_i2c_dev.cfg.master.clk_speed = I2C_MASTER_FREQ_HZ;
    i2c_dev_create_mutex(&s_l5cx_i2c_dev);

    if (i2c_dev_probe(&s_l5cx_i2c_dev, I2C_DEV_WRITE) == ESP_OK) {
        memset(&s_l5cx_dev, 0, sizeof(s_l5cx_dev));
        s_l5cx_dev.platform.address  = VL53L5CX_DEFAULT_I2C_ADDRESS;
        s_l5cx_dev.platform.i2c_port = I2C_MASTER_PORT;
        s_l5cx_dev.platform.lpn_pin  = PIN_LPN_L5CX;
        s_l5cx_dev.platform.i2c_dev  = &s_l5cx_i2c_dev;

        uint8_t is_alive = 0;
        uint8_t status = vl53l5cx_is_alive(&s_l5cx_dev, &is_alive);
        if (status == VL53L5CX_STATUS_OK && is_alive) {
            ESP_LOGI(TAG, "  -> VL53L5CX detected at 0x29! Loading ULD firmware (~84KB)...");
            s_l5cx_i2c_dev.cfg.master.clk_speed = 400000;
            status = vl53l5cx_init(&s_l5cx_dev);
            if (status != VL53L5CX_STATUS_OK) {
                s_l5cx_i2c_dev.cfg.master.clk_speed = 100000;
                status = vl53l5cx_init(&s_l5cx_dev);
            }
            s_l5cx_i2c_dev.cfg.master.clk_speed = I2C_MASTER_FREQ_HZ;

            if (status == VL53L5CX_STATUS_OK) {
                status |= vl53l5cx_set_resolution(&s_l5cx_dev, VL53L5CX_RESOLUTION_4X4);
                status |= vl53l5cx_set_ranging_mode(&s_l5cx_dev, VL53L5CX_RANGING_MODE_AUTONOMOUS);
                status |= vl53l5cx_set_ranging_frequency_hz(&s_l5cx_dev, 15);
                status |= vl53l5cx_set_integration_time_ms(&s_l5cx_dev, 35);
                status |= vl53l5cx_set_sharpener_percent(&s_l5cx_dev, 5);
                status |= vl53l5cx_set_target_order(&s_l5cx_dev, VL53L5CX_TARGET_ORDER_STRONGEST);
                status |= vl53l5cx_set_VHV_repeat_count(&s_l5cx_dev, 5);
                status |= vl53l5cx_start_ranging(&s_l5cx_dev);

                if (status == VL53L5CX_STATUS_OK) {
                    s_l5cx_online = true;
                    ESP_LOGI(TAG, "  -> VL53L5CX ULD READY (4x4 High-SNR Mode)!");
                }
            }
        }
    }
}

/**
 * @brief Đọc, bù góc, lọc trung bình 10 mẫu và LẬT GƯƠNG NGANG ma trận 4x4 của VL53L5CX
 */
static void process_l5cx_4x4_frame(void)
{
    int32_t raw_valid[L5CX_NUM_ZONES];
    bool    is_high_conf[L5CX_NUM_ZONES];

    for (int i = 0; i < L5CX_NUM_ZONES; i++) {
        int16_t  d     = s_l5cx_results.distance_mm[VL53L5CX_NB_TARGET_PER_ZONE * i];
        uint8_t  st    = s_l5cx_results.target_status[VL53L5CX_NB_TARGET_PER_ZONE * i];
        uint16_t sigma = s_l5cx_results.range_sigma_mm[VL53L5CX_NB_TARGET_PER_ZONE * i];
        uint8_t  nb    = s_l5cx_results.nb_target_detected[i];

        int32_t corrected_d = ((int32_t)d * (int32_t)s_zone_optical_scale_x1000[i] + 500) / 1000;

        if (nb > 0 && (st == 5 || st == 9 || st == 6) && corrected_d >= 10 && corrected_d <= 4000 && sigma < 45) {
            raw_valid[i]    = corrected_d;
            is_high_conf[i] = true;
        } else if (nb > 0 && st != 255 && st != 0 && corrected_d >= 10 && corrected_d <= 4000) {
            raw_valid[i]    = corrected_d;
            is_high_conf[i] = false;
        } else {
            raw_valid[i]    = -1;
            is_high_conf[i] = false;
        }
    }

    for (int i = 0; i < L5CX_NUM_ZONES; i++) {
        int32_t val_to_filter = raw_valid[i];
        uint8_t inner_idx     = s_nearest_inner_zone[i];

        if (i != inner_idx) {
            if (!is_high_conf[i] && is_high_conf[inner_idx]) {
                if (val_to_filter > 0) {
                    val_to_filter = (val_to_filter * 65 + raw_valid[inner_idx] * 35 + 50) / 100;
                } else {
                    val_to_filter = raw_valid[inner_idx];
                }
            }
        }

        if (val_to_filter > 0) {
            s_raw_filtered_mm[i] = (int16_t)filter_push(&s_filter_l5cx[i], val_to_filter);
        }
    }

    /* Thực hiện LẬT GƯƠNG THEO CHIỀU NGANG (Trái thành Phải, Phải thành Trái):
     * Cột c sau khi lật = Cột (3 - c) của dữ liệu gốc */
    for (int r = 0; r < L5CX_MATRIX_DIM; r++) {
        for (int c = 0; c < L5CX_MATRIX_DIM; c++) {
            int src_col = (L5CX_MATRIX_DIM - 1) - c;
            s_mirrored_matrix_mm[r][c] = s_raw_filtered_mm[r * L5CX_MATRIX_DIM + src_col];
        }
    }
}

/**
 * @brief Đánh giá toàn bộ ngưỡng vật cản và vực trên ESP32-S3 (đồng bộ 100% với logic Python):
 *        - Hàng 0, Hàng 1 (2 hàng trên cao nhất): Vật cản trước < 10 cm (100 mm) -> DỪNG
 *        - Hàng 2 (hàng thứ 2 từ dưới lên)      : BỎ QUA không đọc
 *        - Hàng 3 (hàng dưới cùng)              : Vực > 15 cm (150 mm) -> Cảnh báo VỰC
 *        - VL53L0X #1 (Trái) & VL53L0X #2 (Phải): Vật cản trái/phải < 10 cm (100 mm) -> DỪNG
 */
static void evaluate_adas_thresholds(int32_t l0x_left_mm, int32_t l0x_right_mm, adas_evaluation_t *out_eval)
{
    memset(out_eval, 0, sizeof(adas_evaluation_t));

    /* 1. Đánh giá 2 cảm biến VL53L0X Trái & Phải (ngưỡng 10 cm = 100 mm) */
    out_eval->left_l0x_cm  = mm_to_cm_u8(l0x_left_mm);
    out_eval->right_l0x_cm = mm_to_cm_u8(l0x_right_mm);

    if (l0x_left_mm >= 0 && l0x_left_mm < THRESHOLD_L0X_STOP_MM) {
        out_eval->alert_flags |= CAN_OBS_FLAG_LEFT_STOP;
    }
    if (l0x_right_mm >= 0 && l0x_right_mm < THRESHOLD_L0X_STOP_MM) {
        out_eval->alert_flags |= CAN_OBS_FLAG_RIGHT_STOP;
    }

    /* 2. Đánh giá 2 hàng trên cao nhất (Row 0, Row 1) của ma trận 4x4 đã lật gương -> Vật cản trước (< 10 cm) */
    int32_t min_front_mm = -1;
    for (int r = 0; r <= 1; r++) {
        for (int c = 0; c < L5CX_MATRIX_DIM; c++) {
            int16_t val_mm = s_mirrored_matrix_mm[r][c];
            if (val_mm >= 0) {
                if (min_front_mm < 0 || val_mm < min_front_mm) {
                    min_front_mm = val_mm;
                }
                if (val_mm < THRESHOLD_L5CX_OBST_MM) {
                    out_eval->alert_flags |= CAN_OBS_FLAG_FRONT_STOP;
                }
            }
        }
    }
    out_eval->front_obstacle_cm = mm_to_cm_u8(min_front_mm);

    /* 3. Hàng thứ 2 từ dưới lên (Row 2): BỎ QUA KHÔNG XÉT */

    /* 4. Đánh giá hàng dưới cùng (Row 3) của ma trận 4x4 đã lật gương -> Phát hiện VỰC (> 15 cm = 150 mm) */
    int32_t max_cliff_mm = -1;
    for (int c = 0; c < L5CX_MATRIX_DIM; c++) {
        int16_t val_mm = s_mirrored_matrix_mm[3][c];
        if (val_mm >= 0) {
            if (val_mm > max_cliff_mm) {
                max_cliff_mm = val_mm;
            }
            if (val_mm > THRESHOLD_L5CX_CLIFF_MM) {
                out_eval->alert_flags |= CAN_OBS_FLAG_CLIFF_DETECT;
            }
        }
    }
    out_eval->cliff_max_cm = (max_cliff_mm >= 0) ? mm_to_cm_u8(max_cliff_mm) : 0U;

    /* 5. Quyết định bản tin khẩn cấp AEB_TRIGGER (0x050):
     *    - Ưu tiên 1: Có bất kỳ vật cản nào (Trước L5CX, Trái L0X#1, Phải L0X#2) < 10 cm -> CAN_AEB_STOP_OBSTACLE (0x01)
     *    - Ưu tiên 2: Phát hiện vực ở hàng dưới cùng L5CX > 15 cm -> CAN_AEB_STOP_CLIFF (0x02)
     *    - Ngược lại: An toàn -> CAN_AEB_RELEASE (0x00)
     */
    uint8_t min_any_obstacle_cm = out_eval->front_obstacle_cm;
    if (out_eval->left_l0x_cm < min_any_obstacle_cm) {
        min_any_obstacle_cm = out_eval->left_l0x_cm;
    }
    if (out_eval->right_l0x_cm < min_any_obstacle_cm) {
        min_any_obstacle_cm = out_eval->right_l0x_cm;
    }

    if ((out_eval->alert_flags & (CAN_OBS_FLAG_FRONT_STOP | CAN_OBS_FLAG_LEFT_STOP | CAN_OBS_FLAG_RIGHT_STOP)) != 0U) {
        out_eval->aeb_state      = CAN_AEB_STOP_OBSTACLE;
        out_eval->aeb_trigger_cm = min_any_obstacle_cm;
    } else if ((out_eval->alert_flags & CAN_OBS_FLAG_CLIFF_DETECT) != 0U) {
        out_eval->aeb_state      = CAN_AEB_STOP_CLIFF;
        out_eval->aeb_trigger_cm = out_eval->cliff_max_cm;
    } else {
        out_eval->aeb_state      = CAN_AEB_RELEASE;
        out_eval->aeb_trigger_cm = min_any_obstacle_cm;
    }
}

/**
 * @brief Task chính đọc cảm biến ToF, xử lý ma trận 4x4, phát bản tin CAN Bus và xuất dữ liệu UART
 */
static void sensor_reader_task(void *arg)
{
    (void)arg;

    int32_t dist_l0x_1_mm = -1;
    int32_t dist_l0x_2_mm = -1;
    for (int i = 0; i < L5CX_NUM_ZONES; i++) {
        s_raw_filtered_mm[i] = -1;
    }
    for (int r = 0; r < L5CX_MATRIX_DIM; r++) {
        for (int c = 0; c < L5CX_MATRIX_DIM; c++) {
            s_mirrored_matrix_mm[r][c] = -1;
        }
    }

    /* Khởi tạo giao tiếp CAN Bus (TWAI 500 kbps trên GPIO 10 TX / GPIO 11 RX) */
    Node3_CAN_Init(PIN_CAN_TX, PIN_CAN_RX);

    /* Khởi tạo 3 cảm biến ToF trên bus I2C (GPIO 8 SDA / GPIO 9 SCL) */
    setup_all_sensors();

    int64_t last_tx_100ms_us = 0;
    int64_t last_hb_200ms_us = 0;
    uint8_t prev_aeb_state   = CAN_AEB_RELEASE;
    bool    has_pending_data = false;

    while (1) {
        /* 1. Đọc trực tiếp VL53L0X #1 (Trái - 0x2A) */
        if (s_l0x_1_online) {
            bool ready = false;
            if (vl53l0x_data_ready(&s_l0x_1_dev, &ready) == ESP_OK && ready) {
                uint16_t d = 0;
                if (vl53l0x_read_range_continuous_mm(&s_l0x_1_dev, &d) == ESP_OK) {
                    dist_l0x_1_mm = (int32_t)d;
                    has_pending_data = true;
                }
            }
        }

        /* 2. Đọc trực tiếp VL53L0X #2 (Phải - 0x2B) */
        if (s_l0x_2_online) {
            bool ready = false;
            if (vl53l0x_data_ready(&s_l0x_2_dev, &ready) == ESP_OK && ready) {
                uint16_t d = 0;
                if (vl53l0x_read_range_continuous_mm(&s_l0x_2_dev, &d) == ESP_OK) {
                    dist_l0x_2_mm = (int32_t)d;
                    has_pending_data = true;
                }
            }
        }

        /* 3. Đọc, lọc trung bình 10 mẫu và lật gương ngang ma trận 4x4 VL53L5CX (Trước - 0x29) */
        if (s_l5cx_online) {
            uint8_t is_ready = 0;
            if (vl53l5cx_check_data_ready(&s_l5cx_dev, &is_ready) == VL53L5CX_STATUS_OK && is_ready) {
                if (vl53l5cx_get_ranging_data(&s_l5cx_dev, &s_l5cx_results) == VL53L5CX_STATUS_OK) {
                    process_l5cx_4x4_frame();
                    has_pending_data = true;
                }
            }
        }

        /* 4. Nếu cả 3 cảm biến đều mất kết nối, gửi Heartbeat báo lỗi ngoại vi và thử khởi tạo lại */
        if (!s_l0x_1_online && !s_l0x_2_online && !s_l5cx_online) {
            Node3_CAN_SendHeartbeat(NODE_STATUS_PERIPH_ER);
            Node3_CAN_CheckAndRecoverBus();
            ESP_LOGW(TAG, "No ToF sensors online! Retrying in 3s...");
            vTaskDelay(pdMS_TO_TICKS(3000));
            setup_all_sensors();
            continue;
        }

        /* 5. Đánh giá ngưỡng Vật cản Trước (<10cm), Trái (<10cm), Phải (<10cm) và Vực (>15cm) */
        adas_evaluation_t eval;
        evaluate_adas_thresholds(dist_l0x_1_mm, dist_l0x_2_mm, &eval);

        /* 6. Nếu trạng thái phanh khẩn cấp AEB thay đổi (vừa phát hiện vật cản/vực hoặc vừa an toàn trở lại)
         *    -> Bắn NGAY LẬP TỨC bản tin CAN ưu tiên cao 0x050 (AEB_TRIGGER) không chờ chu kỳ 100ms! */
        if (eval.aeb_state != prev_aeb_state) {
            prev_aeb_state = eval.aeb_state;
            Node3_CAN_SendAEB(eval.aeb_state, eval.aeb_trigger_cm);
            ESP_LOGW(TAG, "[CAN 0x050 EVENT] AEB State=%u | TriggerDist=%u cm | Flags=0x%02X",
                     eval.aeb_state, eval.aeb_trigger_cm, eval.alert_flags);
        }

        int64_t now_us = esp_timer_get_time();

        /* 7. Chu kỳ 100 ms (10 Hz):
         *    - Phát bản tin CAN 0x250 (DISTANCE_OBSTACLE: Trước L5CX, Trái L0X#1, Phải L0X#2, Vực L5CX, Flags)
         *    - Duy trì phát CAN 0x050 (AEB_TRIGGER) nếu đang trong trạng thái phanh khẩn cấp
         *    - Xuất chuỗi TOF_DATA qua UART lên Python Visualizer */
        if (has_pending_data && (now_us - last_tx_100ms_us >= UART_And_CAN250_PERIOD_US)) {
            last_tx_100ms_us = now_us;
            has_pending_data = false;

            can_msg_obstacle_t obs_msg = {
                .front_cm    = eval.front_obstacle_cm,
                .left_cm     = eval.left_l0x_cm,
                .right_cm    = eval.right_l0x_cm,
                .cliff_cm    = eval.cliff_max_cm,
                .alert_flags = eval.alert_flags
            };
            Node3_CAN_SendObstacleData(&obs_msg);

            if (eval.aeb_state != CAN_AEB_RELEASE) {
                Node3_CAN_SendAEB(eval.aeb_state, eval.aeb_trigger_cm);
            }

            /* Xuất UART cho Python Visualizer */
            int pos = snprintf(s_tx_buf, sizeof(s_tx_buf), "TOF_DATA,%ld,%ld",
                               (long)dist_l0x_1_mm, (long)dist_l0x_2_mm);
            for (int i = 0; i < L5CX_NUM_ZONES; i++) {
                pos += snprintf(&s_tx_buf[pos], sizeof(s_tx_buf) - pos, ",%d", (int)s_raw_filtered_mm[i]);
            }
            pos += snprintf(&s_tx_buf[pos], sizeof(s_tx_buf) - pos, "\n");

            fwrite(s_tx_buf, 1, (size_t)pos, stdout);
            fflush(stdout);
        }

        /* 8. Chu kỳ 200 ms (5 Hz): Phát bản tin CAN 0x702 (HEARTBEAT_ADAS) và kiểm tra phục hồi Bus-Off */
        if (now_us - last_hb_200ms_us >= CAN_HEARTBEAT_PERIOD_US) {
            last_hb_200ms_us = now_us;
            uint8_t hb_status = (s_l0x_1_online && s_l0x_2_online && s_l5cx_online)
                                ? NODE_STATUS_OK : NODE_STATUS_PERIPH_ER;
            Node3_CAN_SendHeartbeat(hb_status);
            Node3_CAN_CheckAndRecoverBus();
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, " SMART CAR NODE 3 (ADAS): ESP32-S3 + 2x VL53L0X + VL53L5CX + CAN  ");
    ESP_LOGI(TAG, "==================================================================");

    ESP_ERROR_CHECK(i2cdev_init());

    xTaskCreatePinnedToCore(sensor_reader_task, "sensor_reader_task", 8192, NULL, 5, NULL, 1);
}
