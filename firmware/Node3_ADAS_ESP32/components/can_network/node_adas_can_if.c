/**
 * @file node_adas_can_if.c
 * @brief Cài đặt tầng giao tiếp CAN Bus (TWAI 500 kbps) cho Node 3 ADAS trên ESP32-S3 SuperMini.
 */

#include "node_adas_can_if.h"
#include "driver/twai.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "ADAS_CAN_IF";
static bool s_can_initialized = false;

bool Node3_CAN_Init(gpio_num_t tx_gpio, gpio_num_t rx_gpio)
{
    /* Cấu hình chung: Normal Mode (hoặc NO_ACK nếu test 1 mình), TX Queue = 16, RX Queue = 16 */
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(tx_gpio, rx_gpio, TWAI_MODE_NORMAL);
    g_config.tx_queue_len = 16;
    g_config.rx_queue_len = 16;

    /* Tốc độ chuẩn của hệ thống xe thông minh: 500 kbps (đồng bộ với PTMCAN_BITRATE_500KBPS_8MHz trên S32K144) */
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }

    err = twai_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_start failed: %s", esp_err_to_name(err));
        twai_driver_uninstall();
        return false;
    }

    s_can_initialized = true;
    ESP_LOGI(TAG, "CAN Bus (TWAI) initialized at 500 kbps (TX=GPIO%d, RX=GPIO%d)", tx_gpio, rx_gpio);
    return true;
}

bool Node3_CAN_TransmitFrame(const ptmcan_msgbuff_t *tx_msg)
{
    if (!s_can_initialized || tx_msg == NULL || tx_msg->data_len > 8U) {
        return false;
    }

    twai_message_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.identifier       = tx_msg->msg_id & 0x7FFU; /* Standard 11-bit ID (CAN 2.0A) */
    frame.extd             = 0;
    frame.rtr              = 0;
    frame.data_length_code = tx_msg->data_len;
    memcpy(frame.data, tx_msg->data, tx_msg->data_len);

    /* Non-blocking transmit (timeout 5ms để không bao giờ làm chậm luồng đọc ToF) */
    esp_err_t err = twai_transmit(&frame, pdMS_TO_TICKS(5));
    return (err == ESP_OK);
}

bool Node3_CAN_SendAEB(uint8_t brake_active, uint8_t min_distance_cm)
{
    can_msg_aeb_t aeb_data = {
        .brake_active    = brake_active,
        .min_distance_cm = min_distance_cm
    };

    ptmcan_msgbuff_t tx_buf = {
        .msg_id   = CAN_ID_AEB_TRIGGER, /* 0x050 - Ưu tiên 2 */
        .data_len = 2U
    };
    CAN_Pack_AEB(tx_buf.data, &aeb_data);
    return Node3_CAN_TransmitFrame(&tx_buf);
}

bool Node3_CAN_SendObstacleData(const can_msg_obstacle_t *obs_msg)
{
    if (obs_msg == NULL) {
        return false;
    }

    ptmcan_msgbuff_t tx_buf = {
        .msg_id   = CAN_ID_DISTANCE_OBSTACLE, /* 0x250 - Chu kỳ 100ms */
        .data_len = 5U
    };
    CAN_Pack_Obstacle(tx_buf.data, obs_msg);
    return Node3_CAN_TransmitFrame(&tx_buf);
}

bool Node3_CAN_SendHeartbeat(uint8_t status_code)
{
    ptmcan_msgbuff_t tx_buf = {
        .msg_id   = CAN_ID_HEARTBEAT_ADAS, /* 0x702 - Chu kỳ 200ms */
        .data_len = 1U,
        .data     = { status_code }
    };
    return Node3_CAN_TransmitFrame(&tx_buf);
}

void Node3_CAN_CheckAndRecoverBus(void)
{
    if (!s_can_initialized) {
        return;
    }

    twai_status_info_t status_info;
    if (twai_get_status_info(&status_info) == ESP_OK) {
        if (status_info.state == TWAI_STATE_BUS_OFF) {
            ESP_LOGW(TAG, "CAN Bus-Off detected! Initiating recovery...");
            twai_initiate_recovery();
        } else if (status_info.state == TWAI_STATE_STOPPED) {
            /* Sau khi recovery hoàn tất, trạng thái chuyển về STOPPED -> gọi twai_start() để chạy lại */
            ESP_LOGI(TAG, "CAN Bus recovered! Restarting TWAI controller...");
            twai_start();
        }
    }
}

