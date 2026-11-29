/**
 * @file node_adas_can_if.h
 * @brief Giao diện CAN Bus (TWAI 500 kbps) cho Node 3 ADAS trên ESP32-S3 SuperMini,
 *        đồng bộ kiến trúc API với PTM_CAN_Driver & node2_can_if của nhóm (Smart-car-can-bus-system).
 *
 * Sơ đồ chân CAN / TWAI (theo tài liệu sodonoichan.md Mục 2.C):
 *  - TWAI_TX : GPIO_NUM_10 -> Chân TX (CTX / D) của CAN Transceiver (SN65HVD230 / TJA1050)
 *  - TWAI_RX : GPIO_NUM_11 -> Chân RX (CRX / R) của CAN Transceiver
 *  - Baudrate: 500 kbps, CAN 2.0A Standard 11-bit ID
 */

#ifndef NODE_ADAS_CAN_IF_H_
#define NODE_ADAS_CAN_IF_H_

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "can_messages.h"
#include "can_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Chân GPIO mặc định cho CAN / TWAI trên ESP32-S3 SuperMini (theo sodonoichan.md) */
#define ADAS_CAN_TX_GPIO_DEFAULT        GPIO_NUM_10
#define ADAS_CAN_RX_GPIO_DEFAULT        GPIO_NUM_11

/* Cấu trúc khung bản tin tương thích ptmcan_msgbuff_t của PTM_CAN_Driver */
typedef struct {
    uint32_t msg_id;
    uint8_t  data_len;
    uint8_t  data[8];
} ptmcan_msgbuff_t;

/**
 * @brief Khởi tạo ngoại vi CAN (TWAI) ở tốc độ 500 kbps, 11-bit Standard ID
 * @param tx_gpio Chân GPIO nối tới CTX của Transceiver (mặc định GPIO 10)
 * @param rx_gpio Chân GPIO nối tới CRX của Transceiver (mặc định GPIO 11)
 * @return true nếu khởi tạo thành công
 */
bool Node3_CAN_Init(gpio_num_t tx_gpio, gpio_num_t rx_gpio);

/**
 * @brief Gửi một khung bản tin CAN 2.0A (tương thích PTMCAN_Transmit)
 */
bool Node3_CAN_TransmitFrame(const ptmcan_msgbuff_t *tx_msg);

/**
 * @brief Gửi bản tin khẩn cấp AEB_TRIGGER (CAN ID 0x050 - Ưu tiên 2, DLC = 2)
 *        - brake_active: 0x01 (Phanh do vật cản < 10cm), 0x02 (Phanh do vực > 15cm), 0x00 (Nhả phanh)
 *        - min_distance_cm: Khoảng cách vật cản gần nhất hoặc độ sâu vực (cm)
 */
bool Node3_CAN_SendAEB(uint8_t brake_active, uint8_t min_distance_cm);

/**
 * @brief Gửi bản tin dữ liệu cảm biến DISTANCE_OBSTACLE (CAN ID 0x250 - Chu kỳ 100ms, DLC = 5)
 *        - B0 (front_cm)   : Vật cản trước từ VL53L5CX (2 hàng trên cao nhất R0, R1)
 *        - B1 (left_cm)    : Vật cản trái từ VL53L0X #1 (0x2A)
 *        - B2 (right_cm)   : Vật cản phải từ VL53L0X #2 (0x2B)
 *        - B3 (cliff_cm)   : Khoảng cách mặt đất / vực từ VL53L5CX (hàng dưới cùng R3)
 *        - B4 (alert_flags): Bitmask cảnh báo (bit0: Front<10cm, bit1: Left<10cm, bit2: Right<10cm, bit3: Cliff>15cm)
 */
bool Node3_CAN_SendObstacleData(const can_msg_obstacle_t *obs_msg);

/**
 * @brief Gửi bản tin nhịp tim HEARTBEAT_ADAS (CAN ID 0x702 - Chu kỳ 200ms, DLC = 1)
 *        - status_code: NODE_STATUS_OK (0x00) hoặc NODE_STATUS_PERIPH_ER (0x01)
 */
bool Node3_CAN_SendHeartbeat(uint8_t status_code);

/**
 * @brief Kiểm tra trạng thái Bus-Off và tự động phục hồi (tương thích Node2_CAN_CheckAndRecoverBus)
 */
void Node3_CAN_CheckAndRecoverBus(void);

#ifdef __cplusplus
}
#endif

#endif /* NODE_ADAS_CAN_IF_H_ */

