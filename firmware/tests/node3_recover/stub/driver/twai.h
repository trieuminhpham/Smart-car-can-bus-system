#pragma once
#include <stdint.h>
typedef int esp_err_t;
#define ESP_OK 0
typedef enum { GPIO_NUM_8 = 8, GPIO_NUM_9 = 9, GPIO_NUM_10 = 10, GPIO_NUM_11 = 11 } gpio_num_t;
typedef enum { TWAI_MODE_NORMAL } twai_mode_t;
typedef enum { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING } twai_state_t;
typedef struct { uint32_t flags; struct { uint32_t extd:1, rtr:1, ss:1; }; uint32_t identifier; uint8_t data_length_code; uint8_t data[8]; } twai_message_t;
typedef struct { int mode; int tx, rx; uint32_t tx_queue_len, rx_queue_len; uint32_t alerts_enabled; } twai_general_config_t;
typedef struct { int x; } twai_timing_config_t;
typedef struct { int y; } twai_filter_config_t;
typedef struct { twai_state_t state; uint32_t tx_failed_count; } twai_status_info_t;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, m) twai_general_config_t{ (int)(m), (int)(tx), (int)(rx), 5, 5, 0 }
#define TWAI_TIMING_CONFIG_500KBITS() twai_timing_config_t{ 500 }
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() twai_filter_config_t{ 0 }
#define TWAI_ALERT_RX_QUEUE_FULL 1u
#define TWAI_ALERT_BUS_OFF 2u
esp_err_t twai_driver_install(const twai_general_config_t*, const twai_timing_config_t*, const twai_filter_config_t*);
esp_err_t twai_read_alerts(uint32_t*, uint32_t);
esp_err_t twai_get_status_info(twai_status_info_t*);
esp_err_t twai_initiate_recovery();
esp_err_t twai_start();
esp_err_t twai_transmit(const twai_message_t*, uint32_t);
esp_err_t twai_receive(twai_message_t*, uint32_t);
#define TWAI_ALERT_TX_SUCCESS 4u
#define TWAI_ALERT_TX_FAILED 8u
