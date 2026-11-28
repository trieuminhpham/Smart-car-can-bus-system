/**
 * @file    can_codec_ext.c
 * @brief   Xem can_codec_ext.h. Thuan logic, khong phu thuoc HAL.
 */
#include "can_codec_ext.h"
#include <stddef.h>

/* Big-endian giong Common/can_codec.c */
static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8U) & 0xFFU);
    p[1] = (uint8_t)(v & 0xFFU);
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

void CAN_Pack_CruiseSet(uint8_t *buf, const can_msg_cruise_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->target_speed_cms;
    buf[1] = msg->enable;
}

bool CAN_Unpack_CruiseSet(const uint8_t *buf, uint8_t dlc, can_msg_cruise_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_CRUISE_SET)) { return false; }
    msg->target_speed_cms = buf[0];
    msg->enable           = buf[1];
    return true;
}

void CAN_Pack_Obstacle(uint8_t *buf, const can_msg_obstacle_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->front_cm;
    buf[1] = msg->left_cm;
    buf[2] = msg->right_cm;
}

bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_DISTANCE_OBSTACLE)) { return false; }
    msg->front_cm = buf[0];
    msg->left_cm  = buf[1];
    msg->right_cm = buf[2];
    return true;
}

void CAN_Pack_Battery(uint8_t *buf, const can_msg_battery_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->voltage_01v;
    buf[1] = msg->soc_pct;
}

bool CAN_Unpack_Battery(const uint8_t *buf, uint8_t dlc, can_msg_battery_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_BATTERY_STATUS)) { return false; }
    msg->voltage_01v = buf[0];
    msg->soc_pct     = buf[1];
    return true;
}

void CAN_Pack_Heartbeat(uint8_t *buf, uint8_t status)
{
    if (buf == NULL) { return; }
    buf[0] = status;
}

bool CAN_Unpack_Heartbeat(const uint8_t *buf, uint8_t dlc, uint8_t *status)
{
    if ((buf == NULL) || (status == NULL) || (dlc < CAN_DLC_HEARTBEAT)) { return false; }
    *status = buf[0];
    return true;
}

void CAN_Pack_Yaw(uint8_t *buf, const can_msg_yaw_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    put_be16(&buf[0], (uint16_t)msg->yaw_deg_x10);
    put_be16(&buf[2], (uint16_t)msg->yaw_rate_dps_x10);
}

bool CAN_Unpack_Yaw(const uint8_t *buf, uint8_t dlc, can_msg_yaw_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_YAW_DATA)) { return false; }
    msg->yaw_deg_x10      = (int16_t)get_be16(&buf[0]);
    msg->yaw_rate_dps_x10 = (int16_t)get_be16(&buf[2]);
    return true;
}

bool can_heartbeat_node_index(uint32_t id, uint8_t *node_idx)
{
    if ((node_idx == NULL) || (id < CAN_ID_HEARTBEAT_GW) || (id > CAN_ID_HEARTBEAT_BCM))
    {
        return false;
    }
    *node_idx = (uint8_t)(id - CAN_ID_HEARTBEAT_GW);
    return true;
}

int16_t can_float_to_i16_x10(float v)
{
    float x = v * 10.0f;
    x += (x >= 0.0f) ? 0.5f : -0.5f;
    if (x > 32767.0f)  { return 32767; }
    if (x < -32768.0f) { return -32768; }
    return (int16_t)x;
}
