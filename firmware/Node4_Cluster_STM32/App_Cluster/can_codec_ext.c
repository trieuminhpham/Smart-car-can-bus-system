/**
 * @file    can_codec_ext.c
 * @brief   Xem can_codec_ext.h. Thuan logic, khong phu thuoc HAL.
 */
#include "can_codec_ext.h"
#include <stddef.h>

/* Little-endian theo ICD v2.1 */
static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

/*===========================================================
 * Dong goi
 *===========================================================*/
void ICD_Pack_Crash(uint8_t *buf, uint8_t flag, int8_t peak_x10)
{
    if (buf == NULL) { return; }
    buf[0] = flag;
    buf[1] = (uint8_t)peak_x10;
}

void ICD_Pack_Incline(uint8_t *buf, int16_t pitch_x10)
{
    if (buf == NULL) { return; }
    put_le16(buf, (uint16_t)pitch_x10);
}

void ICD_Pack_Yaw(uint8_t *buf, int16_t yaw_x10)
{
    if (buf == NULL) { return; }
    put_le16(buf, (uint16_t)yaw_x10);
}

void CAN_Pack_Heartbeat(uint8_t *buf, uint8_t status)
{
    if (buf == NULL) { return; }
    buf[0] = status;
}

/*===========================================================
 * Giai ma
 *===========================================================*/
bool ICD_Unpack_Odometry(const uint8_t *buf, uint8_t dlc, can_msg_odometry_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_ODOMETRY_SPEED)) { return false; }
    msg->avg_speed_cms = (int16_t)get_le16(&buf[0]);
    msg->total_dist_cm = get_le16(&buf[2]);
    return true;
}

bool ICD_Unpack_EcuStatus(const uint8_t *buf, uint8_t dlc, can_msg_ecu_status_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_ECU_STATUS)) { return false; }
    msg->mode        = buf[0];
    msg->state       = buf[1];
    msg->stop_reason = buf[2];
    msg->flags       = buf[3];
    msg->token       = buf[4];
    return true;
}

bool ICD_Unpack_Incline(const uint8_t *buf, uint8_t dlc, int16_t *pitch_x10)
{
    if ((buf == NULL) || (pitch_x10 == NULL) || (dlc < CAN_DLC_INCLINE_DATA)) { return false; }
    *pitch_x10 = (int16_t)get_le16(buf);
    return true;
}

bool ICD_Unpack_Yaw(const uint8_t *buf, uint8_t dlc, int16_t *yaw_x10)
{
    if ((buf == NULL) || (yaw_x10 == NULL) || (dlc < CAN_DLC_YAW_DATA)) { return false; }
    *yaw_x10 = (int16_t)get_le16(buf);
    return true;
}

bool CAN_Unpack_CruiseSet(const uint8_t *buf, uint8_t dlc, can_msg_cruise_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_CRUISE_SET)) { return false; }
    msg->target_speed_cms = buf[0];
    msg->enable           = buf[1];
    return true;
}

bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < CAN_DLC_DISTANCE_OBSTACLE)) { return false; }
    msg->front_cm = buf[0];
    msg->left_cm  = buf[1];
    msg->right_cm = buf[2];
    return true;
}

bool CAN_Unpack_Heartbeat(const uint8_t *buf, uint8_t dlc, uint8_t *status)
{
    if ((buf == NULL) || (status == NULL) || (dlc < CAN_DLC_HEARTBEAT)) { return false; }
    *status = buf[0];
    return true;
}

/*===========================================================
 * Tien ich
 *===========================================================*/
bool can_heartbeat_node_index(uint32_t id, uint8_t *node_idx)
{
    if ((node_idx == NULL) || (id < CAN_ID_HEARTBEAT_GW) || (id > CAN_ID_HEARTBEAT_BCM))
    {
        return false;
    }
    *node_idx = (uint8_t)(id - CAN_ID_HEARTBEAT_GW);
    return true;
}

static int32_t round_x10(float v)
{
    float x = v * 10.0f;
    x += (x >= 0.0f) ? 0.5f : -0.5f;
    if (x > 30000.0f)  { return 30000; }
    if (x < -30000.0f) { return -30000; }
    return (int32_t)x;
}

int16_t icd_pitch_x10(float pitch_deg)
{
    int32_t v = round_x10(pitch_deg);
    if (v > ICD_PITCH_X10_MAX)  { v = ICD_PITCH_X10_MAX; }
    if (v < -ICD_PITCH_X10_MAX) { v = -ICD_PITCH_X10_MAX; }
    return (int16_t)v;
}

int16_t icd_yaw_x10(float yaw_deg)
{
    int32_t v = round_x10(yaw_deg);
    if (v > ICD_YAW_X10_MAX) { v = ICD_YAW_X10_MAX; }
    if (v < ICD_YAW_X10_MIN) { v = ICD_YAW_X10_MIN; }
    return (int16_t)v;
}

int8_t icd_crash_peak_x10(uint8_t peak_0p1g)
{
    int32_t v = -(int32_t)peak_0p1g;
    if (v < -128) { v = -128; }
    return (int8_t)v;
}
