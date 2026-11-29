/* can_codec.c */
#include "can_codec.h"
#include <stddef.h>

void CAN_Pack_ManualControl(uint8_t *buf, const can_msg_manual_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->speed_pct;
    buf[1] = (uint8_t)msg->steer_pct;
    buf[2] = msg->direction;
}

bool CAN_Unpack_ManualControl(const uint8_t *buf, uint8_t dlc, can_msg_manual_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 3U)) { return false; }
    msg->speed_pct = buf[0];
    msg->steer_pct = (int8_t)buf[1];
    msg->direction = buf[2];
    return true;
}

void CAN_Pack_AutoMode(uint8_t *buf, const can_msg_mode_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->mode;
    buf[1] = msg->route_id;
}

bool CAN_Unpack_AutoMode(const uint8_t *buf, uint8_t dlc, can_msg_mode_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 2U)) { return false; }
    msg->mode     = buf[0];
    msg->route_id = buf[1];
    return true;
}

void CAN_Pack_AEB(uint8_t *buf, const can_msg_aeb_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->brake_active;
    buf[1] = msg->min_distance_cm;
}

bool CAN_Unpack_AEB(const uint8_t *buf, uint8_t dlc, can_msg_aeb_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 2U)) { return false; }
    msg->brake_active    = buf[0];
    msg->min_distance_cm = buf[1];
    return true;
}

void CAN_Pack_Obstacle(uint8_t *buf, const can_msg_obstacle_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->front_cm;
    buf[1] = msg->left_cm;
    buf[2] = msg->right_cm;
    buf[3] = msg->cliff_cm;
    buf[4] = msg->alert_flags;
}

bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 3U)) { return false; }
    msg->front_cm    = buf[0];
    msg->left_cm     = buf[1];
    msg->right_cm    = buf[2];
    msg->cliff_cm    = (dlc >= 4U) ? buf[3] : 0U;
    msg->alert_flags = (dlc >= 5U) ? buf[4] : 0U;
    return true;
}

void CAN_Pack_Crash(uint8_t *buf, const can_msg_crash_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    buf[0] = msg->crash_flag;
    buf[1] = msg->peak_accel_01g;
}

bool CAN_Unpack_Crash(const uint8_t *buf, uint8_t dlc, can_msg_crash_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 2U)) { return false; }
    msg->crash_flag     = buf[0];
    msg->peak_accel_01g = buf[1];
    return true;
}

void CAN_Pack_Odometry(uint8_t *buf, const can_msg_odometry_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    uint16_t spd = (uint16_t)msg->avg_speed_cms;
    buf[0] = (uint8_t)((spd >> 8U) & 0xFFU);
    buf[1] = (uint8_t)(spd & 0xFFU);
    buf[2] = (uint8_t)((msg->total_dist_cm >> 8U) & 0xFFU);
    buf[3] = (uint8_t)(msg->total_dist_cm & 0xFFU);
}

bool CAN_Unpack_Odometry(const uint8_t *buf, uint8_t dlc, can_msg_odometry_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 4U)) { return false; }
    uint16_t spd = ((uint16_t)buf[0] << 8U) | (uint16_t)buf[1];
    msg->avg_speed_cms = (int16_t)spd;
    msg->total_dist_cm = ((uint16_t)buf[2] << 8U) | (uint16_t)buf[3];
    return true;
}

void CAN_Pack_Incline(uint8_t *buf, const can_msg_incline_t *msg)
{
    if ((buf == NULL) || (msg == NULL)) { return; }
    uint16_t pitch = (uint16_t)msg->pitch_deg_x10;
    buf[0] = (uint8_t)((pitch >> 8U) & 0xFFU);
    buf[1] = (uint8_t)(pitch & 0xFFU);
}

bool CAN_Unpack_Incline(const uint8_t *buf, uint8_t dlc, can_msg_incline_t *msg)
{
    if ((buf == NULL) || (msg == NULL) || (dlc < 2U)) { return false; }
    uint16_t pitch = ((uint16_t)buf[0] << 8U) | (uint16_t)buf[1];
    msg->pitch_deg_x10 = (int16_t)pitch;
    return true;
}