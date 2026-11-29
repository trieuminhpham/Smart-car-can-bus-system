/* can_codec.h */
#ifndef CAN_CODEC_H_
#define CAN_CODEC_H_

#include "can_messages.h"

void CAN_Pack_ManualControl(uint8_t *buf, const can_msg_manual_t *msg);
bool CAN_Unpack_ManualControl(const uint8_t *buf, uint8_t dlc, can_msg_manual_t *msg);

void CAN_Pack_AutoMode(uint8_t *buf, const can_msg_mode_t *msg);
bool CAN_Unpack_AutoMode(const uint8_t *buf, uint8_t dlc, can_msg_mode_t *msg);

void CAN_Pack_AEB(uint8_t *buf, const can_msg_aeb_t *msg);
bool CAN_Unpack_AEB(const uint8_t *buf, uint8_t dlc, can_msg_aeb_t *msg);

void CAN_Pack_Obstacle(uint8_t *buf, const can_msg_obstacle_t *msg);
bool CAN_Unpack_Obstacle(const uint8_t *buf, uint8_t dlc, can_msg_obstacle_t *msg);

void CAN_Pack_Crash(uint8_t *buf, const can_msg_crash_t *msg);
bool CAN_Unpack_Crash(const uint8_t *buf, uint8_t dlc, can_msg_crash_t *msg);

void CAN_Pack_Odometry(uint8_t *buf, const can_msg_odometry_t *msg);
bool CAN_Unpack_Odometry(const uint8_t *buf, uint8_t dlc, can_msg_odometry_t *msg);

void CAN_Pack_Incline(uint8_t *buf, const can_msg_incline_t *msg);
bool CAN_Unpack_Incline(const uint8_t *buf, uint8_t dlc, can_msg_incline_t *msg);

#endif /* CAN_CODEC_H_ */