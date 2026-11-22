/* HAL/hal_motor_l298n.h */
#ifndef HAL_MOTOR_L298N_H_
#define HAL_MOTOR_L298N_H_

#include <stdint.h>

void HAL_Motor_Init(void);
void HAL_Motor_Stop(void);
void HAL_Motor_SetDifferential(uint8_t speed_pct, int8_t steer_pct, uint8_t direction);

#endif /* HAL_MOTOR_L298N_H_ */