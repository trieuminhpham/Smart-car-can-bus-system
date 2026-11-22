/* HAL/hal_motor_l298n.c */
#include "hal_motor_l298n.h"
#include "can_messages.h"
#include "sdk_project_config.h"

#define L298N_IN1_PIN           (0U)    /* PTD0: Motor Trai IN1 */
#define L298N_IN2_PIN           (1U)    /* PTD1: Motor Trai IN2 */
#define L298N_IN3_PIN           (2U)    /* PTD2: Motor Phai IN3 */
#define L298N_IN4_PIN           (3U)    /* PTD3: Motor Phai IN4 */

#define FTM0_CH_LEFT            (0U)    /* PTD15: FTM0_CH0 (ENA)[cite: 2] */
#define FTM0_CH_RIGHT           (1U)    /* PTD16: FTM0_CH1 (ENB)[cite: 2] */
#define SDK_PWM_MAX_DUTY        (0x8000U)

static ftm_state_t s_ftm0State;

static void motor_set_dir(uint8_t dir)
{
    if (dir == DRIVE_DIR_FORWARD)
    {
        PINS_DRV_WritePin(PTD, L298N_IN1_PIN, 1U);
        PINS_DRV_WritePin(PTD, L298N_IN2_PIN, 0U);
        PINS_DRV_WritePin(PTD, L298N_IN3_PIN, 1U);
        PINS_DRV_WritePin(PTD, L298N_IN4_PIN, 0U);
    }
    else if (dir == DRIVE_DIR_REVERSE)
    {
        PINS_DRV_WritePin(PTD, L298N_IN1_PIN, 0U);
        PINS_DRV_WritePin(PTD, L298N_IN2_PIN, 1U);
        PINS_DRV_WritePin(PTD, L298N_IN3_PIN, 0U);
        PINS_DRV_WritePin(PTD, L298N_IN4_PIN, 1U);
    }
    else
    {
        PINS_DRV_ClearPins(PTD, (1UL << L298N_IN1_PIN) | (1UL << L298N_IN2_PIN) |
                                (1UL << L298N_IN3_PIN) | (1UL << L298N_IN4_PIN));
    }
}

static void motor_set_pwm(uint8_t left_pct, uint8_t right_pct)
{
    if (left_pct > 100U)  { left_pct = 100U; }
    if (right_pct > 100U) { right_pct = 100U; }

    uint16_t duty_l = (uint16_t)(((uint32_t)left_pct  * SDK_PWM_MAX_DUTY) / 100U);
    uint16_t duty_r = (uint16_t)(((uint32_t)right_pct * SDK_PWM_MAX_DUTY) / 100U);

    FTM_DRV_UpdatePwmChannel(INST_FLEXTIMER_PWM0, FTM0_CH_LEFT,
                             FTM_PWM_UPDATE_IN_DUTY_CYCLE, duty_l, 0U, true);
    FTM_DRV_UpdatePwmChannel(INST_FLEXTIMER_PWM0, FTM0_CH_RIGHT,
                             FTM_PWM_UPDATE_IN_DUTY_CYCLE, duty_r, 0U, true);
}

void HAL_Motor_Init(void)
{
    motor_set_dir(DRIVE_DIR_STOP);
    FTM_DRV_Init(INST_FLEXTIMER_PWM0, &flexTimer_pwm0_InitConfig, &s_ftm0State);
    FTM_DRV_InitPwm(INST_FLEXTIMER_PWM0, &flexTimer_pwm0_PwmConfig);
    motor_set_pwm(0U, 0U);
}

void HAL_Motor_Stop(void)
{
    motor_set_pwm(0U, 0U);
    motor_set_dir(DRIVE_DIR_STOP);
}

void HAL_Motor_SetDifferential(uint8_t speed_pct, int8_t steer_pct, uint8_t direction)
{
    if ((direction == DRIVE_DIR_STOP) || (speed_pct == 0U))
    {
        HAL_Motor_Stop();
        return;
    }

    if (speed_pct > 100U) { speed_pct = 100U; }
    if (steer_pct < -100) { steer_pct = -100; }
    if (steer_pct > 100)  { steer_pct = 100; }

    int32_t abs_steer = (steer_pct < 0) ? -(int32_t)steer_pct : (int32_t)steer_pct;
    int32_t delta_v   = ((int32_t)speed_pct * abs_steer) / 100;

    int32_t pwm_l = (int32_t)speed_pct;
    int32_t pwm_r = (int32_t)speed_pct;

    if (steer_pct < 0)
    {
        pwm_l -= delta_v;
        pwm_r += delta_v;
    }
    else if (steer_pct > 0)
    {
        pwm_l += delta_v;
        pwm_r -= delta_v;
    }

    if (pwm_l < 0)   { pwm_l = 0; }
    if (pwm_l > 100) { pwm_l = 100; }
    if (pwm_r < 0)   { pwm_r = 0; }
    if (pwm_r > 100) { pwm_r = 100; }

    motor_set_dir(direction);
    motor_set_pwm((uint8_t)pwm_l, (uint8_t)pwm_r);
}