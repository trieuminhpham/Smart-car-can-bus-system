/**
 * @file    app_node4.h
 * @brief   Tang ung dung Node 4. main.c chi can goi App_Init() mot lan va App_Loop() trong while(1).
 *          Code o thu muc App/ nam ngoai vung CubeMX sinh code -> khong bi ghi de khi "Generate Code".
 */
#ifndef APP_NODE4_H
#define APP_NODE4_H

#include "main.h"
#include "vehicle_state.h"

typedef struct {
    CAN_HandleTypeDef  *hcan;
    I2C_HandleTypeDef  *hi2c;
    ADC_HandleTypeDef  *hadc;
    IWDG_HandleTypeDef *hiwdg;          /* NULL neu khong dung watchdog */
    void (*i2c_reinit)(void);           /* Thuong la MX_I2C2_Init */
} app_hw_t;

void App_Init(const app_hw_t *hw);
void App_Loop(void);

/** Goi tu ngat EXTI cua chan MPU INT (da duoc goi san trong HAL_GPIO_EXTI_Callback cua app) */
void App_OnImuInterrupt(void);

/** Trang thai xe hien tai (de xem trong debugger / Live Expressions) */
const vehicle_state_t *App_GetState(void);

#endif /* APP_NODE4_H */
