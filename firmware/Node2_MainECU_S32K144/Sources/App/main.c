/* App/main.c */
#include "sdk_project_config.h"
#include "hal_motor_l298n.h"
#include "node2_can_if.h"
#include "test_ptmcan.h"

/* Đặt = 1 để chạy bài test driver độc lập, = 0 để chạy chương trình điều khiển xe */
#define RUN_DRIVER_TEST_ONLY    1

#define FAILSAFE_TIMEOUT_MS     (500U)
#define HEARTBEAT_PERIOD_MS     (200U)

int main(void)
{
    CLOCK_SYS_Init(g_clockManConfigsArr, CLOCK_MANAGER_CONFIG_CNT,
                   g_clockManCallbacksArr, CLOCK_MANAGER_CALLBACK_CNT);
    CLOCK_SYS_UpdateConfiguration(0U, CLOCK_MANAGER_POLICY_AGREEMENT);
    PINS_DRV_Init(NUM_OF_CONFIGURED_PINS0, g_pin_mux_InitConfigArr0);

#if (RUN_DRIVER_TEST_ONLY == 1)
    /* Chạy bộ kiểm thử độc lập cho ptmcan_driver (Loopback, không cần động cơ hay các Node khác) */
    Test_PTMCAN_RunAll();
#else
    HAL_Motor_Init();

    if (!Node2_CAN_Init())
    {
        while (1) { }
    }

    uint32_t last_hb_ms = OSIF_GetMilliseconds();
    can_msg_manual_t cmd;
    uint32_t last_cmd_ms = 0U;

    while (1)
    {
        uint32_t now = OSIF_GetMilliseconds();

        if (Node2_CAN_GetManualCmd(&cmd, &last_cmd_ms))
        {
            HAL_Motor_SetDifferential(cmd.speed_pct, cmd.steer_pct, cmd.direction);
        }

        /* Failsafe: Mat tin hieu tu ESP32 qua 500ms -> Dung xe an toan */
        if ((now - last_cmd_ms) > FAILSAFE_TIMEOUT_MS)
        {
            HAL_Motor_Stop();
        }

        /* Gui Heartbeat 0x701 moi 200ms len Web Gateway */
        if ((now - last_hb_ms) >= HEARTBEAT_PERIOD_MS)
        {
            last_hb_ms = now;
            Node2_CAN_SendHeartbeat(NODE_STATUS_OK);
        }

        Node2_CAN_CheckAndRecoverBus();
        OSIF_TimeDelay(5U);
    }
#endif
}