/**
 * @file    app_node4.c
 * @brief   Vong lap chinh Node 4 (super-loop, khong RTOS).
 *
 *  Thu tu uu tien trong moi vong lap:
 *    1. Lay ban tin CAN tu vong dem (ngat da nhan san)
 *    2. Doc IMU khi co du lieu moi -> phat hien va cham -> gui 0x020 NGAY
 *    3. Cac tac vu dinh ky: 0x300 / 0x310 / 0x350 / 0x703, do pin, heartbeat, den/coi
 *    4. LCD (cham nhat, chia nho tung 4 ky tu de khong chiem bus I2C cua MPU)
 */
#include "app_node4.h"
#include "node4_config.h"
#include "can_messages.h"       /* firmware/Common - hop dong du lieu chung ca nhom */
#include "can_codec.h"          /* firmware/Common */
#include "can_codec_ext.h"      /* Bo sung cac ban tin Common chua co */
#include "bxcan_if.h"
#include "dwt_time.h"
#include "bcm_io.h"
#include "i2c_bus.h"
#include "mpu6050_imu.h"
#include "imu_filter.h"
#include "crash_detect.h"
#include "battery.h"
#include "heartbeat_monitor.h"
#include "bcm_lights.h"
#include "lcd2004_dash.h"
#include "cluster_display.h"
#include <string.h>

#define SPLASH_MS               1500U
#define IMU_INT_LOST_MS         50U     /* Khong co ngat INT qua 50 ms -> chuyen sang polling */
#define BCM_PERIOD_MS           10U
#define HB_TICK_PERIOD_MS       50U
#define CAN_STATE_PERIOD_MS     100U
#define RX_FRAMES_PER_LOOP      16U

/*===========================================================
 * Trang thai noi bo
 *===========================================================*/
static app_hw_t        s_hw;
static vehicle_state_t s_vs;
static hb_monitor_t    s_hb;
static imu_filter_t    s_imu;
static crash_detect_t  s_crash;
static battery_t       s_batt;
static bcm_t           s_bcm;
static cluster_lines_t s_lines;

static volatile bool     s_imu_drdy;
static volatile uint32_t s_imu_int_count;
static uint32_t          s_imu_int_seen;
static bool              s_imu_poll_mode;
static uint32_t          s_imu_last_sample_ms;
static uint32_t          s_imu_prev_cycles;
static bool              s_imu_have_prev;
static uint8_t           s_imu_fail_count;

static bool              s_offline_event;
static uint32_t          s_boot_ms;
static bool              s_status_led;
static bool              s_can_started;
static uint32_t          s_crash_ms;          /* Thoi diem phat hien va cham gan nhat */
static uint32_t          t_can_retry;

/* Moc thoi gian cac tac vu dinh ky */
static uint32_t t_incline, t_yaw, t_batt_tx, t_batt_sample, t_hb_tx, t_crash_rep;
static uint32_t t_lcd_render, t_lcd_task, t_lcd_retry, t_bcm, t_hb_tick, t_imu_retry;
static uint32_t t_can_state, t_led;

/*===========================================================
 * Tien ich
 *===========================================================*/
/* Den han chu ky chua? Khong "don" nhieu lan neu bi tre lau. */
static bool due(uint32_t *last, uint32_t period_ms, uint32_t now)
{
    if ((uint32_t)(now - *last) < period_ms) { return false; }
    *last += period_ms;
    if ((uint32_t)(now - *last) >= period_ms) { *last = now; }
    return true;
}

/* Theo Common: 0x00 = OK, 0x01 = loi ngoai vi (IMU hoac LCD khong hoat dong) */
static uint8_t heartbeat_status(void)
{
    return (s_vs.imu_ok && s_vs.lcd_ok) ? (uint8_t)NODE_STATUS_OK : (uint8_t)NODE_STATUS_PERIPH_ER;
}

static void frame_init(can_frame_t *f, uint32_t id, uint8_t dlc)
{
    memset(f, 0, sizeof(*f));
    f->id  = id;
    f->dlc = dlc;
}

/*===========================================================
 * Va cham (CRASH 0x020)
 *===========================================================*/
static void send_crash_frame(uint8_t flag)
{
    can_msg_crash_t m = {
        .crash_flag     = flag,
        .peak_accel_01g = crash_detect_peak_0p1g(&s_crash),
    };
    can_frame_t f;
    frame_init(&f, CAN_ID_CRASH_EVENT, CAN_DLC_CRASH_EVENT);
    CAN_Pack_Crash(f.data, &m);
    (void)bxcan_if_send_urgent(&f);
}

static void on_crash_detected(uint32_t now)
{
    s_vs.crash_latched = true;
    s_vs.crash_peak_g  = s_crash.peak_g;
    send_crash_frame(CAN_CRASH_MAGIC_FLAG);  /* Gui truoc moi viec khac */
    t_crash_rep = now;
    s_crash_ms  = now;
}

static void clear_crash(void)
{
    if (!s_vs.crash_latched) { return; }
    crash_detect_clear(&s_crash);
    s_vs.crash_latched = false;
    s_vs.crash_peak_g  = 0.0f;
    send_crash_frame(CAN_CRASH_CLEAR_FLAG);  /* DE XUAT: bao Node 2 da het trang thai va cham */
}

/*===========================================================
 * IMU
 *===========================================================*/
static void imu_start(uint32_t now)
{
    s_imu_fail_count = 0U;
    s_imu_have_prev  = false;
    s_vs.imu_ok      = mpu6050_init();
    if (s_vs.imu_ok)
    {
        imu_filter_init(&s_imu);
        s_vs.imu_calibrating = true;
        s_imu_poll_mode      = (CFG_IMU_USE_INT_PIN == 0);
        s_imu_last_sample_ms = now;
        s_imu_drdy           = false;
    }
    else
    {
        s_vs.imu_calibrating = false;
    }
}

static void imu_process_sample(uint32_t now)
{
    mpu6050_raw_t raw;
    if (!mpu6050_read(&raw))
    {
        if (++s_imu_fail_count >= CFG_IMU_FAIL_LIMIT)
        {
            s_vs.imu_ok          = false;    /* Ngung gui 0x300/0x310 -> Node 2 tu thay mat du lieu */
            s_vs.imu_calibrating = false;
            t_imu_retry          = now;
        }
        return;
    }
    s_imu_fail_count = 0U;

    /* dt chinh xac tu bo dem chu ky CPU */
    uint32_t c  = dwt_cycles();
    float    dt = 1.0f / (float)CFG_IMU_SAMPLE_HZ;
    if (s_imu_have_prev)
    {
        dt = dwt_cycles_to_s(c - s_imu_prev_cycles);
        if (dt > 0.1f) { dt = 0.1f; }    /* Bi tre bat thuong -> khong tich phan qua da */
    }
    s_imu_prev_cycles = c;
    s_imu_have_prev   = true;

    vec3f_t acc;
    vec3f_t gyro;
    imu_map_axes(raw.acc, raw.gyro, MPU6050_ACCEL_LSB_PER_G, MPU6050_GYRO_LSB_PER_DPS, &acc, &gyro);

    /* Phat hien va cham chay ca trong luc hieu chinh - chi can gia toc ke */
    if (crash_detect_update(&s_crash, acc.fwd))
    {
        on_crash_detected(now);
    }
    if (s_vs.crash_latched)
    {
        s_vs.crash_peak_g = s_crash.peak_g;
    }

    if (s_imu.cal_state == IMU_CAL_RUNNING)
    {
        (void)imu_filter_calibrate(&s_imu, &gyro, (uint32_t)(dt * 1000.0f + 0.5f));
        s_vs.imu_calibrating = (s_imu.cal_state == IMU_CAL_RUNNING);
        return;
    }

    imu_filter_update(&s_imu, &acc, &gyro, dt);
    s_vs.pitch_deg    = s_imu.pitch_deg;
    s_vs.yaw_deg      = s_imu.yaw_deg;
    s_vs.yaw_rate_dps = s_imu.yaw_rate_dps;
}

static void imu_service(uint32_t now)
{
    if (!s_vs.imu_ok)
    {
        if (due(&t_imu_retry, CFG_IMU_RETRY_MS, now))
        {
            i2c_bus_recover();
            imu_start(now);
        }
        return;
    }

    bool take = false;

    if (!s_imu_poll_mode)
    {
        if (s_imu_drdy)
        {
            s_imu_drdy = false;
            take = true;
        }
        else if ((uint32_t)(now - s_imu_last_sample_ms) > IMU_INT_LOST_MS)
        {
            s_imu_poll_mode = true;          /* Chua noi day INT -> tu chuyen sang polling */
            s_imu_int_seen  = s_imu_int_count;
        }
    }
    else
    {
        if ((CFG_IMU_USE_INT_PIN != 0) && (s_imu_int_count != s_imu_int_seen))
        {
            s_imu_poll_mode = false;         /* Ngat INT da hoat dong tro lai */
            s_imu_drdy      = false;
            take            = true;
        }
        else if ((uint32_t)(now - s_imu_last_sample_ms) >= (1000U / CFG_IMU_SAMPLE_HZ))
        {
            take = true;
        }
    }

    if (take)
    {
        s_imu_last_sample_ms = now;
        imu_process_sample(now);
    }
}

void App_OnImuInterrupt(void)
{
    s_imu_drdy = true;
    s_imu_int_count++;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == MPU_INT_Pin)
    {
        App_OnImuInterrupt();
    }
}

/*===========================================================
 * CAN nhan
 *===========================================================*/
static void can_rx_service(uint32_t now)
{
    can_frame_t f;
    for (uint8_t i = 0U; (i < RX_FRAMES_PER_LOOP) && bxcan_if_receive(&f); i++)
    {
        uint8_t evt = vehicle_state_on_frame(&s_vs, &s_hb, &f, now);
        /* Nguoi dung chon lai mode tren Web sau va cham -> mo khoa (DE XUAT).
         * Bo qua 0x120 den qua som: do la ban gui lap cua lan doi mode truoc va cham. */
        if (((evt & VS_EVT_MODE_CMD) != 0U) &&
            ((uint32_t)(now - s_crash_ms) >= CFG_CRASH_CLEAR_GUARD_MS))
        {
            clear_crash();
        }
    }
}

/*===========================================================
 * CAN gui dinh ky
 *===========================================================*/
static void can_tx_service(uint32_t now)
{
    can_frame_t f;
    bool imu_valid = s_vs.imu_ok && !s_vs.imu_calibrating;

    if (due(&t_incline, CFG_PERIOD_INCLINE_MS, now) && imu_valid)
    {
        can_msg_incline_t m = { .pitch_deg_x10 = can_float_to_i16_x10(s_vs.pitch_deg) };
        frame_init(&f, CAN_ID_INCLINE_DATA, CAN_DLC_INCLINE_DATA);
        CAN_Pack_Incline(f.data, &m);               /* Common: big-endian */
        (void)bxcan_if_send(&f);
    }

#if CFG_SEND_YAW_MSG
    if (due(&t_yaw, CFG_PERIOD_YAW_MS, now) && imu_valid)
    {
        can_msg_yaw_t m = {
            .yaw_deg_x10      = can_float_to_i16_x10(s_vs.yaw_deg),
            .yaw_rate_dps_x10 = can_float_to_i16_x10(s_vs.yaw_rate_dps),
        };
        frame_init(&f, CAN_ID_YAW_DATA, CAN_DLC_YAW_DATA);
        CAN_Pack_Yaw(f.data, &m);
        (void)bxcan_if_send(&f);
    }
#endif

    if (due(&t_batt_tx, CFG_PERIOD_BATTERY_MS, now) && s_vs.batt_valid)
    {
        can_msg_battery_t m = {
            .voltage_01v = battery_voltage_x10(s_vs.batt_v),
            .soc_pct     = s_vs.batt_pct,
        };
        frame_init(&f, CAN_ID_BATTERY_STATUS, CAN_DLC_BATTERY_STATUS);
        CAN_Pack_Battery(f.data, &m);
        (void)bxcan_if_send(&f);
    }

    if (due(&t_hb_tx, CFG_PERIOD_HEARTBEAT_MS, now))
    {
        frame_init(&f, CAN_ID_HEARTBEAT_BCM, CAN_DLC_HEARTBEAT);
        CAN_Pack_Heartbeat(f.data, heartbeat_status());
        (void)bxcan_if_send(&f);
    }

    if (s_vs.crash_latched && due(&t_crash_rep, CFG_PERIOD_CRASH_REPEAT_MS, now))
    {
        send_crash_frame(CAN_CRASH_MAGIC_FLAG);
    }

    /* CAN chua bat duoc luc khoi dong (vd transceiver chua co nguon) -> thu lai moi 1 s */
    if (!s_can_started)
    {
        if (due(&t_can_retry, 1000U, now))
        {
            s_can_started = bxcan_if_start(s_hw.hcan);
        }
        s_vs.can_state = VS_CAN_BUS_OFF;
        return;
    }

    if (due(&t_can_state, CAN_STATE_PERIOD_MS, now))
    {
        switch (bxcan_if_get_state())
        {
            case BXCAN_STATE_BUS_OFF: s_vs.can_state = VS_CAN_BUS_OFF; break;
            case BXCAN_STATE_WARNING: s_vs.can_state = VS_CAN_WARNING; break;
            default:                  s_vs.can_state = VS_CAN_OK;      break;
        }
    }
}

/*===========================================================
 * Pin, heartbeat, den/coi, LCD
 *===========================================================*/
static void battery_service(uint32_t now)
{
#if (CFG_BATT_ENABLE == 0)
    (void)now;                              /* Khong dung pin: khong do, khong gui 0x350 */
#else
    if (!due(&t_batt_sample, CFG_BATT_SAMPLE_MS, now)) { return; }

    uint16_t raw = bcm_io_read_batt_adc(s_hw.hadc, (uint8_t)CFG_BATT_ADC_AVG);
    if (raw == 0xFFFFU) { return; }

    battery_update(&s_batt, battery_adc_to_volts(raw));
    s_vs.batt_valid = true;
    s_vs.batt_v     = s_batt.v_filt;
    s_vs.batt_pct   = s_batt.percent;
    s_vs.batt_low   = s_batt.low;
#endif
}

static void heartbeat_service(uint32_t now)
{
    if (!due(&t_hb_tick, HB_TICK_PERIOD_MS, now)) { return; }

    if (hb_monitor_tick(&s_hb, now) != 0U)
    {
        s_offline_event = true;
    }
    for (uint8_t i = 0U; i < HB_NUM_NODES; i++)
    {
        s_vs.hb[i] = hb_monitor_state(&s_hb, i);
    }
}

static void bcm_service(uint32_t now)
{
    if (!due(&t_bcm, BCM_PERIOD_MS, now)) { return; }

    bool manual_fresh = vehicle_state_manual_fresh(&s_vs, now);
    int16_t speed     = vehicle_state_odo_fresh(&s_vs, now) ? s_vs.speed_cms : 0;

    bcm_inputs_t in;
    in.crash              = s_vs.crash_latched;
    in.aeb                = s_vs.aeb_active;
    in.brake_request      = bcm_brake_request(s_vs.mode, manual_fresh, &s_vs.manual, speed);
    in.turn               = bcm_turn_request(s_vs.mode, manual_fresh, s_vs.manual.steer_pct,
                                             (s_vs.imu_ok && !s_vs.imu_calibrating) ? s_vs.yaw_rate_dps : 0.0f);
    in.low_battery        = s_vs.batt_low;
    in.node_offline_event = s_offline_event;
    s_offline_event       = false;

    bcm_outputs_t out;
    bcm_update(&s_bcm, &in, now, &out);
    bcm_io_write(&out);
}

static void lcd_service(uint32_t now)
{
    if (!lcd2004_ok())
    {
        s_vs.lcd_ok = false;
        if (due(&t_lcd_retry, CFG_LCD_RETRY_MS, now))
        {
            s_vs.lcd_ok = lcd2004_init();
        }
        return;
    }
    s_vs.lcd_ok = true;

    if (due(&t_lcd_render, CFG_LCD_RENDER_MS, now) && ((uint32_t)(now - s_boot_ms) >= SPLASH_MS))
    {
#if (CFG_LCD_ROWS >= 4U)
        cluster_display_render(&s_vs, now, s_lines);
#else
        cluster_display_render_1602(&s_vs, now, s_lines);
#endif
        for (uint8_t r = 0U; r < (uint8_t)CFG_LCD_ROWS; r++)
        {
            lcd2004_set_line(r, s_lines[r]);
        }
    }

    /* Nhuong bus I2C cho MPU neu vua co du lieu moi */
    if (due(&t_lcd_task, CFG_LCD_TASK_MS, now) && !s_imu_drdy)
    {
        lcd2004_task((uint8_t)CFG_LCD_CHARS_PER_TASK);
    }
}

static void status_led_service(uint32_t now)
{
    /* 1 Hz = binh thuong; 5 Hz = co loi CAN / IMU */
    uint32_t half = ((s_vs.can_state != VS_CAN_OK) || !s_vs.imu_ok) ? 100U : 500U;
    if (due(&t_led, half, now))
    {
        s_status_led = !s_status_led;
        bcm_io_status_led(s_status_led);
    }
}

/*===========================================================
 * API
 *===========================================================*/
void App_Init(const app_hw_t *hw)
{
    s_hw = *hw;
    dwt_time_init();

    uint32_t now = HAL_GetTick();
    s_boot_ms = now;

    vehicle_state_init(&s_vs);
    hb_monitor_init(&s_hb, CFG_HB_TIMEOUT_MS, now);
    crash_detect_init(&s_crash, CFG_CRASH_THRESHOLD_G, (uint8_t)CFG_CRASH_CONFIRM_SAMPLES);
    battery_init(&s_batt);
    bcm_init(&s_bcm);
    imu_filter_init(&s_imu);

    /* 1. CAN truoc: bat dau nhan ban tin cang som cang tot */
    s_can_started = bxcan_if_start(s_hw.hcan);
    if (!s_can_started)
    {
        s_vs.can_state = VS_CAN_BUS_OFF;      /* Se thu lai moi 1 s trong can_tx_service() */
    }

    /* 2. ADC: hieu chinh noi bo truoc khi do */
    s_vs.batt_enabled = (CFG_BATT_ENABLE != 0);
    if (s_vs.batt_enabled)
    {
        (void)HAL_ADCEx_Calibration_Start(s_hw.hadc);
    }

    /* 3. I2C dung chung + LCD + IMU. Loi LCD / IMU KHONG chan cac chuc nang khac. */
    i2c_bus_init(s_hw.hi2c, s_hw.i2c_reinit);

    s_vs.lcd_ok = lcd2004_init();
    if (s_vs.lcd_ok)
    {
#if (CFG_LCD_ROWS >= 4U)
        cluster_display_splash(s_lines);
#else
        cluster_display_splash_1602(s_lines);
#endif
        for (uint8_t r = 0U; r < (uint8_t)CFG_LCD_ROWS; r++)
        {
            lcd2004_set_line(r, s_lines[r]);
        }
    }

    now = HAL_GetTick();
    imu_start(now);

    t_incline = t_yaw = t_batt_tx = t_batt_sample = t_hb_tx = t_crash_rep = now;
    t_lcd_render = t_lcd_task = t_lcd_retry = t_bcm = t_hb_tick = t_imu_retry = now;
    t_can_state = t_led = t_can_retry = now;
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    can_rx_service(now);
    imu_service(now);
    can_tx_service(now);
    battery_service(now);
    heartbeat_service(now);
    bcm_service(now);
    lcd_service(now);
    status_led_service(now);

    /* Watchdog bat trong Node4_Cluster_STM32.ioc (IWDG ~1 s) */
    if (s_hw.hiwdg != NULL)
    {
        (void)HAL_IWDG_Refresh(s_hw.hiwdg);
    }
}

const vehicle_state_t *App_GetState(void)
{
    return &s_vs;
}
