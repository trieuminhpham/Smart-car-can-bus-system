/**
 * @file    test_main.c
 * @brief   Unit test cho cac module logic cua Node 4 (chay tren PC, khong can board).
 *
 *   cd tests && make && ./run_tests        (can gcc / clang tren may tinh)
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "can_messages.h"
#include "can_codec.h"
#include "can_codec_ext.h"
#include "crash_detect.h"
#include "battery.h"
#include "heartbeat_monitor.h"
#include "imu_filter.h"
#include "lcd_fb.h"
#include "bcm_lights.h"
#include "vehicle_state.h"
#include "cluster_display.h"

static int g_fail;
static int g_pass;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (cond) { g_pass++; }                                                     \
        else { g_fail++; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                       \
    do {                                                                            \
        float _a = (float)(a), _b = (float)(b);                                     \
        if (fabsf(_a - _b) <= (float)(tol)) { g_pass++; }                           \
        else { g_fail++; printf("  FAIL %s:%d  %s = %.4f, mong doi %.4f\n",        \
                                __FILE__, __LINE__, #a, (double)_a, (double)_b); }  \
    } while (0)

#define CHECK_STR(a, b)                                                             \
    do {                                                                            \
        if (strcmp((a), (b)) == 0) { g_pass++; }                                    \
        else { g_fail++; printf("  FAIL %s:%d  \"%s\" != \"%s\"\n",                 \
                                __FILE__, __LINE__, (a), (b)); }                    \
    } while (0)

/*===========================================================*/
static void test_can_codec(void)
{
    printf("[Common/can_codec + can_codec_ext]\n");
    uint8_t b[8];

    /* Pitch -12.3 do: Common dung BIG-ENDIAN -> -123 = 0xFF85 -> FF 85 */
    can_msg_incline_t inc = { .pitch_deg_x10 = -123 };
    memset(b, 0, sizeof(b));
    CAN_Pack_Incline(b, &inc);
    CHECK(b[0] == 0xFFU);
    CHECK(b[1] == 0x85U);
    can_msg_incline_t inc2;
    CHECK(CAN_Unpack_Incline(b, CAN_DLC_INCLINE_DATA, &inc2));
    CHECK(inc2.pitch_deg_x10 == -123);

    can_msg_crash_t cr = { .crash_flag = CAN_CRASH_MAGIC_FLAG, .peak_accel_01g = 34U };
    CAN_Pack_Crash(b, &cr);
    CHECK(b[0] == 0xAAU && b[1] == 34U);

    can_msg_battery_t bt = { .voltage_01v = 118U, .soc_pct = 87U };
    CAN_Pack_Battery(b, &bt);
    CHECK(b[0] == 118U && b[1] == 87U);
    can_msg_battery_t bt2;
    CHECK(CAN_Unpack_Battery(b, 2U, &bt2) && bt2.voltage_01v == 118U && bt2.soc_pct == 87U);
    CHECK(!CAN_Unpack_Battery(b, 1U, &bt2));

    CAN_Pack_Heartbeat(b, NODE_STATUS_PERIPH_ER);
    uint8_t st;
    CHECK(b[0] == 0x01U && CAN_Unpack_Heartbeat(b, 1U, &st) && st == 0x01U);
    CHECK(!CAN_Unpack_Heartbeat(b, 0U, &st));

    /* Yaw (de xuat): big-endian giong Common */
    can_msg_yaw_t yw = { .yaw_deg_x10 = 900, .yaw_rate_dps_x10 = -250 };
    CAN_Pack_Yaw(b, &yw);
    CHECK(b[0] == 0x03U && b[1] == 0x84U && b[2] == 0xFFU && b[3] == 0x06U);
    can_msg_yaw_t yw2;
    CHECK(CAN_Unpack_Yaw(b, CAN_DLC_YAW_DATA, &yw2) && yw2.yaw_deg_x10 == 900 && yw2.yaw_rate_dps_x10 == -250);

    /* Odometry tu Node 2 (dong goi bang Common): 30 cm/s, 1500 cm = 0x05DC */
    can_msg_odometry_t od = { .avg_speed_cms = 30, .total_dist_cm = 1500U };
    CAN_Pack_Odometry(b, &od);
    CHECK(b[0] == 0x00U && b[1] == 30U && b[2] == 0x05U && b[3] == 0xDCU);
    can_msg_odometry_t o;
    CHECK(CAN_Unpack_Odometry(b, 4U, &o) && o.avg_speed_cms == 30 && o.total_dist_cm == 1500U);
    CHECK(!CAN_Unpack_Odometry(b, 3U, &o));                  /* DLC qua ngan */

    /* Lenh lai tay: Steer am (re trai) */
    can_msg_manual_t mc = { .speed_pct = 50U, .steer_pct = -60, .direction = DRIVE_DIR_FORWARD };
    CAN_Pack_ManualControl(b, &mc);
    can_msg_manual_t m;
    CHECK(CAN_Unpack_ManualControl(b, 3U, &m) && m.steer_pct == -60 && m.speed_pct == 50U &&
          m.direction == DRIVE_DIR_FORWARD);

    can_msg_cruise_t cs = { .target_speed_cms = 30U, .enable = 1U };
    CAN_Pack_CruiseSet(b, &cs);
    can_msg_cruise_t cs2;
    CHECK(CAN_Unpack_CruiseSet(b, 2U, &cs2) && cs2.target_speed_cms == 30U && cs2.enable == 1U);

    can_msg_obstacle_t ob = { .front_cm = 12U, .left_cm = 40U, .right_cm = 200U };
    CAN_Pack_Obstacle(b, &ob);
    can_msg_obstacle_t ob2;
    CHECK(CAN_Unpack_Obstacle(b, 3U, &ob2) && ob2.front_cm == 12U && ob2.right_cm == 200U);

    uint8_t idx;
    CHECK(can_heartbeat_node_index(0x701U, &idx) && idx == 1U);
    CHECK(can_heartbeat_node_index(0x703U, &idx) && idx == 3U);
    CHECK(!can_heartbeat_node_index(0x704U, &idx));
    CHECK(!can_heartbeat_node_index(0x6FFU, &idx));

    CHECK(can_float_to_i16_x10(12.34f) == 123);
    CHECK(can_float_to_i16_x10(-12.36f) == -124);
    CHECK(can_float_to_i16_x10(5000.0f) == 32767);
    CHECK(can_float_to_i16_x10(-5000.0f) == -32768);
}

/*===========================================================*/
static void test_crash_detect(void)
{
    printf("[crash_detect]\n");
    crash_detect_t c;
    crash_detect_init(&c, -2.5f, 1U);

    CHECK(!crash_detect_update(&c, -1.0f));     /* Phanh gap binh thuong */
    CHECK(!crash_detect_update(&c, -2.4f));
    CHECK(crash_detect_update(&c, -2.6f));      /* Va cham */
    CHECK(c.latched);
    CHECK(!crash_detect_update(&c, -3.4f));     /* Khong bao lai */
    CHECK_NEAR(c.peak_g, 3.4f, 1e-4f);
    CHECK(crash_detect_peak_0p1g(&c) == 34U);
    CHECK(!crash_detect_update(&c, 0.0f));
    CHECK(c.latched);                           /* Van khoa den khi clear */

    crash_detect_clear(&c);
    CHECK(!c.latched && crash_detect_peak_0p1g(&c) == 0U);

    /* Can 2 mau lien tiep */
    crash_detect_init(&c, -2.5f, 2U);
    CHECK(!crash_detect_update(&c, -3.0f));
    CHECK(!crash_detect_update(&c, -1.0f));     /* Ngat quang -> dem lai */
    CHECK(!crash_detect_update(&c, -3.0f));
    CHECK(crash_detect_update(&c, -3.1f));

    crash_detect_init(&c, -2.5f, 1U);
    (void)crash_detect_update(&c, -40.0f);
    CHECK(crash_detect_peak_0p1g(&c) == 255U);  /* Bao hoa */
}

/*===========================================================*/
static void test_battery(void)
{
    printf("[battery]\n");
    /* 10k / 2.2k, Vref 3.3: ADC max = 3.3 * 12.2 / 2.2 = 18.3 V */
    CHECK_NEAR(battery_adc_to_volts(4095U), 18.3f, 0.01f);
    CHECK_NEAR(battery_adc_to_volts(0U), 0.0f, 0.001f);
    /* 12.6 V -> V_adc = 2.272 V -> ADC ~ 2820 */
    CHECK_NEAR(battery_adc_to_volts(2820U), 12.6f, 0.02f);

    CHECK(battery_percent_from_voltage(12.6f, 3U) == 100U);
    CHECK(battery_percent_from_voltage(13.0f, 3U) == 100U);
    CHECK(battery_percent_from_voltage(11.1f, 3U) == 20U);     /* 3.70 V/cell */
    CHECK(battery_percent_from_voltage(11.4f, 3U) == 40U);     /* 3.80 V/cell */
    CHECK(battery_percent_from_voltage(11.55f, 3U) == 50U);    /* 3.85 V/cell */
    CHECK(battery_percent_from_voltage(9.9f, 3U) == 0U);       /* 3.30 V/cell */
    CHECK(battery_percent_from_voltage(12.3f, 3U) == 90U);     /* 4.10 V/cell */
    CHECK(battery_percent_from_voltage(12.0f, 0U) == 0U);

    CHECK(battery_voltage_x10(11.84f) == 118U);
    CHECK(battery_voltage_x10(30.0f) == 255U);

    battery_t b;
    battery_init(&b);
    battery_update(&b, 12.0f);
    CHECK(b.has_value && !b.low);
    CHECK_NEAR(b.v_filt, 12.0f, 1e-4f);
    for (int i = 0; i < 100; i++) { battery_update(&b, 10.3f); }
    CHECK(b.low);                                /* < 10.5 V */
    for (int i = 0; i < 100; i++) { battery_update(&b, 10.6f); }
    CHECK(b.low);                                /* Tre: phai > 10.7 V moi het */
    for (int i = 0; i < 100; i++) { battery_update(&b, 10.8f); }
    CHECK(!b.low);
}

/*===========================================================*/
static void test_heartbeat(void)
{
    printf("[heartbeat_monitor]\n");
    hb_monitor_t m;
    hb_monitor_init(&m, 600U, 1000U);

    CHECK(hb_monitor_tick(&m, 1500U) == 0U);
    CHECK(hb_monitor_state(&m, 0U) == HB_UNKNOWN);

    /* Node chua tung xuat hien: OFFLINE nhung KHONG bao su kien "vua mat" */
    CHECK(hb_monitor_tick(&m, 1601U) == 0U);
    CHECK(hb_monitor_state(&m, 0U) == HB_OFFLINE);

    hb_monitor_on_rx(&m, 0U, 0x00U, 1700U);
    hb_monitor_on_rx(&m, 1U, 0x00U, 1700U);
    hb_monitor_on_rx(&m, 2U, 0x01U, 1700U);     /* Node 3 bao loi ToF */
    CHECK(hb_monitor_state(&m, 0U) == HB_OK);
    CHECK(hb_monitor_state(&m, 2U) == HB_FAULT);

    hb_monitor_on_rx(&m, 0U, 0x00U, 2000U);
    hb_monitor_on_rx(&m, 2U, 0x00U, 2000U);
    CHECK(hb_monitor_tick(&m, 2300U) == 0U);     /* Node 2: 600 ms dung bang nguong -> chua mat */
    CHECK(hb_monitor_state(&m, 1U) == HB_OK);
    CHECK(hb_monitor_tick(&m, 2301U) == 0x02U);  /* Node 2 vua OFFLINE */
    CHECK(hb_monitor_state(&m, 1U) == HB_OFFLINE);
    CHECK(hb_monitor_tick(&m, 2350U) == 0U);     /* Khong bao lap lai */

    hb_monitor_on_rx(&m, 1U, 0x00U, 2400U);
    CHECK(hb_monitor_state(&m, 1U) == HB_OK);    /* Quay lai */

    /* Tran bo dem ms */
    hb_monitor_init(&m, 600U, 0xFFFFFF00U);
    hb_monitor_on_rx(&m, 0U, 0U, 0xFFFFFF00U);
    CHECK(hb_monitor_tick(&m, 0x00000100U) == 0U);   /* Moi 512 ms */
    CHECK(hb_monitor_state(&m, 0U) == HB_OK);

    hb_monitor_on_rx(&m, 9U, 0U, 0U);            /* Chi so sai -> bo qua, khong ghi lo bo nho */
    CHECK(hb_monitor_state(&m, 9U) == HB_UNKNOWN);
}

/*===========================================================*/
static void test_imu_filter(void)
{
    printf("[imu_filter]\n");

    /* Anh xa mac dinh: X -> FWD, Y -> LEFT, Z -> UP */
    int16_t ra[3] = { 4096, -2048, 4096 };
    int16_t rg[3] = { 655, 0, -131 };
    vec3f_t a;
    vec3f_t g;
    imu_map_axes(ra, rg, 4096.0f, 65.5f, &a, &g);
    CHECK_NEAR(a.fwd, 1.0f, 1e-4f);
    CHECK_NEAR(a.left, -0.5f, 1e-4f);
    CHECK_NEAR(a.up, 1.0f, 1e-4f);
    CHECK_NEAR(g.fwd, 10.0f, 1e-3f);
    CHECK_NEAR(g.up, -2.0f, 1e-3f);

    /* Pitch tu gia toc ke */
    vec3f_t flat = { 0.0f, 0.0f, 1.0f };
    CHECK_NEAR(imu_pitch_from_acc(&flat), 0.0f, 1e-3f);
    vec3f_t up10 = { sinf(10.0f * 0.0174533f), 0.0f, cosf(10.0f * 0.0174533f) };
    CHECK_NEAR(imu_pitch_from_acc(&up10), 10.0f, 0.01f);

    CHECK_NEAR(imu_wrap_deg(190.0f), -170.0f, 1e-3f);
    CHECK_NEAR(imu_wrap_deg(-190.0f), 170.0f, 1e-3f);
    CHECK_NEAR(imu_wrap_deg(180.0f), -180.0f, 1e-3f);

    /* Hieu chinh bias: gyro dung yen lech +1 deg/s tren truc UP */
    imu_filter_t f;
    imu_filter_init(&f);
    vec3f_t g_bias = { 0.2f, -0.3f, 1.0f };
    imu_cal_state_t st = IMU_CAL_RUNNING;
    for (int i = 0; (i < 1000) && (st == IMU_CAL_RUNNING); i++)
    {
        st = imu_filter_calibrate(&f, &g_bias, 5U);
    }
    CHECK(st == IMU_CAL_DONE);
    CHECK_NEAR(f.gyro_bias.up, 1.0f, 1e-4f);
    CHECK_NEAR(f.gyro_bias.left, -0.3f, 1e-4f);

    /* Xe dung yen: Yaw khong troi du bias 1 deg/s */
    for (int i = 0; i < 200; i++) { imu_filter_update(&f, &flat, &g_bias, 0.005f); }
    CHECK_NEAR(f.yaw_deg, 0.0f, 0.01f);
    CHECK_NEAR(f.pitch_deg, 0.0f, 0.01f);

    /* Quay trai 90 deg/s trong 1 s -> Yaw ~ +90 */
    vec3f_t g_turn = { 0.2f, -0.3f, 91.0f };
    for (int i = 0; i < 200; i++) { imu_filter_update(&f, &flat, &g_turn, 0.005f); }
    CHECK_NEAR(f.yaw_deg, 90.0f, 0.1f);
    CHECK_NEAR(f.yaw_rate_dps, 90.0f, 0.01f);

    /* Len doc 10 do: Pitch hoi tu ve 10 nho gia toc ke */
    for (int i = 0; i < 1000; i++) { imu_filter_update(&f, &up10, &g_bias, 0.005f); }
    CHECK_NEAR(f.pitch_deg, 10.0f, 0.1f);

    /* Ngoc dau len = gyro LEFT am -> pitch rate duong */
    vec3f_t g_nose_up = { 0.2f, -0.3f - 20.0f, 1.0f };
    imu_filter_update(&f, &up10, &g_nose_up, 0.005f);
    CHECK_NEAR(f.pitch_rate_dps, 20.0f, 1e-3f);

    /* Xe rung lien tuc khi hieu chinh -> bo qua sau 5 s */
    imu_filter_init(&f);
    vec3f_t g_shake = { 0.0f, 0.0f, 30.0f };
    st = IMU_CAL_RUNNING;
    for (int i = 0; (i < 2000) && (st == IMU_CAL_RUNNING); i++)
    {
        st = imu_filter_calibrate(&f, &g_shake, 5U);
    }
    CHECK(st == IMU_CAL_SKIPPED);
    CHECK_NEAR(f.gyro_bias.up, 0.0f, 1e-6f);
}

/*===========================================================*/
static void test_lcd_fb(void)
{
    printf("[lcd_fb]\n");
    lcd_fb_t fb;
    lcd_run_t r;
    lcd_fb_init(&fb);

    CHECK(!lcd_fb_next_run(&fb, 4U, &r));       /* Moi xoa, khong co gi de ghi */

    lcd_fb_set_line(&fb, 0U, "HELLO");
    CHECK(lcd_fb_next_run(&fb, 4U, &r));
    CHECK(r.row == 0U && r.col == 0U && r.len == 4U && !r.need_cursor);
    lcd_fb_commit_run(&fb, &r);
    CHECK(lcd_fb_next_run(&fb, 4U, &r));
    CHECK(r.row == 0U && r.col == 4U && r.len == 1U && !r.need_cursor);   /* Con tro da o dung cho */
    lcd_fb_commit_run(&fb, &r);
    CHECK(!lcd_fb_next_run(&fb, 4U, &r));

    /* Chi doi 1 ky tu o giua dong 2 -> phai dat con tro */
    lcd_fb_set_line(&fb, 2U, "          X");
    CHECK(lcd_fb_next_run(&fb, 4U, &r));
    CHECK(r.row == 2U && r.col == 10U && r.len == 1U && r.need_cursor);
    lcd_fb_commit_run(&fb, &r);

    /* Ghi o cot cuoi -> con tro khong xac dinh (LCD 2004 nhay dong 0 -> 2) */
    lcd_fb_set_line(&fb, 1U, "                   Z");
    CHECK(lcd_fb_next_run(&fb, 4U, &r));
    CHECK(r.row == 1U && r.col == 19U && r.len == 1U);
    lcd_fb_commit_run(&fb, &r);
    CHECK(fb.cur_row == -1);

    /* Doan co o "sach" o giua: van gom chung, nhung cat o sach cuoi */
    lcd_fb_set_line(&fb, 3U, "A B");
    CHECK(lcd_fb_next_run(&fb, 8U, &r));
    CHECK(r.row == 3U && r.col == 0U && r.len == 3U);

    /* Chuoi dai qua 20 va ky tu khong in duoc */
    lcd_fb_set_line(&fb, 0U, "0123456789ABCDEFGHIJKLMN");
    CHECK(fb.target[0][19] == 'J');
    lcd_fb_set_line(&fb, 0U, "A\tB");
    CHECK(fb.target[0][1] == ' ');

    lcd_fb_invalidate(&fb);
    CHECK(lcd_fb_next_run(&fb, 4U, &r) && r.row == 0U && r.col == 0U && r.need_cursor);

    CHECK(lcd_fb_ddram_addr(0U, 0U) == 0x00U);
    CHECK(lcd_fb_ddram_addr(1U, 3U) == 0x43U);
    CHECK(lcd_fb_ddram_addr(2U, 0U) == 0x14U);
    CHECK(lcd_fb_ddram_addr(3U, 5U) == 0x59U);
}

/*===========================================================*/
static void test_bcm(void)
{
    printf("[bcm_lights]\n");
    bcm_t b;
    bcm_inputs_t in;
    bcm_outputs_t out;
    bcm_init(&b);
    memset(&in, 0, sizeof(in));

    bcm_update(&b, &in, 1000U, &out);
    CHECK(!out.turn_left && !out.turn_right && !out.brake && !out.buzzer);

    /* Xi-nhan trai: sang 350 ms, tat 350 ms */
    in.turn = BCM_TURN_LEFT;
    bcm_update(&b, &in, 2000U, &out);
    CHECK(out.turn_left && !out.turn_right);
    bcm_update(&b, &in, 2349U, &out);
    CHECK(out.turn_left);
    bcm_update(&b, &in, 2350U, &out);
    CHECK(!out.turn_left);
    bcm_update(&b, &in, 2700U, &out);
    CHECK(out.turn_left);

    /* AEB: den phanh + coi 250/250 */
    in.turn = BCM_TURN_NONE;
    in.aeb  = true;
    bcm_update(&b, &in, 3000U, &out);
    CHECK(out.brake && out.buzzer);
    bcm_update(&b, &in, 3260U, &out);
    CHECK(out.brake && !out.buzzer);

    /* CRASH: hazard 2 ben + coi 100/100, uu tien hon AEB */
    in.crash = true;
    bcm_update(&b, &in, 4000U, &out);
    CHECK(out.turn_left && out.turn_right && out.brake && out.buzzer);
    bcm_update(&b, &in, 4150U, &out);
    CHECK(!out.buzzer);
    bcm_update(&b, &in, 4200U, &out);
    CHECK(out.buzzer);

    /* Node offline: 2 tieng chip roi im */
    memset(&in, 0, sizeof(in));
    bcm_update(&b, &in, 5000U, &out);
    in.node_offline_event = true;
    bcm_update(&b, &in, 6000U, &out);
    CHECK(out.buzzer);
    in.node_offline_event = false;
    bcm_update(&b, &in, 6100U, &out);
    CHECK(!out.buzzer);
    bcm_update(&b, &in, 6170U, &out);
    CHECK(out.buzzer);
    bcm_update(&b, &in, 6400U, &out);
    CHECK(!out.buzzer && b.chirp_count == 0U);

    /* Quyet dinh xi-nhan */
    CHECK(bcm_turn_request(DRIVE_MODE_MANUAL, true, -40, 0.0f) == BCM_TURN_LEFT);
    CHECK(bcm_turn_request(DRIVE_MODE_MANUAL, true, 40, 0.0f) == BCM_TURN_RIGHT);
    CHECK(bcm_turn_request(DRIVE_MODE_MANUAL, true, 10, 0.0f) == BCM_TURN_NONE);
    CHECK(bcm_turn_request(DRIVE_MODE_MANUAL, false, -90, 0.0f) == BCM_TURN_NONE);  /* Lenh cu */
    CHECK(bcm_turn_request(DRIVE_MODE_AUTO_MAP, false, 0, 60.0f) == BCM_TURN_LEFT);
    CHECK(bcm_turn_request(DRIVE_MODE_AUTO_MAP, false, 0, -60.0f) == BCM_TURN_RIGHT);

    /* Den phanh khi ra lenh dung ma xe van chay */
    can_msg_manual_t stop = { .speed_pct = 0U,  .steer_pct = 0, .direction = DRIVE_DIR_STOP };
    can_msg_manual_t go   = { .speed_pct = 50U, .steer_pct = 0, .direction = DRIVE_DIR_FORWARD };
    CHECK(bcm_brake_request(DRIVE_MODE_MANUAL, true, &stop, 20));
    CHECK(!bcm_brake_request(DRIVE_MODE_MANUAL, true, &stop, 0));
    CHECK(!bcm_brake_request(DRIVE_MODE_MANUAL, true, &go, 20));
    CHECK(bcm_brake_request(DRIVE_MODE_MANUAL, true, &stop, -20));
    CHECK(!bcm_brake_request(DRIVE_MODE_CRUISE, true, &stop, 20));
}

/*===========================================================*/
static void test_vehicle_state_and_display(void)
{
    printf("[vehicle_state + cluster_display]\n");
    vehicle_state_t vs;
    hb_monitor_t hb;
    vehicle_state_init(&vs);
    hb_monitor_init(&hb, 600U, 0U);

    can_frame_t aeb = { .id = 0x050U, .dlc = 2U, .data = { 0x01U, 12U } };
    CHECK(vehicle_state_on_frame(&vs, &hb, &aeb, 100U) == VS_EVT_AEB_CHANGED);
    CHECK(vs.aeb_active && vs.aeb_distance_cm == 12U);
    CHECK(vehicle_state_on_frame(&vs, &hb, &aeb, 110U) == VS_EVT_NONE);   /* Khong doi */

    can_frame_t mode = { .id = 0x120U, .dlc = 2U, .data = { 2U, 1U } };
    CHECK(vehicle_state_on_frame(&vs, &hb, &mode, 120U) == VS_EVT_MODE_CMD);
    CHECK(vs.mode == DRIVE_MODE_AUTO_MAP && vs.route_id == 1U);

    can_frame_t hbf = { .id = 0x702U, .dlc = 1U, .data = { 0x00U } };
    CHECK(vehicle_state_on_frame(&vs, &hb, &hbf, 130U) == VS_EVT_HEARTBEAT);
    CHECK(vs.hb[2] == HB_OK);

    can_frame_t unknown = { .id = 0x555U, .dlc = 1U, .data = { 0 } };
    CHECK(vehicle_state_on_frame(&vs, &hb, &unknown, 140U) == VS_EVT_UNHANDLED);

    /* Big-endian: 25 cm/s = 00 19, 150 cm = 00 96 */
    can_frame_t od = { .id = 0x200U, .dlc = 4U, .data = { 0x00U, 25U, 0x00U, 150U } };
    (void)vehicle_state_on_frame(&vs, &hb, &od, 1000U);
    CHECK(vs.speed_cms == 25 && vs.odo_cm == 150U);
    CHECK(vehicle_state_odo_fresh(&vs, 1400U));
    CHECK(!vehicle_state_odo_fresh(&vs, 1600U));

    /* --- Hien thi --- */
    vehicle_state_init(&vs);
    vs.mode = DRIVE_MODE_MANUAL;
    vs.odo_valid = true; vs.odo_rx_ms = 1000U; vs.speed_cms = 25; vs.odo_cm = 150U;
    vs.batt_valid = true; vs.batt_v = 11.84f; vs.batt_pct = 87U;
    vs.imu_ok = true; vs.pitch_deg = 12.46f; vs.yaw_deg = 90.2f;
    vs.hb[0] = HB_OK; vs.hb[1] = HB_OK; vs.hb[2] = HB_OFFLINE;

    cluster_lines_t L;
    cluster_display_render(&vs, 1100U, L);
    CHECK_STR(L[0], "MANUAL  V:  25cm/s");
    CHECK_STR(L[1], "B:11.8V  87% P:+12.5");
    CHECK_STR(L[2], "ODO:  150cm Y:+090");
    CHECK_STR(L[3], "1:OK 2:OK 3:OF 4:OK");

    vs.aeb_active = true; vs.aeb_distance_cm = 9U;
    cluster_display_render(&vs, 1100U, L);
    CHECK_STR(L[2], "!! AEB ACTIVE   9cm");

    vs.crash_latched = true; vs.crash_peak_g = 3.42f;
    cluster_display_render(&vs, 1100U, L);
    CHECK_STR(L[2], "!!CRASH IMPACT 3.4g");

    vs.crash_latched = false; vs.aeb_active = false;
    vs.mode = DRIVE_MODE_CRUISE; vs.cruise_known = true; vs.cruise_enabled = true; vs.cruise_speed_cms = 30U;
    vs.pitch_deg = -3.2f;
    vs.imu_ok = false;
    cluster_display_render(&vs, 5000U, L);                  /* Odometry cu -> "--" */
    CHECK_STR(L[0], "CRU>30  V:  --cm/s");
    CHECK_STR(L[1], "B:11.8V  87% P: ERR ");
    CHECK_STR(L[3], "1:OK 2:OK 3:OF 4:ER");

    vs.imu_ok = true;
    cluster_display_render(&vs, 5000U, L);
    CHECK_STR(L[1], "B:11.8V  87% P:- 3.2");

    for (int r = 0; r < 4; r++)
    {
        CHECK(strlen(L[r]) <= 20U);
    }
}

/*===========================================================*/
static void test_lcd1602(void)
{
    cluster_display_set_page_ms(2000U);          /* Cac kiem tra doi trang ben duoi */
    printf("[LCD 1602 16x2]\n");

    /* Bo dem 16 x 2: cat chuoi o cot 16, bo qua dong 2..3 */
    lcd_fb_t fb;
    lcd_run_t r;
    lcd_fb_init_size(&fb, 16U, 2U);
    lcd_fb_set_line(&fb, 0U, "0123456789ABCDEFGHIJ");
    CHECK(fb.target[0][15] == 'F');
    CHECK(fb.target[0][16] == ' ');                  /* Ngoai vung 16 cot: khong ghi */
    lcd_fb_set_line(&fb, 2U, "KHONG HIEN");
    CHECK(fb.target[2][0] == ' ');
    int runs = 0;
    while (lcd_fb_next_run(&fb, 8U, &r))
    {
        CHECK(r.row < 2U && (r.col + r.len) <= 16U);
        lcd_fb_commit_run(&fb, &r);
        runs++;
    }
    CHECK(runs == 2);                                /* 16 ky tu / 8 moi lan */

    vehicle_state_t vs;
    vehicle_state_init(&vs);
    vs.odo_valid = true; vs.odo_rx_ms = 1000U; vs.speed_cms = 25; vs.odo_cm = 150U;
    vs.batt_valid = true; vs.batt_v = 11.84f; vs.batt_pct = 87U;
    vs.imu_ok = true; vs.pitch_deg = 12.46f; vs.yaw_deg = 90.2f;
    vs.hb[0] = HB_OK; vs.hb[1] = HB_OK; vs.hb[2] = HB_OFFLINE;

    cluster_lines_t L;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[0], "MAN  25cm/s  87%");
    CHECK_STR(L[1], "B:11.8V P:+12.5");
    cluster_display_render_1602(&vs, 2100U, L);
    CHECK_STR(L[1], "1OK 2OK 3OF 4OK");
    cluster_display_render_1602(&vs, 4100U, L);
    CHECK_STR(L[0], "MAN  --cm/s  87%");               /* Odometry da cu */
    CHECK_STR(L[1], "ODO:  --- Y:+090");

    vs.can_state = VS_CAN_WARNING;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[1], "CAN ERR: NO ACK?");
    vs.aeb_active = true; vs.aeb_distance_cm = 9U;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[1], "!! AEB      9cm");
    vs.crash_latched = true; vs.crash_peak_g = 3.42f;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[1], "!! CRASH  3.4g");

    vs.mode = DRIVE_MODE_AUTO_MAP; vs.route_id = 1U; vs.batt_valid = false;
    vs.imu_ok = false; vs.crash_latched = false; vs.aeb_active = false; vs.can_state = VS_CAN_OK;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[0], "MP1  25cm/s  --%");
    CHECK_STR(L[1], "B:--.-V P:ERR");
    for (int i = 0; i < 2; i++) { CHECK(strlen(L[i]) <= 16U); }

    /* Xe khong dung pin (CFG_BATT_ENABLE = 0) */
    vs.mode = DRIVE_MODE_MANUAL; vs.imu_ok = true; vs.batt_enabled = false; vs.batt_valid = false;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[0], "MAN  25cm/s");
    CHECK_STR(L[1], "Goc doc P:+12.5");
    cluster_display_render(&vs, 1100U, L);
    CHECK_STR(L[1], "Goc doc P:+12.5");

    /* Dong 2 co dinh (CFG_LCD_PAGE_MS = 0), khong dung pin */
    cluster_display_set_page_ms(0U);
    vs.hb[0] = HB_OFFLINE; vs.hb[1] = HB_OK; vs.hb[2] = HB_OFFLINE;
    vs.pitch_deg = -3.24f; vs.yaw_deg = -45.4f;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[0], "MAN  25cm/s .2.4");
    CHECK_STR(L[1], "P:- 3.2 Y:-045");
    cluster_display_render_1602(&vs, 3100U, L);                /* Khong doi theo thoi gian */
    CHECK_STR(L[1], "P:- 3.2 Y:-045");
    vs.imu_calibrating = true; vs.hb[2] = HB_FAULT; vs.hb[0] = HB_UNKNOWN;
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[0], "MAN  25cm/s ?2EC");
    CHECK_STR(L[1], "P:CAL Y:---");
    vs.imu_calibrating = false;
    vs.can_state = VS_CAN_WARNING;                              /* Canh bao van uu tien */
    cluster_display_render_1602(&vs, 1100U, L);
    CHECK_STR(L[1], "CAN ERR: NO ACK?");
    vs.can_state = VS_CAN_OK;
    cluster_display_set_page_ms(2000U);

    cluster_display_splash_1602(L);
    CHECK(strlen(L[0]) <= 16U && strlen(L[1]) <= 16U);
}

/*===========================================================*/
int main(void)
{
    test_can_codec();
    test_crash_detect();
    test_battery();
    test_heartbeat();
    test_imu_filter();
    test_lcd_fb();
    test_bcm();
    test_vehicle_state_and_display();
    test_lcd1602();

    printf("\nKet qua: %d dat, %d loi\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
