/**
 * @file    node4_config.h
 * @brief   Tham so cau hinh Node 4 (Cluster / BCM / IMU) - chinh tai day, khong sua trong code.
 */
#ifndef NODE4_CONFIG_H
#define NODE4_CONFIG_H

/*===========================================================
 * 1. CAN
 *===========================================================*/
/* 1 = Loopback noi bo (tu test 1 minh khong can node khac, khong can transceiver).
 * 0 = Chay that tren bus. */
#define CFG_CAN_LOOPBACK              0

/* 1 = Gui ban tin DE XUAT 0x310 YAW_DATA (goc Yaw cho Mode 3 Map ao).
 * firmware/Common/can_messages.h chua co ban tin nay -> dinh nghia tam trong can_codec_ext.h,
 * can nhom chot de dua vao Common. */
#define CFG_SEND_YAW_MSG              1

/* Chu ky gui (ms) */
#define CFG_PERIOD_INCLINE_MS         50U     /* 0x300 */
#define CFG_PERIOD_YAW_MS             20U     /* 0x310 (de xuat) */
#define CFG_PERIOD_BATTERY_MS         500U    /* 0x350 */
#define CFG_PERIOD_HEARTBEAT_MS       200U    /* 0x703 */
#define CFG_PERIOD_CRASH_REPEAT_MS    200U    /* Lap lai 0x020 khi dang khoa trang thai va cham */

/*===========================================================
 * 2. IMU MPU-6050
 *===========================================================*/
/* Anh xa truc cam bien -> truc xe (0 = X, 1 = Y, 2 = Z; dau +1 / -1).
 * Mac dinh: X cam bien chi ve DAU XE, Y chi sang TRAI, Z chi LEN TREN.
 * Lap module xoay huong khac thi chi can sua 6 dong nay. */
#define CFG_IMU_FWD_AXIS              0
#define CFG_IMU_FWD_SIGN              (+1)
#define CFG_IMU_LEFT_AXIS             1
#define CFG_IMU_LEFT_SIGN             (+1)
#define CFG_IMU_UP_AXIS               2
#define CFG_IMU_UP_SIGN               (+1)

/* 1 = Dung chan INT cua MPU-6050 (noi vao PB1) bao co du lieu moi.
 * Neu chua noi day INT, code tu dong chuyen sang doc theo chu ky (polling). */
#define CFG_IMU_USE_INT_PIN           1
#define CFG_IMU_SAMPLE_HZ             200U    /* Tan so lay mau MPU (Hz) */

#define CFG_IMU_CAL_SAMPLES           200U    /* So mau hieu chinh bias gyro luc khoi dong (~1 s) */
#define CFG_IMU_CAL_MAX_MS            5000U   /* Qua thoi gian nay ma xe van rung -> bo qua hieu chinh */
#define CFG_IMU_CAL_STILL_DPS         5.0f    /* Nguong coi la dung yen khi hieu chinh */

#define CFG_PITCH_ALPHA               0.98f   /* He so bo loc bu (complementary) cho Pitch */
#define CFG_ACC_TRUST_BAND_G          0.15f   /* |a| lech 1g qua muc nay -> khong tin gia toc ke */
#define CFG_YAW_DEADBAND_DPS          0.5f    /* Bo qua toc do quay nho hon nguong (giam troi Yaw) */

#define CFG_IMU_FAIL_LIMIT            5U      /* So lan doc loi lien tiep truoc khi bao loi IMU */
#define CFG_IMU_RETRY_MS              1000U   /* Thu khoi tao lai IMU moi 1 s khi dang loi */

/*===========================================================
 * 3. PHAT HIEN VA CHAM (CRASH)
 *===========================================================*/
#define CFG_CRASH_THRESHOLD_G         (-2.5f) /* a_x < -2.5 g -> va cham */
#define CFG_CRASH_CONFIRM_SAMPLES     1U      /* So mau lien tiep vuot nguong (200 Hz -> 1 mau = 5 ms) */
/* Chi go trang thai va cham khi 0x120 den SAU moc nay. Node 1 gui lap 0x120 them 2 lan
 * (cach 50 ms) -> ban lap cua lan doi mode ngay truoc va cham khong duoc go nham. */
#define CFG_CRASH_CLEAR_GUARD_MS      1000U

/*===========================================================
 * 4. DO PIN (Cau chia ap 10k / 2.2k vao PA0)
 *===========================================================*/
/* 0 = Xe khong dung pin / khong noi cau chia ap: tat do pin, khong gui 0x350,
 *     khong canh bao pin yeu, LCD khong hien % pin. 1 = bat do pin qua PA0. */
#define CFG_BATT_ENABLE               0

#define CFG_BATT_R_TOP_OHM            10000.0f
#define CFG_BATT_R_BOT_OHM            2200.0f
#define CFG_BATT_VREF_V               3.3f    /* VDDA thuc te (do bang dong ho de chinh xac hon) */
#define CFG_BATT_CAL_GAIN             1.0f    /* He so hieu chinh sai so dien tro */
#define CFG_BATT_CELLS                3U      /* Pin 3S */
#define CFG_BATT_LOW_V                10.5f   /* Duoi muc nay -> canh bao pin yeu (3.5 V/cell) */
#define CFG_BATT_SAMPLE_MS            100U
#define CFG_BATT_ADC_AVG              8U      /* So mau ADC lay trung binh moi lan do */
#define CFG_BATT_EMA_ALPHA            0.2f    /* Loc EMA chong sut ap do motor */

/*===========================================================
 * 5. HEARTBEAT MONITOR
 *===========================================================*/
#define CFG_HB_TIMEOUT_MS             600U    /* Qua 600 ms khong co nhip tim -> OFFLINE */

/*===========================================================
 * 6. BCM (DEN / COI)
 *===========================================================*/
#define CFG_TURN_STEER_THRESHOLD      30      /* |Steer| >= 30 -> bat xi-nhan (Mode Manual) */
#define CFG_TURN_YAWRATE_DPS          25.0f   /* |Yaw rate| >= 25 deg/s -> bat xi-nhan (Mode tu dong) */
#define CFG_BLINK_HALF_PERIOD_MS      350U    /* Xi-nhan / hazard ~1.4 Hz */
#define CFG_MANUAL_CMD_TIMEOUT_MS     300U    /* 0x100 cu hon muc nay thi bo qua */
#define CFG_BRAKE_SPEED_MIN_CMS       2       /* Xe con chay > 2 cm/s ma lenh Stop -> bat den phanh */
#define CFG_LOW_BATT_BEEP_PERIOD_MS   20000U  /* Pin yeu: keu 1 tieng moi 20 s */

/*===========================================================
 * 7. MAN HINH LCD 2004 (I2C qua PCF8574)
 *===========================================================*/
/* Loai LCD: 16 x 2 (LCD 1602 - dang dung tren bo test) hoac 20 x 4 (LCD 2004 - theo tai lieu) */
#define CFG_LCD_COLS                  16U
#define CFG_LCD_ROWS                  2U
/* LCD 1602: 0 = dong 2 co dinh (goc doc + Yaw, de quan sat); vd 2000 = doi trang moi 2 s */
#define CFG_LCD_PAGE_MS               0U

#define CFG_LCD_ADDR_PRIMARY          0x27U
#define CFG_LCD_ADDR_SECONDARY        0x3FU
#define CFG_LCD_RENDER_MS             200U    /* Cap nhat noi dung 5 lan / giay */
#define CFG_LCD_TASK_MS               5U      /* Day ky tu ra LCD moi 5 ms */
#define CFG_LCD_CHARS_PER_TASK        4U      /* Toi da 4 ky tu / lan -> khong chiem bus I2C cua MPU qua lau */
#define CFG_LCD_RETRY_MS              2000U

/*===========================================================
 * 8. PHAN CUNG KHAC (cau hinh trong Node4_Cluster_STM32.ioc, KHONG o day)
 *    Xung 72 MHz, bit timing CAN, chan GPIO, I2C2 100 kHz, ADC, watchdog IWDG ~1 s.
 *    Sua bang STM32CubeMX roi "Generate Code"; code trong cac khoi USER CODE duoc giu lai.
 *===========================================================*/

#endif /* NODE4_CONFIG_H */
