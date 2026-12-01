# Node 4 – Cluster / BCM / IMU (STM32F103C8T6)

Firmware cho Node 4 trong hệ thống *Smart Car CAN Bus*. Node này đảm nhận:

- **IMU MPU-6050**: đo góc dốc Pitch (để Node 2 bù ga), góc Yaw (cho Mode 3) và phát hiện va chạm (a_x < −2.5 g).
- **Đồng hồ táp-lô LCD 2004**: hiển thị tốc độ, mode, pin, góc dốc, quãng đường, cảnh báo và heartbeat của 4 node.
- **BCM**: xi-nhan, hazard, đèn phanh, còi.
- **Đo pin** qua cầu chia áp 10k/2.2k.
- **Heartbeat Monitor**: báo node OFFLINE nếu quá 600 ms không nhận được nhịp tim.

Trạng thái:
- Là **project STM32CubeIDE**, sinh từ [Node4_Cluster_STM32.ioc](Node4_Cluster_STM32.ioc) bằng STM32CubeMX 6.18.1.
- **Build bằng STM32CubeIDE 2.2.0: 0 errors, 0 warnings** (bản Debug: 40,4 KB FLASH).
- **Build bằng Makefile: không cảnh báo** (FLASH 28,8 KB / 64 KB, RAM 4,3 KB / 20 KB).
- **165/165 unit test đạt** trên PC.
- **Chưa chạy thử trên board thật.**
- Dùng hợp đồng chung `firmware/Common` (bản trên `main`, commit `70e548a`).

---

## 1. Dùng chung `firmware/Common`

Node 4 dùng trực tiếp `../Common/can_messages.h` (ID, enum, struct) và `../Common/can_codec.c` (đóng gói / giải mã). Makefile đã trỏ include và biên dịch file này, nên **không có bản sao** Common nào trong thư mục Node 4.

- **Thứ tự byte:** theo Common, số 16 bit là **big-endian** (byte cao trước). Áp dụng cho `0x200` Odometry và `0x300` Pitch.
- **Phần Common chưa có** nằm trong [App_Cluster/can_codec_ext.c](App_Cluster/can_codec_ext.c). File này cùng kiểu API `CAN_Pack_xxx / CAN_Unpack_xxx` và cùng big-endian với Common, gồm:
  - `CruiseSet` (0x130), `Obstacle` (0x250), `Battery` (0x350), `Heartbeat` (0x70x);
  - hằng số DLC;
  - phần **đề xuất**: `0x310 YAW_DATA`, cờ `0x00` để gỡ khóa va chạm.

  Khi Common bổ sung hàm nào thì xóa hàm tương ứng ở đây. Nếu quên, lúc link sẽ báo `multiple definition`.

## 2. Bản tin CAN

### Node 4 gửi đi

| ID | Struct (Common) | Chu kỳ | Ai dùng |
|---|---|---|---|
| `0x020` CRASH_EVENT | `can_msg_crash_t`: `crash_flag = 0xAA` (`CAN_CRASH_MAGIC_FLAG`), `peak_accel_01g` | Ngay khi va chạm, lặp lại mỗi 200 ms khi còn khóa | Node 2 cắt motor |
| `0x300` INCLINE_DATA | `can_msg_incline_t`: `pitch_deg_x10` (big-endian) | 50 ms | Node 2 bù dốc Cruise |
| `0x310` YAW_DATA (*đề xuất*) | `can_msg_yaw_t` (trong `can_codec_ext.h`): Yaw × 10, tốc độ quay × 10 | 20 ms | Node 2, Mode 3 |
| `0x350` BATTERY_STATUS | `can_msg_battery_t`: `voltage_01v`, `soc_pct` | 500 ms | Node 1 (Web) |
| `0x703` HEARTBEAT_BCM | `NODE_STATUS_OK` (0x00) / `NODE_STATUS_PERIPH_ER` (0x01, khi IMU hoặc LCD hỏng) | 200 ms | Node 1 |

Khi IMU hỏng hoặc đang hiệu chỉnh, Node 4 **ngừng gửi** `0x300` và `0x310` thay vì gửi giá trị cũ.

### Node 4 nhận

`0x050` AEB • `0x100` lệnh lái tay (xi-nhan, đèn phanh) • `0x120` mode (hiển thị, gỡ khóa va chạm) • `0x130` Cruise • `0x200` tốc độ / quãng đường • `0x250` khoảng cách vật cản • `0x700`–`0x702` heartbeat.

Bộ lọc phần cứng bxCAN chỉ nhận đúng 9 ID trên.

### Bit timing

Node 2 (`PTMCAN_BITRATE_500KBPS_8MHz`) dùng 16 Tq, điểm lấy mẫu 81,25 %, RJW 3 Tq. Xung 36 MHz của STM32 không chia ra 16 Tq được, nên Node 4 dùng 18 Tq: điểm lấy mẫu 83,3 % (gần nhất có thể) và SJW 3 Tq (bằng Node 2). Các giá trị này nằm trong file `.ioc`: Prescaler 4, BS1 14, BS2 3, SJW 3.

---

## 3. Đấu dây

IMU: dùng được **MPU-6050** (GY-521) hoặc **MPU-6500 / MPU-9250 / MPU-9255** (GY-6500, GY-9250). Firmware tự nhận loại chip qua thanh ghi WHO_AM_I, thử cả địa chỉ 0x68 và 0x69. Trên MPU-9250/9255 chỉ dùng gia tốc và gyro, không dùng la bàn. Với module GY-9250: chân **NCS** để trống hoặc nối 3.3V (để chạy I2C), **FSYNC** nối GND hoặc để trống, **EDA/ECL** để trống.


| Chân | Nối tới | Ghi chú |
|---|---|---|
| PB9 / PB8 | SN65HVD230 CTX / CRX | CAN remap 2 |
| PB10 / PB11 | SCL / SDA của LCD và MPU-6050 | I2C2, 100 kHz |
| **PB1** | **INT của MPU-6050** | **Bổ sung**, tài liệu gốc chưa có. Nếu không nối, code tự chuyển sang đọc theo chu kỳ |
| PA0 | Điểm giữa cầu chia áp 10k / 2.2k | Nên thêm tụ 100 nF từ PA0 xuống GND |
| PA1 / PA2 / PA3 | Xi-nhan trái / phải, đèn phanh | Qua transistor hoặc LED kèm điện trở 330 Ω |
| PA4 | Còi 5 V loại active | |
| PC13 | LED trên board | Nháy 1 Hz là bình thường, 5 Hz là có lỗi CAN hoặc IMU |

Lưu ý:
- Chỉ giữ điện trở 120 Ω ở Node 1 và Node 4. Khi tắt nguồn, đo giữa CAN_H và CAN_L phải được khoảng **60 Ω**.
- Module LCD kéo SDA/SCL lên 5 V. Nên gỡ điện trở kéo lên trên module LCD hoặc dùng module chuyển mức để bảo vệ MPU-6050.
- Nối **GND chung** với tất cả các node.
- Giữ xe đứng yên khoảng 1 giây sau khi bật nguồn để hiệu chỉnh gyro.

---

## 4. Build, nạp code và test

### Cách 1: STM32CubeIDE (cách chính của nhóm)

1. Mở `File → Import → General → Existing Projects into Workspace`.
2. Chọn thư mục `firmware/Node4_Cluster_STM32`.
3. **Không tick** *Copy projects into workspace*, vì project trỏ tới `../Common` bằng thư mục liên kết.
4. Build cấu hình **Debug**, rồi nạp và debug bằng ST-Link như project CubeIDE bình thường.

Project đã có sẵn include path `../App_Cluster` và `../../Common`, cùng 2 thư mục nguồn `App_Cluster/` và `Common` (liên kết tới `firmware/Common`).

### Cách 2: dòng lệnh (Makefile, dùng toolchain có sẵn trong CubeIDE)

```powershell
$ide = 'C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
$env:PATH = "$ide\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;$ide\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615\tools\bin;$env:PATH"
make -j8
```

- Makefile bật cảnh báo nghiêm ngặt (`-Werror`) cho `App_Cluster/`. Phải build trong repo, vì Makefile cần thư mục `../Common`.
- Kết quả nằm ở `build/Node4_Cluster.elf` / `.hex` / `.bin`. Nạp bằng STM32CubeProgrammer qua ST-Link.
- Nếu `make` báo `Interrupt/Exception caught (code = 0xc0000005)`: đường dẫn quá dài (Windows giới hạn 260 ký tự). Hãy đặt repo ở đường dẫn ngắn, ví dụ `C:\proj\Smart-car-can-bus-system`.

### Đổi cấu hình phần cứng (.ioc)

STM32CubeIDE 2.x không còn tích hợp CubeMX. Cách đổi cấu hình:

1. Mở `Node4_Cluster_STM32.ioc` bằng **STM32CubeMX** (bản riêng, ví dụ 6.18.1).
2. Sửa chân, xung nhịp, CAN, ... rồi bấm **Generate Code**.
3. Trở lại CubeIDE và `Refresh`.

Khi sinh lại code:
- code trong các khối `/* USER CODE BEGIN ... */` và toàn bộ `App_Cluster/` **được giữ nguyên**;
- include path và thư mục `Common` trong `.cproject` cũng được giữ (mình đã cho CubeMX sinh lại để kiểm tra);
- code ngoài khối USER CODE trong `Core/` **sẽ bị ghi đè**, nên đừng viết ở đó.

**Unit test trên PC.** Cài zig một lần bằng `python -m pip install --user ziglang`, rồi vào thư mục `tests/` và chạy:

```powershell
make CC="python -m ziglang cc"
```

Kết quả mong đợi: `Ket qua: 165 dat, 0 loi`.

**Loại LCD:** chọn bằng `CFG_LCD_COLS` / `CFG_LCD_ROWS` trong `node4_config.h`. Mặc định đang là 16×2 (LCD 1602, đúng với bộ linh kiện đang test). Đặt 20×4 nếu dùng LCD 2004 theo tài liệu thiết kế. Với LCD 1602, dòng 2 tự đổi trang mỗi 2 giây: pin và góc dốc → heartbeat → quãng đường và Yaw. Khi có cảnh báo (va chạm, AEB, lỗi CAN, pin yếu) thì dòng 2 hiện cảnh báo thay cho các trang này.

**Test trên bàn khi chưa có node khác:** đặt `CFG_CAN_LOOPBACK 1` trong [node4_config.h](App_Cluster/node4_config.h). Khi đó CAN tự gửi và tự nhận bên trong chip, không cần transceiver.

---

## 5. Cấu trúc (theo `docs/code_structure.md`)

```
firmware/
├── Common/                    <- dùng chung, Node 4 KHÔNG sửa
└── Node4_Cluster_STM32/
    ├── App_Cluster/           <- toàn bộ code tự viết của Node 4
    │   ├── app_node4.c        Vòng lặp chính, lập lịch các tác vụ
    │   ├── node4_config.h     Tham số
    │   ├── bxcan_if.c         bxCAN: bộ lọc ID, ngắt nhận, gửi ưu tiên 0x020 (Node 3 dùng lại được)
    │   ├── can_codec_ext.c    Bổ sung cho Common/can_codec
    │   ├── mpu6050_imu.c      Driver MPU-6050
    │   ├── imu_filter.c       Bộ lọc Pitch, Yaw, hiệu chỉnh gyro
    │   ├── crash_detect.c     Phát hiện va chạm
    │   ├── lcd2004_dash.c     Driver LCD (PCF8574)
    │   ├── lcd_fb.c           Bộ đệm LCD, chỉ ghi ký tự thay đổi
    │   ├── cluster_display.c  Nội dung 4 dòng LCD
    │   ├── bcm_io.c           GPIO đèn/còi, ADC đo pin
    │   ├── bcm_lights.c       Logic xi-nhan / hazard / phanh / còi
    │   ├── battery.c          ADC → V → %
    │   ├── heartbeat_monitor.c
    │   ├── vehicle_state.c    Tổng hợp trạng thái xe từ CAN
    │   ├── i2c_bus.c          I2C dùng chung + giải phóng bus bị treo
    │   └── dwt_time.c         Bộ đếm chu kỳ CPU
    ├── Node4_Cluster_STM32.ioc  <- cấu hình phần cứng (STM32CubeMX)
    ├── .project / .cproject / .mxproject   <- project STM32CubeIDE
    ├── Core/                  CubeMX sinh: main.c (gọi App_Init / App_Loop trong USER CODE), ngắt, MSP, startup
    ├── Drivers/               HAL STM32F1 v1.8.7 + CMSIS (CubeMX chép)
    ├── tests/                 Unit test chạy trên PC
    └── Makefile, STM32F103C8TX_FLASH.ld
```

Cấu hình trong `.ioc`:
- HSE 8 MHz → 72 MHz (APB1 36 MHz, ADC 12 MHz);
- CAN trên PB8/PB9 (remap 2), Prescaler 4, BS1 14, BS2 3, SJW 3, tự phục hồi Bus-Off, tự gửi lại;
- I2C2 100 kHz;
- ADC1 IN0 lấy mẫu 239,5 chu kỳ;
- PB1 EXTI cạnh lên, có pull-down;
- PA1–PA4 và PC13 là output, có nhãn `LED_TURN_L`, `LED_TURN_R`, `LED_BRAKE`, `BUZZER`, `LED_STATUS`;
- IWDG prescaler 32, reload 1250 (khoảng 1 s);
- SWD; stack 2 KB.

So với bản viết tay trước đây, có 1 khác biệt: **không còn tự chuyển sang thạch anh nội (HSI) khi thạch anh ngoài (HSE) hỏng**, vì `SystemClock_Config()` giờ do CubeMX sinh.

---

## 6. Cần chốt với nhóm

1. **Đưa vào Common:** các hàm trong `can_codec_ext.c` và hằng số DLC. Comment trong Common ghi là có "13 bản tin" nhưng hiện mới làm 6.
2. **`0x310 YAW_DATA`:** Mode 3 cần góc Yaw.
3. **Gỡ khóa va chạm:** Node 4 giữ trạng thái va chạm cho tới khi nhận `0x120`, rồi gửi `0x020` với `crash_flag = 0x00`.
4. **Node 2 (`node2_can_if.c`):**
   - hiện chỉ có mailbox nhận `0x020 / 0x050 / 0x100 / 0x120`, cần thêm `0x300` (bù dốc) và `0x310` (Mode 3);
   - callback nhận đang bỏ qua `0x020`;
   - nên giám sát thêm heartbeat `0x703`.
5. Thêm **chân PB1** (INT của MPU-6050) vào sơ đồ đấu dây chung.
6. Node 3 (cũng là STM32F103, cũng dùng PB8/PB9) có thể lấy luôn `App_Cluster/bxcan_if.c` và phần cấu hình CAN trong `.ioc` này.

## 7. Chưa kiểm chứng

- Chưa chạy trên board thật: bit timing CAN với Node 1/2/3, khởi tạo LCD, hướng trục MPU-6050.
- Ngưỡng −2.5 g và hệ số bộ lọc cần chỉnh lại khi thử trên xe.
