# Node 4 – Cluster / BCM / IMU (STM32F103C8T6)

Firmware cho Node 4 trong hệ thống *Smart Car CAN Bus*, theo **ICD v2.1** (`docs/can_network_architecture_v2_1.html`, chốt ngày 01.12.2026). Node này đảm nhận:

- **IMU** (MPU-6500 trên xe; MPU-6050/9250/9255 cũng dùng được): góc dốc Pitch (`0x300`), góc Yaw (`0x310`), và phát hiện va chạm khi a_x < −2.5 g (`0x020`).
- **Đồng hồ táp-lô LCD** (1602 trên xe; 2004 cũng dùng được): hiển thị mode và trạng thái **thật** của ECU (lấy từ `0x210`), tốc độ có dấu, góc dốc/Yaw, các cảnh báo, và heartbeat 4 node.
- **Heartbeat Monitor**: báo node OFFLINE nếu quá 600 ms không nhận được nhịp tim.
- **Không đo pin**: `0x350` đã ngừng dùng theo ICD v2.1, chân PA0 để dự phòng. Đèn LED và còi không bắt buộc.

Trạng thái:
- Là **project STM32CubeIDE**, sinh từ [Node4_Cluster_STM32.ioc](Node4_Cluster_STM32.ioc) bằng STM32CubeMX 6.18.1.
- **Build bằng Makefile: không cảnh báo** (FLASH 27,2 KB / 64 KB).
- **194/194 unit test đạt** trên PC, gồm các ví dụ mẫu trong ICD v2.1: `B0 FF`, `84 03`, `AA E7`, `E2 FF D2 04`, `00 02 00 03 2A`.
- **Đã chạy trên xe**, gồm MPU-6500, LCD 1602, và CAN với Node 2. Bản theo ICD v2.1 cần nạp và kiểm tra lại trên xe.

---

## 1. Thứ tự byte và `firmware/Common`

- **ICD v2.1 quy định mọi trường nhiều byte là little-endian**, số có dấu dùng bù hai.
- `firmware/Common/can_codec.c` hiện **vẫn là big-endian** và chưa có các bản tin mới. Vì vậy, các bản tin nhiều byte (`0x200`, `0x300`, `0x310`) và `0x210` được Node 4 tự đóng gói và giải mã bằng các hàm `ICD_xxx` trong [App_Cluster/can_codec_ext.c](App_Cluster/can_codec_ext.c).
- Các bản tin chỉ gồm byte đơn (`0x050`, `0x100`, `0x120`) vẫn dùng hàm của Common.
- Khi Thành viên 1 cập nhật Common sang v2.1, thay các hàm `ICD_xxx` bằng hàm tương ứng của Common.

## 2. Bản tin CAN (ICD v2.1)

### Node 4 gửi đi

| ID | DLC | Nội dung | Chu kỳ |
|---|---|---|---|
| `0x020` CRASH_EVENT | 2 | B0 = `0xAA`; B1 = int8 gia tốc dọc **âm** ×10 (−2,5 g → `E7`) | Ngay khi phát hiện, rồi **lặp mỗi 50 ms**. Giữ nguyên cho tới khi **reset Node 4**; không bao giờ tự gửi bản tin "hết va chạm" |
| `0x300` INCLINE_DATA | 2 | int16 LE: Pitch ×10, giới hạn ±900, dương là đầu xe ngẩng. `0x8000` khi IMU lỗi hoặc đang hiệu chỉnh | 50 ms |
| `0x310` YAW_DATA | 2 | int16 LE: Yaw ×10 so với lúc hiệu chỉnh, −1800..1799, dương là quay trái. `0x8000` khi IMU lỗi hoặc đang hiệu chỉnh | 50 ms |
| `0x703` HEARTBEAT_BCM | 1 | `00` khỏe · `01` lỗi IMU · `02` lỗi nội bộ Node 4 (LCD, CAN bus-off) | 200 ms |

### Node 4 nhận

| ID | Dùng để |
|---|---|
| `0x210` ECU_STATUS | Mode và trạng thái thật của ECU (INIT, IDLE, RUN, AEB, FAILSAFE, CRASH), lý do dừng, bit "encoder valid". Quá 300 ms không nhận thì coi như không biết |
| `0x200` ODOMETRY_SPEED | Tốc độ (int16 LE, có dấu) và quãng đường. Chỉ hiển thị khi `0x200` mới hơn 150 ms **và** `0x210` báo encoder valid |
| `0x050` AEB_TRIGGER | Cảnh báo AEB trên LCD; khoảng cách `255` là không hợp lệ |
| `0x100`, `0x120`, `0x130`, `0x250` | Thông tin thêm (xi-nhan, đèn phanh) |
| `0x700`–`0x702` | Heartbeat Monitor; status khác `00` hiển thị là lỗi |

### Bit timing

Node 2 (`PTMCAN_BITRATE_500KBPS_8MHz`) dùng 16 Tq, điểm lấy mẫu 81,25 %, RJW 3 Tq. Xung 36 MHz của STM32 không chia ra 16 Tq được, nên Node 4 dùng 18 Tq: điểm lấy mẫu 83,3 % (gần nhất có thể) và SJW 3 Tq (bằng Node 2). Các giá trị này nằm trong file `.ioc`: Prescaler 4, BS1 14, BS2 3, SJW 3.

### Hiển thị trên LCD 1602 (không đổi trang)

```
MN RUN   25 1234      <- mode (MN/CR/AU), trạng thái ECU, tốc độ cm/s, heartbeat 4 node
P:+12.5 Y:+090        <- góc dốc + Yaw, hoặc cảnh báo
```

- **Heartbeat:** hiện số của node là node đó OK, `.` là offline, `E` là lỗi, `?` là chưa biết. Riêng Node 4 hiện `C` khi IMU đang hiệu chỉnh.
- **Khi chưa có `0x210`:** dòng 1 hiện `-- ----  --`, vì ICD yêu cầu không được suy ra trạng thái từ lệnh mà Node 1 gửi.
- **Cảnh báo, theo thứ tự ưu tiên:** `!! CRASH -2.5g`, `!! AEB      9cm`, lỗi CAN, `ECU FAILSAFE  12` (12 là lý do dừng).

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

Kết quả mong đợi: `Ket qua: 194 dat, 0 loi`.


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
    │   ├── can_codec_ext.c    Đóng gói / giải mã theo ICD v2.1 (little-endian)
    │   ├── mpu6050_imu.c      Driver MPU-6050
    │   ├── imu_filter.c       Bộ lọc Pitch, Yaw, hiệu chỉnh gyro
    │   ├── crash_detect.c     Phát hiện va chạm
    │   ├── lcd2004_dash.c     Driver LCD (PCF8574)
    │   ├── lcd_fb.c           Bộ đệm LCD, chỉ ghi ký tự thay đổi
    │   ├── cluster_display.c  Nội dung LCD 1602 / 2004
    │   ├── bcm_io.c           GPIO đèn/còi (không bắt buộc)
    │   ├── bcm_lights.c       Logic xi-nhan / hazard / phanh / còi
    │   ├── battery.c          ADC → V → % (không dùng từ ICD v2.1)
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

1. **Cập nhật `firmware/Common` sang ICD v2.1** (việc của Thành viên 1): chuyển sang little-endian; thêm `0x030`, `0x210`, `0x310`, `0x141`; bỏ `0x350`. Sau đó Node 4 bỏ các hàm `ICD_xxx` tự viết và dùng hàm của Common.
2. **Mã IMU:** ICD v2.1 vẫn ghi "TBD". Đã xác nhận trên xe là **MPU-6500** (WHO_AM_I = `0x70`).
3. **Loại LCD:** ICD v2.1 vẫn ghi "TBD". Trên xe đang dùng **LCD 1602** (16×2).
4. **Transceiver:** ICD v2.1 ghi cả bus dùng TJA1050, loại cần nguồn **5V**. Chân RXD của TJA1050 ra mức 5V, và chân PB8 của Node 4 chịu được 5V.
5. **Node 1:** phải đọc `0x200`/`0x300` theo little-endian và có dấu (ICD v2.1 đã ghi việc này cho Gateway).
6. **Node 2:** phải xử lý `0x020` (cờ `0xAA`, latch), `0x300`, `0x310`, và giám sát heartbeat `0x703` (quá 500 ms thì dừng an toàn).
7. Node 3 (ESP32) gửi `0x250` dài **5 byte**, trong khi ICD v2.1 ghi DLC = 3. Node 4 chỉ đọc 3 byte đầu nên vẫn tương thích.

## 7. Chưa kiểm chứng

- Chưa chạy trên board thật: bit timing CAN với Node 1/2/3, khởi tạo LCD, hướng trục MPU-6050.
- Ngưỡng −2.5 g và hệ số bộ lọc cần chỉnh lại khi thử trên xe.
