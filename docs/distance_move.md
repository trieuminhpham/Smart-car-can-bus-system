# Đi theo quãng đường bằng encoder (nhập cm trên web)

Người dùng nhập ví dụ **10 cm** trên web Gateway, bấm **Tiến** hoặc **Lùi**. Node 2 (S32K144) tự chạy vòng kín bằng 2 encoder LM393 và dừng khi đủ quãng đường, rồi báo lại quãng đường đo được.

> **Cần trưởng nhóm review:** chức năng thêm 2 CAN ID mới (`0x150`, `0x151`). Theo ICD v2.1, mọi thay đổi giao thức phải qua thành viên 1. Không đổi byte, ID hay chu kỳ của 17 frame cũ.

## 1. Cách hoạt động

- Chạy **bên trong Manual (mode 0)**, không thêm mode mới, nên `0x120`, `0x210` và Node 4 không phải sửa.
- Chỉ nhận lệnh khi: đã ARM, encoder hợp lệ, không có lệnh lái tay khác 0, và xe đã đứng yên ≥ 150 ms.
- Mỗi tick 5 ms, ECU tính quãng đường trung bình 2 bánh rồi đặt PWM:
  - Khởi hành: tăng mềm từ PWM min lên PWM max trong 300 ms.
  - Còn ≤ 6 cm: giảm dần về PWM min.
  - Giữ thẳng: bánh nào đi trước thì bớt `6 %PWM/cm` lệch.
  - Còn ≤ *bù trớn*: cắt PWM, chờ 2 bánh hết xung 200 ms, báo **Xong** kèm quãng đường thực đo.
- An toàn giữ nguyên như Manual:
  - AEB trước, mất heartbeat/ToF, STOP, mất quyền web: xe dừng, lệnh quãng đường bị hủy.
  - Mất xung encoder > 500 ms khi đang cấp PWM: FAILSAFE `WHY_SENSOR`.
  - Chạm cần lái trong lúc chạy: hủy lệnh quãng đường, Manual tiếp quản. Đảo chiều vẫn bị khóa.
  - Kiểm tra vật cản hai bên khi rẽ được bỏ qua cho lệnh này, vì xe đi thẳng; chênh PWM nhỏ để giữ thẳng không tính là rẽ.
- Không có ToF phía sau: lệnh **Lùi** chỉ dùng khi có người giám sát, giống quy định chạy lùi trong ICD.

## 2. Frame mới

Little-endian, Standard ID, 500 kbps.

### 0x150 DISTANCE_CMD · Node 1 → Node 2 · DLC 8 · theo sự kiện

| Byte | Ý nghĩa | Miền hợp lệ |
|---|---|---|
| B0 | seq, Gateway tăng mỗi lệnh | 0–255 |
| B1–B2 | quãng đường, mm (u16); với quay tại chỗ là cung mỗi bánh | `0` = hủy, hoặc 10–5000 |
| B3 | chiều | 1 tiến, 2 lùi, 3 quay trái tại chỗ, 4 quay phải tại chỗ (0 khi hủy) |
| B4 | PWM tối đa % | 1–100 (0 khi hủy) |
| B5 | PWM tối thiểu % | 0–B4 |
| B6 | bù trớn, mm (cắt PWM sớm) | 0–100 |
| B7 | dự phòng | 0 |

Gateway gửi lặp tối đa 5 lần, mỗi lần cách 50 ms, đến khi `0x151` báo đúng seq. ECU bỏ qua bản lặp giống hệt từng byte. Mỗi phiên STOP mới, ECU quên lệnh cũ.

### 0x151 DISTANCE_STATUS · Node 2 → Node 1 · DLC 7

Gửi khi đổi trạng thái, mỗi 50 ms khi đang chạy, mỗi 200 ms lúc rảnh.

| Byte | Ý nghĩa |
|---|---|
| B0 | seq của lệnh vừa xử lý |
| B1 | trạng thái: 0 chưa có · 1 đang chạy · 2 đang dừng · 3 xong · 4 không chạy / đã dừng |
| B2 | mã lý do: 0 OK · 1 chưa ARM · 2 encoder không có xung · 3 xe chưa đứng yên · 4 đang lái tay · 5 STOP/AEB/lỗi an toàn · 6 đã hủy · 7 quá thời gian · 8 có lệnh mới khi đang chạy · 9 không ở Manual |
| B3–B4 | quãng đường đã đi theo encoder, mm (i16, dương = theo chiều lệnh) |
| B5–B6 | đích, mm (u16) |

Mailbox trên Node 2: MB 11 nhận `0x150`, MB 18 gửi `0x151` (`can_port.c`). Node 4 lọc theo danh sách ID nên không bị ảnh hưởng.

## 3. File thay đổi

| File | Nội dung |
|---|---|
| `Common/encoder_profile.h` | Chân LM393, đường kính bánh, số khe, lọc nhiễu. **Sửa theo xe thật.** |
| `Node2/.../HAL/vehicle_encoder.c` | Driver hỗ trợ encoder 1 kênh (chiều theo lệnh motor), đếm cả 2 sườn, chống nhiễu bằng lọc số của PORT và kiểm tra mức chân, tự cấu hình chân. Vẫn hỗ trợ encoder A/B. |
| `Node2/.../HAL/wheel_input.h/.c` | Bật encoder mặc định (tắt bằng symbol `SMARTCAR_NO_ENCODERS`). Encoder không còn phụ thuộc PID Cruise/Auto. |
| `Node2/.../App/distance.h/.c` | **Mới:** bộ điều khiển quãng đường, tham số tinh chỉnh ở đầu `distance.h`. |
| `Node2/.../App/ecu.c/.h`, `main.c` | Nhận `0x150`, chạy lệnh trong Manual, gửi `0x151`. |
| `Node2/.../Services/can_port.c` | Thêm MB 11 (RX `0x150`), MB 18 (TX `0x151`). |
| `Common/wire21.h`, `can_messages.h` | DLC và kiểm tra miền của 2 frame mới. |
| `Node1_Gateway_3N.ino` | Tab "Đi theo quãng đường" trên web (cạnh tab Lộ trình 10×10), API `/api/distance` và `/api/distance/cancel`, gửi `0x150`, hiển thị `0x151`. |
| `tests/distance_sim/` | Mô phỏng Node 2 trên máy tính, 15 kịch bản. |

**S32DS:** thêm `distance.c` vào project nếu project không tự lấy mọi file trong `Sources/App`. Chép `firmware/Common/*` vào thư mục `Sources/Common` của project như các file Common khác.

## 4. Nối dây và cấu hình encoder

1. Nối chân DO của 2 module LM393: **PTA0** (trái) và **PTA6** (phải), giống nhánh `node2/hal-motor-encoder`. Nếu dùng chân khác, sửa `profile[]` trong `encoder_profile.h`.
2. Cấp nguồn LM393 cùng mức với VDD của S32K144, và nối GND chung.
3. Đếm số khe đĩa (`ENCODER_SLOTS`, mặc định 20). Đo đường kính bánh (`WHEEL_DIAMETER_CM`, mặc định 6,5).
4. Nạp lại. Trên web, dòng **Encoder / vận tốc** phải hiện số cm/s khi đẩy xe bằng tay hoặc chạy Manual, không hiện "Encoder chưa hợp lệ".

## 5. Hiệu chỉnh cho đúng (làm trên web, không cần nạp lại)

1. **PWM tối thiểu:** chạy Manual, tìm mức ga nhỏ nhất mà cả 2 bánh còn quay trên mặt sàn thật. Đặt bằng hoặc cao hơn mức đó vài %. Nếu đặt quá thấp, xe sẽ đứng trước đích và báo "Encoder không có xung".
2. **Hệ số encoder:** chạy 50 cm, đo bằng thước, nhập số đo vào ô "Đo thực tế" rồi bấm **Tính hệ số**. Hệ số này sửa sai số do đường kính bánh hoặc số khe, và được lưu trong trình duyệt.
3. **Bù trớn:** sau mỗi lần "Xong", web gợi ý giá trị mới nếu xe vượt hoặc thiếu ≥ 0,3 cm.
4. Chạy lại 10 cm vài lần để kiểm tra. Độ phân giải của encoder 20 khe, đếm 2 sườn, bánh 65 mm là khoảng 0,51 cm/xung, nên sai số thực tế cỡ ±0,5 cm.

## 6. Kết quả mô phỏng

Lệnh chạy: `sh firmware/tests/distance_sim/run.sh`

Chương trình biên dịch `main.c`, `ecu.c`, `distance.c`, `wheel_input.c`, `vehicle_encoder.c` thật, kết hợp thanh ghi giả và mô hình xe: motor có vùng chết 22 %, quán tính, **bánh phải yếu hơn 10 %**, encoder 0,51 cm/xung.

| Kịch bản | Kết quả |
|---|---|
| Tiến 10 cm (PWM 35–50 %) | thực 10,11 cm |
| Lùi 30 cm (PWM 35–70 %) | thực 29,71 cm |
| Tiến 100 cm (PWM 100 %) | thực 100,37 cm, 2 bánh lệch 0,58 cm |
| Tiến 10,5 cm | thực 10,83 cm |
| STOP / chạm cần lái / Hủy / AEB giữa chừng | dừng đúng mã lý do |
| Rút dây encoder phải | FAILSAFE `WHY_SENSOR`, PWM 0 |
| Chưa ARM / xe còn trôi / Gateway gửi lặp lệnh | từ chối đúng, không chạy 2 lần |
| Tiến 20 rồi lùi 20 | về cách gốc 0,25 cm, không lỗi đảo chiều |
| Manual cũ | vẫn chạy như trước |

Đây là mô phỏng. Thông số motor thật cần đo và chỉnh trên xe theo mục 5.

## 7. Lộ trình 10×10 theo encoder (tab Lộ trình)

Thay cho bản chạy theo thời gian. Trang web lập kế hoạch từ các ô đã chọn, rồi gửi lần lượt từng bước bằng `0x150`, chờ `0x151` báo **Xong** mới gửi bước sau (nghỉ 0,4 s giữa các bước):

| Bước | Lệnh 0x150 |
|---|---|
| Đi thẳng n ô | chiều 1, quãng đường = n × **Cạnh mỗi ô** |
| Rẽ trái / phải 90° | chiều 3 / 4 (quay tại chỗ), cung mỗi bánh = π × **Khoảng cách 2 bánh** × 90 / 360 × **Hệ số quay** |
| Quay đầu | chiều 4, góc 180° |

- Quay tại chỗ: bánh trái và phải quay ngược chiều, ECU giữ 2 cung bằng nhau như khi đi thẳng. Lúc quay vẫn kiểm tra vật cản 2 bên (ToF trái/phải < 15 cm → AEB).
- Rẽ thiếu góc (bánh trượt) → tăng **Hệ số quay**; rẽ quá → giảm. PWM tối thiểu, bù trớn, hệ số encoder lấy từ tab Đi theo quãng đường.
- Lái tay, STOP, rời trang → hủy lộ trình, bước đang chạy bị hủy bằng lệnh `0x150` mm = 0.

## 8. Cruise control (tab Cruise, ECU mode 1 theo ICD)

Không thêm frame mới: dùng `0x120 MODE_CMD` (mode 1) và `0x130 CRUISE_SET` (tốc độ cm/s, bật/tắt) đã có trong ICD.

1. Bấm **Bật cruise**: Gateway STOP (ECU chỉ đổi mode khi DISARM), gửi `0x120` mode 1, gửi `0x130` mỗi 100 ms, rồi trang web ARM.
2. ECU giữ tốc độ bằng PID theo encoder (`speed_pid`, tốc độ đo trên cửa sổ 200 ms), **bù dốc bằng pitch IMU Node 4 (`0x300`)**, giữ thẳng bằng chênh quãng đường 2 bánh từ lúc ARM.
3. Kéo thanh tốc độ khi đang chạy → chỉ đổi `0x130`, không DISARM.
4. Tắt cruise, STOP, lái tay (phím, cần, Space, B), mất quyền, AEB → xe dừng, lần ARM sau quay về Manual.
5. Cần Node 4 gửi IMU hợp lệ; thiếu IMU thì Gateway báo "Chờ IMU Node 4 hợp lệ (0x300)" và không ARM.

Thông số PID ở `Common/encoder_profile.h` (`measured_control`): `ff = 2,0`, `kp = 1,5`, `ki = 4,0`, `pitch_gain = 40`, `max_speed = 60 cm/s`. Bộ này chọn trên mô phỏng (vọt lố 2 %, ổn định ±0,5 cm/s); trên xe thật chỉnh theo chú thích trong file. Khung `0x200` nay báo tốc độ lọc 200 ms nên web và Node 4 hiển thị ổn định hơn.

## 9. Kiểm thử trên máy tính

| Lệnh | Nội dung |
|---|---|
| `sh firmware/tests/distance_sim/run.sh` | ECU + mô hình xe: 19 kịch bản (quãng đường, quay tại chỗ, cruise, an toàn) |
| `sh firmware/tests/gateway_ecu_itest/run.sh` | Gateway C++ thật + ECU C thật trên bus CAN giả, gọi API web: lái tay, quãng đường + quay, cruise bật/đổi tốc độ/tắt/STOP/IMU lỗi: 7 kịch bản |

Mã encoder (`vehicle_encoder.c`) giữ đúng bản đang chạy tốt trên xe. Bản có thêm chống rung 2 ms bằng LPIT0 nằm ở commit `e6e9360` nếu sau này encoder lại đếm dư.
