# BOM – Danh mục linh kiện và dự toán chi phí

**Dự án:** Smart Car CAN Bus System – Mạng CAN 4 Node cho xe điều khiển từ xa có AEB
**Ngày lập:** 11/12/2026 · **Đơn vị tiền:** VNĐ (đã gồm VAT nếu cửa hàng có tính)

> [!NOTE]
> Giá dưới đây là **giá tham khảo** tra trên các cửa hàng linh kiện trong nước (Hshop, ProE, Thế Giới IC, Điện Tử Tuyết Nga) và Shopee vào tháng 12/2026. Giá thay đổi theo thời điểm, tỷ giá và từng shop. Chưa gồm phí vận chuyển.

---

## 1. Linh kiện chính (theo yêu cầu dự án)

| STT | Linh kiện               | Mã / quy cách                         | Dùng cho           | SL  |        Đơn giá |    Thành tiền | 
| :-: | ----------------------- | ------------------------------------- | ------------------ | :-: | -------------: | ------------: | 
|  1  | Bo mạch NXP S32K144     | **S32K144EVB-Q100** (80 MHz, OpenSDA) | Node 2 – Main ECU  |  1  |      5.900.000 | **5.900.000** | 
|  2  | Bo mạch ESP32-S3        | **ESP32-S3 Super Mini** (Wi-Fi, TWAI) | Node 1 & Node 3    |  2  |         90.000 |   **180.000** | 
|  3  | Bo mạch STM32F103       | **STM32F103C8T6 Blue Pill** (64 KB)   | Node 4 – BCM       |  1  |        125.000 |   **125.000** |
|  4  | Module CAN transceiver  | **TJA1050** (5 V, 500 kbps, bản lẻ)   | Cả 4 Node          |  4  |         25.000 |   **100.000** | 
|  5  | Cảm biến ToF hai bên    | **VL53L0X** (GY-530, I2C, 0x29)       | Node 3 – trái/phải |  2  |         40.000 |    **80.000** | 
|  6  | Cảm biến ToF phía trước | **VL53L5CX** (8×8 đa vùng, I2C)       | Node 3 – trước     |  1  |        380.000 |   **380.000** | 
|  7  | Cảm biến IMU 6 trục     | **MPU-6050 (GY-521)** / MPU-6500      | Node 4 – IMU       |  1  |         85.000 |    **85.000** | 
|  8  | Khung xe robot 2WD      | Khung mica 2 tầng + bánh + caster     | Cơ khí             |  1  |        150.000 |   **150.000** | 
|  9  | Động cơ DC có encoder   | **JGA25-370** (6–12 V, Hall A/B)      | Truyền động 2 bánh |  2  |        150.000 |   **300.000** | 
| 10  | Mạch điều khiển động cơ | **L298N** (cầu H kép 2 A)             | Node 2 – Motor     |  1  |         45.000 |    **45.000** |
| 11  | Màn hình + driver I2C   | **LCD 1602 + PCF8574** (0x27/0x3F)    | Node 4 – Táp-lô    |  1  |         60.000 |    **60.000** | 
|     |                         |                                       |                    |     | **Tổng mục 1** | **7.405.000** |                 

## 2. Phụ kiện bắt buộc / đề xuất để hệ thống chạy an toàn

| STT | Phụ kiện                                  | Lý do cần                                                |  SL  |        Đơn giá |  Thành tiền |
| :-: | ----------------------------------------- | -------------------------------------------------------- | :--: | -------------: | ----------: |
| 12  | Module chuyển mức logic 4 kênh (BSS138)   | Hạ RXD của TJA1050 (5 V → 3,3 V) trước khi vào ESP32-S3  |  2   |         15.000 |      30.000 |
| 13  | Dây Dupont 20 cm (2 bó) + dây xoắn CAN    | Đấu nối bus CAN_H/CAN_L và các ngoại vi                  |  2   |         25.000 |      50.000 |
| 14  | PCB đục lỗ / breadboard mini              | Gắn transceiver, chuyển mức, chia nguồn                  |  2   |         15.000 |      30.000 |
| 15  | Pin 18650 ×2 + đế pin 2S + công tắc motor | Nguồn động lực riêng cho L298N, có công tắc cắt khẩn cấp | 1 bộ |        120.000 |     120.000 |
| 16  | Mạch hạ áp LM2596 (hoặc sạc dự phòng 5 V) | Cấp 5 V ổn định cho logic + 4 × TJA1050                  |  1   |         25.000 |      25.000 |
| 17  | Mạch nạp ST-Link V2                       | Nạp/debug STM32F103 (S32K144EVB có sẵn OpenSDA)          |  1   |         60.000 |      60.000 |
|     |                                           |                                                          |      | **Tổng mục 2** | **315.000** |

## 3. Tổng hợp chi phí

| Hạng mục                              |   Chi phí (VNĐ) | Tỷ trọng |
| ------------------------------------- | --------------: | -------: |
| Linh kiện chính (mục 1)               |       7.405.000 |   95,9 % |
| Phụ kiện bắt buộc / đề xuất (mục 2)   |         315.000 |    4,1 % |
| **TỔNG CỘNG**                         |   **7.720.000** |    100 % |
| Dự phòng hỏng hóc, vận chuyển (~10 %) |         772.000 |        — |
| **Ngân sách khuyến nghị**             | **≈ 8.500.000** |        — |

```
Phân bổ chi phí:
S32K144EVB      ██████████████████████████████████████  76,4 %  (5.900.000)
VL53L5CX        ██▌                                      4,9 %  (  380.000)
Động cơ ×2      █▉                                       3,9 %  (  300.000)
Phụ kiện        ██                                       4,1 %  (  315.000)
Còn lại         ███▌                                    10,7 %  (  825.000)
```



