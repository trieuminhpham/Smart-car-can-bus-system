#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Script tạo file Word (.docx) tổng hợp toàn bộ báo cáo kỹ thuật:
  1. Tổng quan hệ thống cảm biến ToF (2x VL53L0X + 1x VL53L5CX) và tích hợp mạng CAN Bus 4 Node.
  2. Sơ đồ nối chân chi tiết giữa ESP32-S3 SuperMini với 3 cảm biến ToF và module CAN Transceiver (SN65HVD230 / TJA1050).
  3. Thuật toán xử lý ma trận 4x4 (lật gương ngang, bộ lọc trung bình, bù góc quang học) & phân vùng ngưỡng an toàn.
  4. Cấu trúc các bản tin CAN Bus (0x050 AEB_TRIGGER, 0x250 DISTANCE_OBSTACLE, 0x702 HEARTBEAT_ADAS) theo driver của nhóm.
  5. Phần mềm trực quan hóa dữ liệu Python Visualizer (visualize_tof.py).
"""

import sys
import subprocess
import os

try:
    import docx
except ImportError:
    subprocess.check_call([sys.executable, "-m", "pip", "install", "python-docx"])
    import docx

from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn


def set_cell_background(cell, fill_hex):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement('w:shd')
    shd.set(qn('w:val'), 'clear')
    shd.set(qn('w:color'), 'auto')
    shd.set(qn('w:fill'), fill_hex)
    tcPr.append(shd)


def format_table_header(row, bg_hex="1B365D"):
    for cell in row.cells:
        set_cell_background(cell, bg_hex)
        for p in cell.paragraphs:
            for r in p.runs:
                r.font.bold = True
                r.font.color.rgb = RGBColor(255, 255, 255)
                r.font.size = Pt(10)


def add_styled_table(doc, headers, rows_data):
    table = doc.add_table(rows=1, cols=len(headers))
    table.style = 'Table Grid'
    table.alignment = WD_TABLE_ALIGNMENT.CENTER

    hdr_cells = table.rows[0].cells
    for i, h_text in enumerate(headers):
        hdr_cells[i].text = h_text
    format_table_header(table.rows[0])

    for r_idx, r_data in enumerate(rows_data):
        row_cells = table.add_row().cells
        bg = "F2F6FA" if r_idx % 2 == 1 else "FFFFFF"
        for c_idx, val in enumerate(r_data):
            row_cells[c_idx].text = str(val)
            set_cell_background(row_cells[c_idx], bg)
            for p in row_cells[c_idx].paragraphs:
                for r in p.runs:
                    r.font.size = Pt(10)
    doc.add_paragraph()
    return table


def build_word_report(output_paths):
    doc = Document()

    # Thiết lập font mặc định
    style_normal = doc.styles['Normal']
    style_normal.font.name = 'Segoe UI'
    style_normal.font.size = Pt(11)

    # TIÊU ĐỀ BÁO CÁO
    title_p = doc.add_paragraph()
    title_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r_title = title_p.add_run(
        "BÁO CÁO TỔNG HỢP KỸ THUẬT\n"
        "HỆ THỐNG CẢM BIẾN ToF (2x VL53L0X + 1x VL53L5CX 4x4) & TÍCH HỢP MẠNG CAN BUS\n"
        "TRÊN VI ĐIỀU KHIỂN ESP32-S3 SUPERMINI"
    )
    r_title.bold = True
    r_title.font.size = Pt(15)
    r_title.font.color.rgb = RGBColor(27, 54, 93)

    sub_p = doc.add_paragraph()
    sub_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r_sub = sub_p.add_run("Dự án: Hệ thống Xe Ô Tô Thông Minh Mạng CAN Bus (Node 3 - ADAS & Active Safety)")
    r_sub.italic = True
    r_sub.font.size = Pt(11)
    r_sub.font.color.rgb = RGBColor(80, 90, 105)

    doc.add_paragraph()

    # =========================================================================
    # PHẦN 1: TỔNG QUAN NHỮNG CÔNG VIỆC ĐÃ THỰC HIỆN
    # =========================================================================
    h1 = doc.add_heading("1. Tổng Quan Những Hạng Mục Đã Thực Hiện", level=1)
    h1.runs[0].font.color.rgb = RGBColor(27, 54, 93)

    items_done = [
        "Xây dựng driver ESP-IDF hoàn chỉnh cho 2 cảm biến đo khoảng cách đơn điểm VL53L0X (VL53L0CX) và cảm biến ma trận đa vùng VL53L5CX (ULD Driver) dùng chung 1 đường bus I2C an toàn luồng (Mutex i2cdev).",
        "Thiết lập quy trình khởi động tuần tự qua các chân điều khiển phần cứng XSHUT (GPIO 1, GPIO 2) và LPn (GPIO 4) để tự động phân bổ 3 địa chỉ I2C riêng biệt: VL53L0X #1 (Trái) = 0x2A, VL53L0X #2 (Phải) = 0x2B, VL53L5CX (Trước) = 0x29.",
        "Bổ sung cơ chế tự động chẩn đoán mức áp đường dây I2C, phát 9 xung clock giải phóng kẹt bus (Bus Recovery) và tự động nhận diện đảo chiều chân SDA/SCL (GPIO 8 <-> GPIO 9).",
        "Tối ưu cấu hình VL53L5CX sang chế độ ma trận 4x4 (16 vùng), tăng thời gian phơi sáng laser (Integration Time = 35 ms), giảm Sharpener xuống 5%, kết hợp thuật toán bù góc quang học (Radial Cosine Correction) và bộ lọc trung bình trượt cắt nhiễu gai (Trimmed Moving Average 10 mẫu) giúp 4 ô góc và vùng tâm hoạt động mượt, chính xác.",
        "Xử lý trực tiếp trên ESP32-S3 thuật toán lật gương ma trận 4x4 theo chiều ngang (Trái <-> Phải) và đánh giá phân vùng ngưỡng an toàn đồng bộ 100% với giao diện Python Visualizer.",
        "Tích hợp tầng giao tiếp mạng CAN Bus (500 kbps, CAN 2.0A 11-bit ID) dựa trên kiến trúc driver/codec của nhóm (can_messages.h, can_codec.c, node_adas_can_if.c) để phát các bản tin: Vật cản trước L5CX, Vật cản trái L0X#1, Vật cản phải L0X#2, Cảnh báo vực L5CX (CAN ID 0x250), Phanh khẩn cấp AEB (CAN ID 0x050) và Nhịp tim Heartbeat (CAN ID 0x702).",
        "Xây dựng phần mềm Python Visualizer (visualize_tof.py) hiển thị thời gian thực (Zero-Lag 10 FPS) với thang màu nhiệt (càng gần càng đỏ) và cảnh báo phân vùng trực quan."
    ]
    for it in items_done:
        p = doc.add_paragraph(it, style='List Bullet')
        p.paragraph_format.space_after = Pt(4)

    # =========================================================================
    # PHẦN 2: SƠ ĐỒ NỐI CHÂN TOÀN HỆ THỐNG & KẾT NỐI CAN TRANSCEIVER
    # =========================================================================
    h2 = doc.add_heading("2. Sơ Đồ Nối Chân ESP32-S3 SuperMini Với 3 Cảm Biến ToF & CAN Transceiver", level=1)
    h2.runs[0].font.color.rgb = RGBColor(27, 54, 93)

    doc.add_paragraph(
        "Board ESP32-S3 SuperMini (đặt cổng USB-C hướng lên trên) đóng vai trò là Node 3 (ADAS / Safety) "
        "trên mạng CAN của xe thông minh, vừa giao tiếp I2C với 3 cảm biến ToF, vừa giao tiếp với "
        "module CAN Transceiver rời (SN65HVD230 3.3V hoặc TJA1050 5V)."
    )

    # 2.1 Sơ đồ khối ASCII trực quan
    doc.add_heading("2.1. Sơ đồ chân trực quan trên board ESP32-S3 SuperMini", level=2)
    ascii_diagram = (
        "                          [   CỔNG USB-C   ]\n"
        "                   ┌─────────────────────────────┐\n"
        "        (Trống) ── │ TX                       5V │ ── VCC 5V (Nếu dùng TJA1050)\n"
        "        (Trống) ── │ RX                      GND │ ── GND chung (3 ToF + CAN Transceiver)\n"
        " L0X #1 Trái(X) ── │ GPIO 1                  3V3 │ ── VCC 3.3V (3 ToF + SN65HVD230)\n"
        " L0X #2 Phải(X) ── │ GPIO 2              GPIO 13 │ ── (Trống)\n"
        "        (Trống) ── │ GPIO 3              GPIO 12 │ ── (Trống)\n"
        "   L5CX (LPn)   ── │ GPIO 4              GPIO 11 │ ── CAN_RX (Nối vào chân CRX / RX của Transceiver)\n"
        "        (Trống) ── │ GPIO 5              GPIO 10 │ ── CAN_TX (Nối vào chân CTX / TX của Transceiver)\n"
        "        (Trống) ── │ GPIO 6               GPIO 9 │ ── I2C0_SCL (Nối chung SCL của 3 cảm biến ToF)\n"
        "        (Trống) ── │ GPIO 7               GPIO 8 │ ── I2C0_SDA (Nối chung SDA của 3 cảm biến ToF)\n"
        "                   └─────────────────────────────┘"
    )
    p_code = doc.add_paragraph()
    r_code = p_code.add_run(ascii_diagram)
    r_code.font.name = 'Consolas'
    r_code.font.size = Pt(9.5)
    set_cell_background_para = None

    # 2.2 Bảng đấu nối CAN Transceiver chi tiết
    doc.add_heading("2.2. Bảng nối chân chi tiết từ ESP32-S3 đến Module CAN Transceiver (SN65HVD230)", level=2)
    doc.add_paragraph(
        "Trong kiến trúc 4 Node của nhóm, tất cả các Node đều sử dụng module CAN Transceiver rời "
        "SN65HVD230 (hoặc VP230) chạy nguồn 3.3V để đồng bộ mức điện áp logic 3.3V với ESP32-S3, S32K144 và STM32F103:"
    )

    can_pin_headers = [
        "Chân ESP32-S3 SuperMini",
        "Chân Module SN65HVD230",
        "Chân Đường Trục CAN Bus",
        "Chức Năng & Lưu Ý Kỹ Thuật"
    ]
    can_pin_rows = [
        ["GPIO 10 (Cạnh phải, thứ 3 từ dưới lên)", "CTX (hoặc ghi là TX / D)", "—", "Truyền khung dữ liệu từ bộ điều khiển TWAI ra Transceiver."],
        ["GPIO 11 (Cạnh phải, thứ 4 từ dưới lên)", "CRX (hoặc ghi là RX / R)", "—", "Nhận dữ liệu từ bus CAN qua Transceiver vào ESP32-S3."],
        ["3V3 (Cạnh phải, thứ 3 từ trên xuống)", "VCC (3.3V)", "—", "Cấp nguồn 3.3V cho chip SN65HVD230 (Nếu dùng TJA1050 thì nối chân 5V)."],
        ["GND (Cạnh phải, thứ 2 từ trên xuống)", "GND", "GND chung toàn xe", "Bắt buộc nối chung Mass (GND) giữa ESP32-S3, Transceiver và các Node khác."],
        ["—", "CANH (CAN High)", "Dây trục CAN_H (2.5V - 3.5V)", "Xoắn đôi với dây CAN_L, nối song song tới Node 1, Node 2 (S32K144), Node 4."],
        ["—", "CANL (CAN Low)", "Dây trục CAN_L (1.5V - 2.5V)", "Đặt điện trở đầu cuối 120 Ohm ở 2 đầu xa nhất của đường trục CAN_H - CAN_L."]
    ]
    add_styled_table(doc, can_pin_headers, can_pin_rows)

    # 2.3 Bảng đấu nối 3 cảm biến ToF
    doc.add_heading("2.3. Bảng nối chân & Phân bổ địa chỉ I2C cho 3 cảm biến ToF", level=2)
    tof_headers = [
        "Thứ Tự Bật",
        "Cảm Biến & Vị Trí Lắp",
        "Chân SDA / SCL",
        "Chân Điều Khiển (XSHUT/LPn)",
        "Địa Chỉ I2C (7-bit / 8-bit)",
        "Chế Độ Đọc"
    ]
    tof_rows = [
        ["1", "VL53L0X #1 (Cảm biến Trái)", "GPIO 8 (SDA) / GPIO 9 (SCL)", "GPIO 1 -> Chân X (XSHUT)", "0x2A / 0x54", "Đọc trực tiếp (Raw Continuous)"],
        ["2", "VL53L0X #2 (Cảm biến Phải)", "GPIO 8 (SDA) / GPIO 9 (SCL)", "GPIO 2 -> Chân X (XSHUT)", "0x2B / 0x56", "Đọc trực tiếp (Raw Continuous)"],
        ["3", "VL53L5CX (Ma trận Trước 4x4)", "GPIO 8 (SDA) / GPIO 9 (SCL)", "GPIO 4 -> Chân LPn", "0x29 / 0x52 (Mặc định)", "Ma trận 4x4, phơi sáng 35ms, lọc TB 10 mẫu"]
    ]
    add_styled_table(doc, tof_headers, tof_rows)

    # =========================================================================
    # PHẦN 3: THUẬT TOÁN XỬ LÝ MA TRẬN 4x4 & NGƯỠNG AN TOÀN TRÊN ESP32-S3 VÀ PYTHON
    # =========================================================================
    h3 = doc.add_heading("3. Thuật Toán Xử Lý Ma Trận 4x4 & Quy Tắc Ngưỡng Cảnh Báo", level=1)
    h3.runs[0].font.color.rgb = RGBColor(27, 54, 93)

    doc.add_paragraph(
        "Cả firmware trên ESP32-S3 (main.c) và phần mềm Python Visualizer (visualize_tof.py) đều thực thi "
        "đồng bộ các bước xử lý không gian và ngưỡng cảnh báo sau:"
    )

    rules_headers = [
        "Vùng / Cảm Biến",
        "Ký Hiệu Hàng / Zone",
        "Quy Tắc Xử Lý & Ngưỡng",
        "Hành Động Trên Giao Diện & CAN Bus"
    ]
    rules_rows = [
        [
            "Phép biến đổi không gian",
            "Toàn bộ ma trận 4x4 (16 ô)",
            "Lật gương theo chiều ngang (Trái <-> Phải): Cột c_mới = Cột (3 - c_gốc)",
            "Đảo chiều trái/phải của ảnh thu qua thấu kính Rx để khớp đúng hướng nhìn thực tế của xe."
        ],
        [
            "Vật cản Trước (VL53L5CX)",
            "Hàng thứ 3 & 4 trên cao nhất (Row 0: Z0..Z3, Row 1: Z4..Z7)",
            "Ngưỡng vật cản: < 10 cm (< 100 mm)",
            "Báo đỏ 'DỪNG', bật cờ CAN_OBS_FLAG_FRONT_STOP (0x01) và phát ngay lệnh phanh khẩn cấp CAN 0x050 (brake_active = 0x01)."
        ],
        [
            "Vùng đệm chuyển tiếp (VL53L5CX)",
            "Hàng thứ 2 từ dưới lên (Row 2: Z8..Z11)",
            "Bỏ qua không đọc / không xét cảnh báo",
            "Hiển thị 'Bỏ qua' trên giao diện Python, không gây kích hoạt nhầm cảnh báo vật cản hay vực."
        ],
        [
            "Phát hiện Vực / Hố sụt (VL53L5CX)",
            "Hàng dưới cùng (Row 3: Z12..Z15)",
            "Ngưỡng vực: > 15 cm (> 150 mm)",
            "Báo 'CẢNH BÁO VỰC', bật cờ CAN_OBS_FLAG_CLIFF_DETECT (0x08) và phát bản tin phanh CAN 0x050 (brake_active = 0x02)."
        ],
        [
            "Vật cản Trái (VL53L0X #1)",
            "Đơn điểm bên Trái (Địa chỉ 0x2A)",
            "Ngưỡng vật cản: < 10 cm (< 100 mm), đọc trực tiếp không cần bộ lọc",
            "Báo đỏ 'VẬT CẢN - DỪNG!', bật cờ CAN_OBS_FLAG_LEFT_STOP (0x02) và phát lệnh phanh CAN 0x050."
        ],
        [
            "Vật cản Phải (VL53L0X #2)",
            "Đơn điểm bên Phải (Địa chỉ 0x2B)",
            "Ngưỡng vật cản: < 10 cm (< 100 mm), đọc trực tiếp không cần bộ lọc",
            "Báo đỏ 'VẬT CẢN - DỪNG!', bật cờ CAN_OBS_FLAG_RIGHT_STOP (0x04) và phát lệnh phanh CAN 0x050."
        ]
    ]
    add_styled_table(doc, rules_headers, rules_rows)

    # =========================================================================
    # PHẦN 4: ĐẶC TẢ CÁC BẢN TIN CAN BUS PHÁT TỪ ESP32-S3 (NODE 3 ADAS)
    # =========================================================================
    h4 = doc.add_heading("4. Đặc Tả Các Bản Tin CAN Bus Phát Từ ESP32-S3 (Tương Thích PTM_CAN_Driver)", level=1)
    h4.runs[0].font.color.rgb = RGBColor(27, 54, 93)

    doc.add_paragraph(
        "Dựa trên hợp đồng dữ liệu dùng chung (can_messages.h & can_codec.c) và kiến trúc PTM_CAN_Driver "
        "của nhóm, ESP32-S3 đóng gói và truyền 3 bản tin CAN chuẩn 11-bit ID ở tốc độ 500 kbps tới "
        "Node 2 (Main ECU S32K144), Node 1 (Web Gateway) và Node 4 (Cluster STM32):"
    )

    can_msg_headers = [
        "CAN ID",
        "Tên Bản Tin",
        "Chu Kỳ / Trigger",
        "DLC",
        "Chi Tiết Từng Byte Dữ Liệu (Payload)"
    ]
    can_msg_rows = [
        [
            "0x050\n(Ưu tiên 2)",
            "AEB_TRIGGER\n(Phanh khẩn cấp)",
            "Tức thì khi vượt ngưỡng (Event) & lặp lại mỗi 100 ms khi đang phanh",
            "2",
            "• Byte 0 (brake_active):\n"
            "   - 0x00: An toàn (Nhả phanh)\n"
            "   - 0x01: Phanh khẩn cấp do VẬT CẢN (< 10 cm)\n"
            "   - 0x02: Phanh khẩn cấp do phát hiện VỰC (> 15 cm)\n"
            "• Byte 1 (min_distance_cm): Khoảng cách vật cản gần nhất hoặc độ sâu vực (cm)."
        ],
        [
            "0x250\n(Trung bình)",
            "DISTANCE_OBSTACLE\n(Dữ liệu 4 vùng ToF)",
            "Định kỳ 100 ms (10 Hz)",
            "5",
            "• Byte 0 (front_cm): Khoảng cách vật cản trước nhỏ nhất từ 2 hàng trên cao nhất của VL53L5CX (cm).\n"
            "• Byte 1 (left_cm): Khoảng cách vật cản trái từ VL53L0X #1 (cm).\n"
            "• Byte 2 (right_cm): Khoảng cách vật cản phải từ VL53L0X #2 (cm).\n"
            "• Byte 3 (cliff_cm): Khoảng cách mặt đất / vực lớn nhất từ hàng dưới cùng của VL53L5CX (cm).\n"
            "• Byte 4 (alert_flags): Bitmask trạng thái:\n"
            "   - Bit 0 (0x01): Vật cản trước L5CX < 10 cm\n"
            "   - Bit 1 (0x02): Vật cản trái L0X#1 < 10 cm\n"
            "   - Bit 2 (0x04): Vật cản phải L0X#2 < 10 cm\n"
            "   - Bit 3 (0x08): Phát hiện vực L5CX > 15 cm"
        ],
        [
            "0x702\n(Giám sát)",
            "HEARTBEAT_ADAS\n(Nhịp tim Node 3)",
            "Định kỳ 200 ms (5 Hz)",
            "1",
            "• Byte 0 (status_code):\n"
            "   - 0x00 (NODE_STATUS_OK): Cả 3 cảm biến ToF và CAN hoạt động tốt.\n"
            "   - 0x01 (NODE_STATUS_PERIPH_ER): Có cảm biến ToF bị mất kết nối I2C."
        ]
    ]
    add_styled_table(doc, can_msg_headers, can_msg_rows)

    # =========================================================================
    # PHẦN 5: CẤU TRÚC MÃ NGUỒN DỰ ÁN & HƯỚNG DẪN VẬN HÀNH
    # =========================================================================
    h5 = doc.add_heading("5. Cấu Trúc Thư Mục Mã Nguồn & Hướng Dẫn Chạy Hệ Thống", level=1)
    h5.runs[0].font.color.rgb = RGBColor(27, 54, 93)

    tree_text = (
        "vl53lxcx/\n"
        "├── components/\n"
        "│   ├── can_network/               # Tầng giao tiếp CAN Bus của nhóm tích hợp cho ESP32-S3\n"
        "│   │   ├── can_messages.h         # Định nghĩa CAN ID (0x050, 0x250, 0x702), struct & bitmask\n"
        "│   │   ├── can_codec.h / .c       # Hàm đóng gói / giải mã CAN_Pack_AEB, CAN_Pack_Obstacle\n"
        "│   │   └── node_adas_can_if.h/.c  # Driver CAN (TWAI 500kbps) trên GPIO 10 (TX) & GPIO 11 (RX)\n"
        "│   ├── i2cdev/                    # Thư viện I2C Thread-safe dùng Mutex\n"
        "│   ├── vl53l0x/                   # Driver cảm biến đơn điểm VL53L0X (0x2A, 0x2B)\n"
        "│   └── vl53l5cx_uld/              # Driver ULD cảm biến ma trận VL53L5CX (0x29, 4x4 mode)\n"
        "├── main/\n"
        "│   └── main.c                     # Đọc 3 ToF, lọc TB, lật gương 4x4, xét ngưỡng & bắn CAN + UART\n"
        "└── visualize_tof.py               # Phần mềm Python trực quan hóa ma trận 4x4, cảnh báo Vực & Vật cản"
    )
    p_tree = doc.add_paragraph()
    r_tree = p_tree.add_run(tree_text)
    r_tree.font.name = 'Consolas'
    r_tree.font.size = Pt(9.5)

    for out_path in output_paths:
        doc.save(out_path)
        print(f"[OK] Đã xuất báo cáo Word tại: {out_path}")


if __name__ == "__main__":
    paths = [
        r"D:\Code_ESP-IDF\fpt_course_sensor\Bao_Cao_Tong_Hop_ToF_CAN_ESP32S3.docx",
        r"D:\Code_ESP-IDF\fpt_course_sensor\vl53lxcx\Bao_Cao_Tong_Hop_ToF_CAN_ESP32S3.docx"
    ]
    build_word_report(paths)

