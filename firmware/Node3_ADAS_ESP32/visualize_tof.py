#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Trực quan hóa dữ liệu khoảng cách từ 2 cảm biến VL53L0X (VL53L0CX) và ma trận 4x4 từ VL53L5CX.
Cải tiến chống trễ (Zero-Lag) & tối ưu độ chính xác góc cạnh 4x4:
  1. Xả sạch bộ đệm Serial (Drain Buffer to Latest): Đọc toàn bộ các dòng đang chờ trong OS Serial Buffer
     để nạp đủ mẫu vào Bộ lọc Trung bình nhưng chỉ render khung hình MỚI NHẤT -> không bao giờ bị trễ (lag)!
  2. Tăng kích thước Bộ lọc Trung bình Trượt (Moving Average Filter) mặc định lên 12 mẫu (tùy chỉnh 1..30 mẫu)
     kết hợp lọc không gian nhẹ cho 4 ô góc (Corner Stabilization) để số đo ở góc luôn chuẩn và đứng êm.
  3. Tối ưu tốc độ vẽ Matplotlib (Diff-based Text Update): Chỉ cập nhật những ô có giá trị thay đổi.
  4. Hai cảm biến VL53L0X #1 và #2 hiển thị trực tiếp (không qua bộ lọc).
"""

import sys
import os
import time
import math
import threading
import subprocess
import argparse
from collections import deque

# Tự động chuyển sang Python hệ thống có Tkinter nếu đang gọi từ môi trường Python rút gọn của ESP-IDF
def _ensure_gui_python_and_packages():
    if "--self-test" not in sys.argv:
        try:
            import tkinter  # noqa: F401
        except ImportError:
            fallback_pythons = [
                r"C:\Users\Dell\AppData\Local\Programs\Python\Python310\python.exe",
                r"C:\Python310\python.exe",
            ]
            for py_path in fallback_pythons:
                if os.path.exists(py_path) and os.path.normcase(py_path) != os.path.normcase(sys.executable):
                    print(f"[INFO] Chuyển sang Python hỗ trợ giao diện Tkinter: {py_path}")
                    res = subprocess.run([py_path, *sys.argv])
                    sys.exit(res.returncode)

    required = {
        "numpy": "numpy",
        "matplotlib": "matplotlib",
        "serial": "pyserial",
    }
    missing = []
    for mod, pkg in required.items():
        try:
            __import__(mod)
        except ImportError:
            missing.append(pkg)
    if missing:
        print(f"[INFO] Đang cài đặt thư viện thiếu ({', '.join(missing)})...")
        subprocess.check_call([sys.executable, "-m", "pip", "install", *missing])

_ensure_gui_python_and_packages()

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import serial
import serial.tools.list_ports

# ================= HẰNG SỐ CẢNH BÁO & MA TRẬN 4x4 =================
MATRIX_DIM          = 4      # Ma trận 4x4 (16 vùng)
DANGER_THRESHOLD_CM = 10.0   # 2x VL53L0X: < 10 cm -> vật cản, DỪNG
CLIFF_THRESHOLD_CM  = 15.0   # Hàng dưới cùng L5CX: > 15 cm -> VỰC (cảnh báo)
OBSTACLE_THRESHOLD_CM = 10.0 # 2 hàng trên cùng L5CX: < 10 cm -> vật cản, DỪNG
ROW_CLIFF           = 3      # Hàng dưới cùng (kiểm tra vực)
ROW_IGNORED         = 2      # Hàng thứ 2 từ dưới lên: bỏ qua
ROWS_OBSTACLE       = (0, 1) # 2 hàng trên cùng: kiểm tra vật cản
MIRROR_HORIZONTAL   = True   # Lật gương ma trận theo chiều ngang (trái <-> phải)
MAX_DISPLAY_CM      = 200.0  # Khoảng cách hiển thị tối đa trên thang màu (200 cm = 2m)
DEFAULT_AVG_WINDOW  = 12     # Tăng số mẫu lấy trung bình mặc định lên 12 mẫu (tối đa 30 mẫu)


def create_proximity_colormap():
    """
    Tạo bản đồ màu (Colormap):
      - 0 .. 20 cm  : Đỏ sẫm / Đỏ tươi (Vùng NGUY HIỂM < 20cm)
      - 20 .. 60 cm : Cam -> Vàng (Vùng Cảnh báo gần)
      - 60 .. 200 cm: Xanh lục -> Xanh đậm (Vùng An toàn)
    Càng gần giá trị càng nhỏ -> màu càng ĐỎ.
    """
    colors = [
        (0.00, "#7f0000"),  # 0 cm: Đỏ đen cực nguy hiểm
        (0.10, "#ff0000"),  # 20 cm: Đỏ tươi (Ngưỡng nguy hiểm 20cm)
        (0.22, "#ff6600"),  # ~44 cm: Cam đậm
        (0.40, "#f1c40f"),  # ~80 cm: Vàng
        (0.70, "#2ecc71"),  # ~140 cm: Xanh lá
        (1.00, "#1b5e20"),  # >= 200 cm: Xanh lá đậm an toàn
    ]
    return LinearSegmentedColormap.from_list("proximity_red_near", colors, N=256)


PROXIMITY_CMAP = create_proximity_colormap()


def distance_cm_to_hex(dist_cm, max_cm=MAX_DISPLAY_CM):
    """Chuyển khoảng cách (cm) sang mã màu HEX: càng gần càng đỏ, < 20cm đỏ rực."""
    norm = float(np.clip(dist_cm / max_cm, 0.0, 1.0))
    rgba = PROXIMITY_CMAP(norm)
    r, g, b = int(rgba[0] * 255), int(rgba[1] * 255), int(rgba[2] * 255)
    return f"#{r:02x}{g:02x}{b:02x}"


class MovingAverageFilterBank:
    """
    Bộ lọc Trung bình Trượt Cắt Nhiễu Gai (Trimmed Moving Average) + Hiệu chỉnh Góc (Corner Stabilization)
    CHỈ áp dụng cho 16 vùng (4x4) của VL53L5CX.
    Hai cảm biến đơn điểm VL53L0X #1 và VL53L0X #2 giữ nguyên giá trị đo trực tiếp (không lọc).
    """
    # Các ô ở 4 góc: (0,0)=Z0, (0,3)=Z3, (3,0)=Z12, (3,3)=Z15 và ô tâm liền kề tương ứng
    CORNER_TO_INNER = {
        (0, 0): (1, 1),
        (0, 3): (1, 2),
        (3, 0): (2, 1),
        (3, 3): (2, 2),
    }

    def __init__(self, window_size=DEFAULT_AVG_WINDOW):
        self.window_size = max(1, int(window_size))
        self.hist_l5cx = [[deque(maxlen=self.window_size) for _ in range(MATRIX_DIM)] for _ in range(MATRIX_DIM)]

    def set_window_size(self, new_size):
        new_size = max(1, int(new_size))
        if new_size != self.window_size:
            self.window_size = new_size
            for r in range(MATRIX_DIM):
                for c in range(MATRIX_DIM):
                    self.hist_l5cx[r][c] = deque(self.hist_l5cx[r][c], maxlen=new_size)

    def reset(self):
        for r in range(MATRIX_DIM):
            for c in range(MATRIX_DIM):
                self.hist_l5cx[r][c].clear()

    @staticmethod
    def _compute_smooth_mean(q: deque) -> float:
        if not q:
            return -1.0
        arr = np.array(q, dtype=float)
        n = len(arr)
        # Cắt bỏ 20% mẫu cực đại và 20% mẫu cực tiểu (Trimmed Mean) khi cửa sổ lớn để khử sạch gai nhiễu ở góc
        if n >= 8:
            arr_sorted = np.sort(arr)
            k = max(1, n // 5)
            return float(np.mean(arr_sorted[k:-k]))
        if n >= 5:
            arr_sorted = np.sort(arr)
            return float(np.mean(arr_sorted[1:-1]))
        return float(np.mean(arr))

    def update(self, raw_d1_cm: float, raw_d2_cm: float, raw_mat_4x4_cm: np.ndarray):
        # 2 cảm biến VL53L0X trả về trực tiếp giá trị đo không qua bộ lọc
        d1_direct = raw_d1_cm
        d2_direct = raw_d2_cm

        # Bước 1: Khử nhiễu đột biến ở 4 ô góc (Corner Outlier Rejection so với các ô lân cận)
        cleaned_mat = raw_mat_4x4_cm.copy()
        for (cr, cc), (ir, ic) in self.CORNER_TO_INNER.items():
            c_val = cleaned_mat[cr, cc]
            i_val = cleaned_mat[ir, ic]
            adj1 = cleaned_mat[cr, ic]
            adj2 = cleaned_mat[ir, cc]
            neighbors = [v for v in (i_val, adj1, adj2) if v >= 0]
            if neighbors:
                neigh_med = float(np.median(neighbors))
                if c_val < 0:
                    cleaned_mat[cr, cc] = neigh_med
                elif abs(c_val - neigh_med) > max(25.0, 0.35 * neigh_med):
                    # Nếu ô góc nhảy vọt bất thường (>35% so với 3 ô sát cạnh nó) do thiếu photon,
                    # kéo mềm về trung vị vùng lân cận để góc không bị nhảy sai
                    cleaned_mat[cr, cc] = 0.45 * c_val + 0.55 * neigh_med

        # Bước 2: Đưa vào hàng đợi Trimmed Moving Average (12 mẫu)
        mat_smooth = np.full((MATRIX_DIM, MATRIX_DIM), -1.0, dtype=float)
        for r in range(MATRIX_DIM):
            for c in range(MATRIX_DIM):
                val = float(cleaned_mat[r, c])
                if val >= 0:
                    self.hist_l5cx[r][c].append(val)
                if len(self.hist_l5cx[r][c]) > 0:
                    mat_smooth[r, c] = self._compute_smooth_mean(self.hist_l5cx[r][c])

        return d1_direct, d2_direct, mat_smooth


class ToFSensorVisualizerApp:
    def __init__(self, root):
        import tkinter as tk
        from tkinter import ttk
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

        self.tk = tk
        self.ttk = ttk
        self.FigureCanvasTkAgg = FigureCanvasTkAgg

        self.root = root
        self.root.title("ToF Visualizer - 2x VL53L0X & 1x VL53L5CX (4x4 Matrix + Bộ Lọc Trung Bình) | < 20cm Báo Nguy Hiểm")
        self.root.geometry("1280x780")
        self.root.configure(bg="#181824")

        self.conn_mode = tk.StringVar(value="SERIAL")  # SERIAL hoặc SIM
        self.avg_window_var = tk.IntVar(value=DEFAULT_AVG_WINDOW)
        self.is_running = False
        self.serial_port = None

        self.filter_bank = MovingAverageFilterBank(window_size=DEFAULT_AVG_WINDOW)

        # Dữ liệu cảm biến (đơn vị: cm)
        self.l0x1_cm = 120.0
        self.l0x2_cm = 120.0
        self.l5cx_matrix_cm = np.full((MATRIX_DIM, MATRIX_DIM), 120.0, dtype=float)
        self._frame_dirty = True
        self._blink_state = False
        self._prev_cell_str = [["" for _ in range(MATRIX_DIM)] for _ in range(MATRIX_DIM)]

        self._build_ui()
        # Chu kỳ render GUI 100ms (10 FPS) đồng bộ với tốc độ phát 10 Hz của ESP32-S3 -> Không bao giờ lag
        self.root.after(100, self._gui_update_loop)

    def _get_serial_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        return ports if ports else ["COM3", "COM4", "COM10"]

    def _on_window_slider_change(self, _=None):
        w = self.avg_window_var.get()
        self.filter_bank.set_window_size(w)
        self.lbl_avg_val.config(text=f"{w} mẫu")

    def _build_ui(self):
        tk = self.tk
        ttk = self.ttk

        # 1. THANH ĐIỀU KHIỂN TRÊN CÙNG
        top_bar = tk.Frame(self.root, bg="#252538", pady=8, padx=12)
        top_bar.pack(fill=tk.X)

        tk.Label(top_bar, text="Nguồn dữ liệu:", bg="#252538", fg="#00e5ff",
                 font=("Segoe UI", 10, "bold")).pack(side=tk.LEFT, padx=(0, 6))

        tk.Radiobutton(top_bar, text="USB Serial (ESP32-S3)", variable=self.conn_mode, value="SERIAL",
                       bg="#252538", fg="white", selectcolor="#181824",
                       activebackground="#252538", font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=4)

        tk.Radiobutton(top_bar, text="Mô phỏng (Simulation)", variable=self.conn_mode, value="SIM",
                       bg="#252538", fg="white", selectcolor="#181824",
                       activebackground="#252538", font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=4)

        tk.Label(top_bar, text="| Cổng COM:", bg="#252538", fg="white",
                 font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(8, 4))

        ports = self._get_serial_ports()
        self.port_combo = ttk.Combobox(top_bar, values=ports, width=9)
        self.port_combo.set(ports[0])
        self.port_combo.pack(side=tk.LEFT, padx=2)

        tk.Button(top_bar, text="Làm mới", bg="#3949ab", fg="white",
                  font=("Segoe UI", 8, "bold"), command=self._refresh_ports).pack(side=tk.LEFT, padx=4)

        # Thanh trượt điều chỉnh số mẫu của Bộ lọc Trung bình (1 .. 30 mẫu, mặc định 12 mẫu)
        tk.Label(top_bar, text="| Số mẫu TB (L5CX):", bg="#252538", fg="#00e5ff",
                 font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(12, 4))

        self.scale_avg = tk.Scale(
            top_bar, from_=1, to=30, orient=tk.HORIZONTAL,
            variable=self.avg_window_var, showvalue=False, length=120,
            bg="#252538", fg="white", highlightthickness=0, troughcolor="#181824",
            command=self._on_window_slider_change
        )
        self.scale_avg.pack(side=tk.LEFT, padx=2)

        self.lbl_avg_val = tk.Label(top_bar, text=f"{DEFAULT_AVG_WINDOW} mẫu", bg="#252538",
                                    fg="#2ecc71", font=("Segoe UI", 9, "bold"), width=7)
        self.lbl_avg_val.pack(side=tk.LEFT, padx=2)

        self.lbl_conn_status = tk.Label(top_bar, text="Trạng thái: Đang chờ kết nối", bg="#252538",
                                        fg="#ffd54f", font=("Segoe UI", 9, "bold"))
        self.lbl_conn_status.pack(side=tk.LEFT, padx=10)

        self.btn_start = tk.Button(top_bar, text="▶ BẮT ĐẦU ĐỌC DỮ LIỆU", bg="#2ecc71", fg="black",
                                   font=("Segoe UI", 10, "bold"), padx=14, pady=3,
                                   command=self.toggle_stream)
        self.btn_start.pack(side=tk.RIGHT, padx=4)

        # 2. BANNER CẢNH BÁO TRẠNG THÁI CHUNG (AN TOÀN / NGUY HIỂM < 20CM)
        self.banner_frame = tk.Frame(self.root, bg="#1b5e20", pady=10)
        self.banner_frame.pack(fill=tk.X, padx=12, pady=(8, 4))

        self.lbl_banner = tk.Label(
            self.banner_frame,
            text="TRẠNG THÁI AN TOÀN (Tất cả khoảng cách >= 20 cm)",
            bg="#1b5e20", fg="white",
            font=("Segoe UI", 15, "bold")
        )
        self.lbl_banner.pack()

        # 3. KHUNG NỘI DUNG CHÍNH: BÊN TRÁI (2x VL53L0X) | BÊN PHẢI (MA TRẬN 4x4 VL53L5CX)
        content_frame = tk.Frame(self.root, bg="#181824")
        content_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=6)

        # --- CỘT TRÁI: 2 CẢM BIẾN VL53L0X (ĐỌC TRỰC TIẾP - KHÔNG LỌC) ---
        left_panel = tk.Frame(content_frame, bg="#252538", width=390, bd=2, relief=tk.GROOVE)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        left_panel.pack_propagate(False)

        tk.Label(left_panel, text="2x CẢM BIẾN VL53L0X (TRỰC TIẾP)", bg="#252538", fg="#00e5ff",
                 font=("Segoe UI", 12, "bold")).pack(pady=(12, 8))

        # Card VL53L0X #1
        self.card_l0x1 = tk.Frame(left_panel, bg="#1e1e2f", bd=2, relief=tk.RIDGE, padx=12, pady=10)
        self.card_l0x1.pack(fill=tk.X, padx=14, pady=8)

        tk.Label(self.card_l0x1, text="VL53L0X #1 (GPIO 1 - I2C: 0x2A)", bg="#1e1e2f",
                 fg="#b0bec5", font=("Segoe UI", 10, "bold")).pack(anchor="w")

        self.lbl_l0x1_val = tk.Label(self.card_l0x1, text="120.0 cm", bg="#1e1e2f",
                                     fg="#2ecc71", font=("Segoe UI", 22, "bold"))
        self.lbl_l0x1_val.pack(pady=4)

        self.canvas_bar1 = tk.Canvas(self.card_l0x1, height=22, bg="#11111a", highlightthickness=1,
                                     highlightbackground="#555555")
        self.canvas_bar1.pack(fill=tk.X, pady=4)

        self.lbl_l0x1_alert = tk.Label(self.card_l0x1, text="AN TOÀN (>= 20 cm)", bg="#1b5e20",
                                       fg="white", font=("Segoe UI", 10, "bold"), pady=4)
        self.lbl_l0x1_alert.pack(fill=tk.X, pady=(4, 0))

        # Card VL53L0X #2
        self.card_l0x2 = tk.Frame(left_panel, bg="#1e1e2f", bd=2, relief=tk.RIDGE, padx=12, pady=10)
        self.card_l0x2.pack(fill=tk.X, padx=14, pady=8)

        tk.Label(self.card_l0x2, text="VL53L0X #2 (GPIO 2 - I2C: 0x2B)", bg="#1e1e2f",
                 fg="#b0bec5", font=("Segoe UI", 10, "bold")).pack(anchor="w")

        self.lbl_l0x2_val = tk.Label(self.card_l0x2, text="120.0 cm", bg="#1e1e2f",
                                     fg="#2ecc71", font=("Segoe UI", 22, "bold"))
        self.lbl_l0x2_val.pack(pady=4)

        self.canvas_bar2 = tk.Canvas(self.card_l0x2, height=22, bg="#11111a", highlightthickness=1,
                                     highlightbackground="#555555")
        self.canvas_bar2.pack(fill=tk.X, pady=4)

        self.lbl_l0x2_alert = tk.Label(self.card_l0x2, text="AN TOÀN (>= 20 cm)", bg="#1b5e20",
                                       fg="white", font=("Segoe UI", 10, "bold"), pady=4)
        self.lbl_l0x2_alert.pack(fill=tk.X, pady=(4, 0))

        # Card Tóm tắt Điểm gần nhất trên VL53L5CX (4x4)
        self.card_l5cx_min = tk.Frame(left_panel, bg="#1e1e2f", bd=2, relief=tk.RIDGE, padx=12, pady=10)
        self.card_l5cx_min.pack(fill=tk.X, padx=14, pady=8)

        tk.Label(self.card_l5cx_min, text="VL53L5CX 4x4 (GPIO 4 - I2C: 0x29) - Điểm gần nhất", bg="#1e1e2f",
                 fg="#b0bec5", font=("Segoe UI", 9, "bold")).pack(anchor="w")

        self.lbl_l5cx_min_val = tk.Label(self.card_l5cx_min, text="Min: 120.0 cm (Zone #0)", bg="#1e1e2f",
                                         fg="#2ecc71", font=("Segoe UI", 14, "bold"))
        self.lbl_l5cx_min_val.pack(pady=4)

        self.lbl_l5cx_alert = tk.Label(self.card_l5cx_min, text="MA TRẬN 4x4 AN TOÀN (>= 20 cm)", bg="#1b5e20",
                                       fg="white", font=("Segoe UI", 10, "bold"), pady=4)
        self.lbl_l5cx_alert.pack(fill=tk.X)

        # --- CỘT PHẢI: MA TRẬN 4x4 VL53L5CX ---
        right_panel = tk.Frame(content_frame, bg="#252538", bd=2, relief=tk.GROOVE)
        right_panel.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.fig, self.ax = plt.subplots(figsize=(7.5, 5.8), dpi=95)
        self.fig.patch.set_facecolor("#252538")
        self.ax.set_facecolor("#181824")

        self.im = self.ax.imshow(self.l5cx_matrix_cm, cmap=PROXIMITY_CMAP,
                                 vmin=0.0, vmax=MAX_DISPLAY_CM, interpolation="nearest")
        self.ax.set_title("MA TRẬN 4x4 VL53L5CX (lật gương | Hàng dưới: vực >15cm | 2 hàng trên: vật cản <10cm)",
                          color="white", fontsize=10.5, fontweight="bold", pad=12)
        self.ax.set_xticks(range(MATRIX_DIM))
        self.ax.set_yticks(range(MATRIX_DIM))
        self.ax.set_xticklabels([f"Cột {c}" for c in range(MATRIX_DIM)], color="white", fontsize=10, fontweight="bold")
        self.ax.set_yticklabels([f"Hàng {r}" for r in range(MATRIX_DIM)], color="white", fontsize=10, fontweight="bold")

        # Vẽ đường lưới phân cách 16 ô 4x4 rõ ràng
        self.ax.set_xticks(np.arange(-0.5, MATRIX_DIM, 1), minor=True)
        self.ax.set_yticks(np.arange(-0.5, MATRIX_DIM, 1), minor=True)
        self.ax.grid(which="minor", color="#252538", linestyle="-", linewidth=3)
        self.ax.tick_params(which="minor", bottom=False, left=False)

        cbar = self.fig.colorbar(self.im, ax=self.ax, fraction=0.046, pad=0.04)
        cbar.set_label("Khoảng cách (cm) - Càng gần càng ĐỎ", color="white", fontsize=10)
        cbar.ax.yaxis.set_tick_params(color="white")
        plt.setp(plt.getp(cbar.ax.axes, "yticklabels"), color="white")

        self.cell_texts = []
        for r in range(MATRIX_DIM):
            row_texts = []
            for c in range(MATRIX_DIM):
                zone_id = r * MATRIX_DIM + c
                txt = self.ax.text(c, r, f"Z{zone_id}\n120.0 cm", ha="center", va="center",
                                   color="white", fontsize=11, fontweight="bold")
                row_texts.append(txt)
            self.cell_texts.append(row_texts)

        self.fig.tight_layout()
        self.canvas_plot = self.FigureCanvasTkAgg(self.fig, master=right_panel)
        self.canvas_plot.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

    def _refresh_ports(self):
        ports = self._get_serial_ports()
        self.port_combo["values"] = ports
        if ports:
            self.port_combo.set(ports[0])

    def toggle_stream(self):
        if not self.is_running:
            self.filter_bank.reset()
            self.is_running = True
            self.btn_start.config(text="⏹ DỪNG THU DỮ LIỆU", bg="#e74c3c", fg="white")
            if self.conn_mode.get() == "SIM":
                threading.Thread(target=self._simulation_worker, daemon=True).start()
            else:
                threading.Thread(target=self._serial_worker, daemon=True).start()
        else:
            self.is_running = False
            self.btn_start.config(text="▶ BẮT ĐẦU ĐỌC DỮ LIỆU", bg="#2ecc71", fg="black")
            if self.serial_port and self.serial_port.is_open:
                try:
                    self.serial_port.close()
                except Exception:
                    pass
            self.lbl_conn_status.config(text="Trạng thái: Đã dừng", fg="#ffd54f")

    def _parse_line(self, line: str):
        """
        Phân tích gói tin từ ESP32-S3:
          - Hỗ trợ gói tin 4x4 chuẩn: TOF_DATA,<l0x1_mm>,<l0x2_mm>,<z0_mm>,...,<z15_mm> (19 phần tử)
          - Tự động gộp trung bình 2x2 (Downsample 8x8 -> 4x4) nếu mạch gửi gói 8x8 cũ (67 phần tử)
        """
        line = line.strip()
        if not line.startswith("TOF_DATA,"):
            return False

        parts = line.split(",")
        if len(parts) < 19:
            return False

        try:
            d1_mm = float(parts[1])
            d2_mm = float(parts[2])
            raw_d1_cm = (d1_mm / 10.0) if d1_mm >= 0 else -1.0
            raw_d2_cm = (d2_mm / 10.0) if d2_mm >= 0 else -1.0

            if len(parts) >= 67:
                mat_8x8 = np.array([float(x) for x in parts[3:67]], dtype=float).reshape((8, 8)) / 10.0
                raw_mat_4x4 = np.full((4, 4), -1.0, dtype=float)
                for r in range(4):
                    for c in range(4):
                        block = mat_8x8[r*2:(r+1)*2, c*2:(c+1)*2]
                        valid = block[block >= 0]
                        if valid.size > 0:
                            raw_mat_4x4[r, c] = float(np.mean(valid))
            else:
                mat_16 = np.array([float(x) for x in parts[3:19]], dtype=float).reshape((4, 4)) / 10.0
                raw_mat_4x4 = np.where(mat_16 >= 0, np.clip(mat_16, 0.0, 400.0), -1.0)

            if MIRROR_HORIZONTAL:
                raw_mat_4x4 = raw_mat_4x4[:, ::-1].copy()  # lật gương trái <-> phải

            self.l0x1_cm, self.l0x2_cm, self.l5cx_matrix_cm = self.filter_bank.update(
                raw_d1_cm, raw_d2_cm, raw_mat_4x4
            )
            self._frame_dirty = True
            return True
        except ValueError:
            return False

    def _serial_worker(self):
        """
        Luồng đọc Serial không bao giờ bị trễ (Zero-Lag Serial Reader):
        Đọc từng dòng và nếu trong bộ đệm OS (`in_waiting`) còn nhiều gói tin xếp hàng,
        đọc xả hết toàn bộ các dòng đang chờ để cập nhật bộ lọc trung bình ngay lập tức,
        nhờ đó GUI luôn hiển thị đúng thời gian thực mà không bị tồn đọng hàng đợi!
        """
        port_name = self.port_combo.get().strip()
        try:
            self.lbl_conn_status.config(text=f"Đang mở {port_name} @ 115200...", fg="#ffd54f")
            self.serial_port = serial.Serial(port_name, baudrate=115200, timeout=0.2)
            self.serial_port.reset_input_buffer()
            self.lbl_conn_status.config(text=f"Đã kết nối {port_name} (Zero-Lag 4x4)", fg="#2ecc71")
        except Exception as e:
            self.lbl_conn_status.config(text=f"Lỗi mở {port_name}: {e}", fg="#ff5252")
            self.is_running = False
            self.root.after(0, lambda: self.btn_start.config(text="▶ BẮT ĐẦU ĐỌC DỮ LIỆU", bg="#2ecc71", fg="black"))
            return

        rx_partial = ""
        while self.is_running and self.conn_mode.get() == "SERIAL":
            try:
                waiting = self.serial_port.in_waiting
                chunk = self.serial_port.read(waiting if waiting > 0 else 1)
                if not chunk:
                    continue
                rx_partial += chunk.decode("utf-8", errors="ignore")
                if "\n" in rx_partial:
                    lines = rx_partial.split("\n")
                    rx_partial = lines[-1]
                    # Nếu có quá nhiều dòng bị ứ (> 15 dòng), chỉ lấy 15 dòng mới nhất để nạp bộ lọc
                    recent_lines = lines[:-1][-15:]
                    for ln in recent_lines:
                        if "TOF_DATA," in ln:
                            idx = ln.find("TOF_DATA,")
                            self._parse_line(ln[idx:])
            except Exception as e:
                self.lbl_conn_status.config(text=f"Mất kết nối Serial: {e}", fg="#ff5252")
                break

        if self.serial_port and self.serial_port.is_open:
            try:
                self.serial_port.close()
            except Exception:
                pass

    def _simulation_worker(self):
        self.lbl_conn_status.config(text="Đang chạy Mô phỏng 4x4 (10 Hz + Lọc Trung Bình)", fg="#00e5ff")
        t = 0.0
        while self.is_running and self.conn_mode.get() == "SIM":
            d1_mm = 750.0 + 670.0 * math.sin(t * 1.1)
            d2_mm = 750.0 + 670.0 * math.cos(t * 0.9)

            cx = 1.5 + 1.2 * math.cos(t * 0.8)
            cy = 1.5 + 1.2 * math.sin(t * 0.8)
            center_dist_mm = 650.0 + 550.0 * math.sin(t * 1.3)

            mat_mm = []
            for r in range(MATRIX_DIM):
                for c in range(MATRIX_DIM):
                    dist_from_blob = math.hypot(r - cy, c - cx)
                    zone_mm = center_dist_mm + dist_from_blob * 350.0 + np.random.normal(0, 20.0)
                    mat_mm.append(int(np.clip(zone_mm, 50, 2500)))

            sim_packet = f"TOF_DATA,{int(d1_mm)},{int(d2_mm)}," + ",".join(map(str, mat_mm))
            self._parse_line(sim_packet)

            t += 0.1
            time.sleep(0.1)

    def _update_bar_gauge(self, canvas, dist_cm):
        canvas.delete("all")
        w = max(canvas.winfo_width(), 280)
        h = 22
        color = distance_cm_to_hex(dist_cm)
        ratio = 1.0 - float(np.clip(dist_cm / MAX_DISPLAY_CM, 0.0, 1.0))
        fill_w = max(int(w * ratio), 6)
        canvas.create_rectangle(0, 0, fill_w, h, fill=color, outline="")
        thresh_x = int(w * (1.0 - DANGER_THRESHOLD_CM / MAX_DISPLAY_CM))
        canvas.create_line(thresh_x, 0, thresh_x, h, fill="#ff1744", width=2)

    def _gui_update_loop(self):
        if self._frame_dirty:
            self._frame_dirty = False
            self._blink_state = not self._blink_state

            d1 = self.l0x1_cm
            d2 = self.l0x2_cm
            mat = self.l5cx_matrix_cm
            # Phân loại từng ô theo hàng: vực (hàng dưới cùng), bỏ qua (hàng 2 từ dưới), vật cản (2 hàng trên)
            cliff_cells = [c for c in range(MATRIX_DIM)
                           if mat[ROW_CLIFF, c] > CLIFF_THRESHOLD_CM]
            stop_cells = [(r, c) for r in ROWS_OBSTACLE for c in range(MATRIX_DIM)
                          if 0 <= mat[r, c] < OBSTACLE_THRESHOLD_CM]
            obst_vals = mat[list(ROWS_OBSTACLE), :]
            obst_valid = obst_vals[obst_vals >= 0]
            if obst_valid.size > 0:
                min_mat_cm = float(np.min(obst_valid))
                flat_idx = int(np.argmin(np.where(obst_vals >= 0, obst_vals, 99999.0)))
                min_idx = ROWS_OBSTACLE[0] * MATRIX_DIM + flat_idx
            else:
                min_mat_cm = -1.0
                min_idx = 0

            # Cập nhật VL53L0X #1 (Trực tiếp)
            if d1 < 0:
                self.lbl_l0x1_val.config(text="N/A (Offline)", fg="#9e9e9e")
                self.lbl_l0x1_alert.config(text="CHƯA KẾT NỐI", bg="#424242", fg="white")
            else:
                c1_hex = distance_cm_to_hex(d1)
                self.lbl_l0x1_val.config(text=f"{d1:5.1f} cm ({int(round(d1 * 10))} mm)", fg=c1_hex)
                self._update_bar_gauge(self.canvas_bar1, d1)
                if d1 < DANGER_THRESHOLD_CM:
                    self.lbl_l0x1_alert.config(text="🛑 VẬT CẢN - DỪNG! (< 10 cm)", bg="#d50000", fg="white")
                else:
                    self.lbl_l0x1_alert.config(text="AN TOÀN (>= 10 cm)", bg="#1b5e20", fg="white")

            # Cập nhật VL53L0X #2 (Trực tiếp)
            if d2 < 0:
                self.lbl_l0x2_val.config(text="N/A (Offline)", fg="#9e9e9e")
                self.lbl_l0x2_alert.config(text="CHƯA KẾT NỐI", bg="#424242", fg="white")
            else:
                c2_hex = distance_cm_to_hex(d2)
                self.lbl_l0x2_val.config(text=f"{d2:5.1f} cm ({int(round(d2 * 10))} mm)", fg=c2_hex)
                self._update_bar_gauge(self.canvas_bar2, d2)
                if d2 < DANGER_THRESHOLD_CM:
                    self.lbl_l0x2_alert.config(text="🛑 VẬT CẢN - DỪNG! (< 10 cm)", bg="#d50000", fg="white")
                else:
                    self.lbl_l0x2_alert.config(text="AN TOÀN (>= 10 cm)", bg="#1b5e20", fg="white")

            # Cập nhật trạng thái ma trận VL53L5CX: vật cản (2 hàng trên) + vực (hàng dưới cùng)
            if min_mat_cm < 0 and not cliff_cells:
                self.lbl_l5cx_min_val.config(text="N/A (Offline)", fg="#9e9e9e")
                self.lbl_l5cx_alert.config(text="CHƯA KẾT NỐI", bg="#424242", fg="white")
            else:
                cmin_hex = distance_cm_to_hex(min_mat_cm) if min_mat_cm >= 0 else "#9e9e9e"
                self.lbl_l5cx_min_val.config(
                    text=f"Vật cản gần nhất: {min_mat_cm:5.1f} cm (Z{min_idx})", fg=cmin_hex)
                if stop_cells:
                    self.lbl_l5cx_alert.config(
                        text=f"🛑 VẬT CẢN - DỪNG! ({len(stop_cells)} ô < 10 cm)", bg="#d50000", fg="white")
                elif cliff_cells:
                    self.lbl_l5cx_alert.config(
                        text=f"⚠ PHÁT HIỆN VỰC! ({len(cliff_cells)} ô hàng dưới > 15 cm)", bg="#e65100", fg="white")
                else:
                    self.lbl_l5cx_alert.config(text="MA TRẬN AN TOÀN", bg="#1b5e20", fg="white")

            # Cập nhật Banner cảnh báo tổng (DỪNG ưu tiên hơn VỰC)
            any_stop = ((0 <= d1 < DANGER_THRESHOLD_CM) or
                        (0 <= d2 < DANGER_THRESHOLD_CM) or
                        bool(stop_cells))
            summary = f"L0X#1: {d1:.1f}cm | L0X#2: {d2:.1f}cm | L5CX vật cản min: {min_mat_cm:.1f}cm"
            if any_stop:
                bg_alert = "#d50000" if self._blink_state else "#8e0000"
                self.banner_frame.config(bg=bg_alert)
                self.lbl_banner.config(bg=bg_alert, text=f"🛑 VẬT CẢN QUÁ GẦN - DỪNG LẠI! | {summary}")
            elif cliff_cells:
                bg_alert = "#ef6c00" if self._blink_state else "#bf360c"
                self.banner_frame.config(bg=bg_alert)
                self.lbl_banner.config(bg=bg_alert, text=f"⚠ CẢNH BÁO VỰC PHÍA TRƯỚC! | {summary}")
            else:
                self.banner_frame.config(bg="#1b5e20")
                self.lbl_banner.config(bg="#1b5e20", text=f"✔ AN TOÀN | {summary}")

            # Cập nhật Heatmap 4x4 của VL53L5CX (chỉ set_text khi chuỗi thay đổi để tối ưu tốc độ render)
            display_mat = np.where(mat >= 0, mat, MAX_DISPLAY_CM)
            display_mat[ROW_IGNORED, :] = MAX_DISPLAY_CM          # hàng bỏ qua: nền trung tính
            for c in cliff_cells:
                display_mat[ROW_CLIFF, c] = 0.0                    # ô vực: tô đỏ
            self.im.set_data(display_mat)
            for r in range(MATRIX_DIM):
                for c in range(MATRIX_DIM):
                    zone_id = r * MATRIX_DIM + c
                    val_cm = mat[r, c]
                    if r == ROW_IGNORED:
                        new_str = f"Z{zone_id}\nBỏ qua"
                        new_col = "#9e9e9e"
                    elif val_cm < 0:
                        new_str = f"Z{zone_id}\nN/A"
                        new_col = "#bdbdbd"
                    elif r == ROW_CLIFF and val_cm > CLIFF_THRESHOLD_CM:
                        new_str = f"⚠ VỰC\n{val_cm:.1f} cm"
                        new_col = "#ffff00"
                    elif r in ROWS_OBSTACLE and val_cm < OBSTACLE_THRESHOLD_CM:
                        new_str = f"🛑 DỪNG\n{val_cm:.1f} cm"
                        new_col = "#ffff00"
                    else:
                        new_str = f"Z{zone_id}\n{val_cm:.1f} cm"
                        new_col = "black" if 35.0 <= val_cm <= 145.0 else "white"

                    if new_str != self._prev_cell_str[r][c]:
                        self._prev_cell_str[r][c] = new_str
                        txt_obj = self.cell_texts[r][c]
                        txt_obj.set_text(new_str)
                        txt_obj.set_color(new_col)

            self.canvas_plot.draw_idle()

        self.root.after(100, self._gui_update_loop)


def run_self_test():
    """Kiểm thử tự động bộ lọc trung bình 4x4, khử nhiễu góc và cảnh báo nguy hiểm < 20cm."""
    print("[SELF-TEST] Kiểm tra Bộ lọc Trung bình 12 mẫu + Khử nhiễu 4 góc 4x4...")
    fb = MovingAverageFilterBank(window_size=12)
    base_mat = np.full((4, 4), 50.0)
    # Giả lập ô góc (0,0) bị nhảy vọt nhiễu lên 130 cm trong khi vùng tâm là 50 cm
    noisy_mat = base_mat.copy()
    noisy_mat[0, 0] = 130.0
    for _ in range(12):
        d1, d2, smooth_mat = fb.update(15.0, 85.0, noisy_mat)

    print(f"  - Ô góc Z0 sau khi khử nhiễu góc & lọc TB: {smooth_mat[0, 0]:.1f} cm (so với gốc 130.0 cm)")
    assert smooth_mat[0, 0] < 95.0, "Bộ ổn định ô góc phải kéo giá trị nhiễu ở góc về gần vùng tâm!"
    print("[SELF-TEST] PASSED!")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ToF Visualizer (2x VL53L0X + 1x VL53L5CX 4x4)")
    parser.add_argument("--self-test", action="store_true", help="Chạy kiểm thử tự động")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
    else:
        import tkinter as tk
        root = tk.Tk()
        app = ToFSensorVisualizerApp(root)
        root.mainloop()
