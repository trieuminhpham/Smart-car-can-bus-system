Final_Project_Smart_Car/
├── docs/                                       # Tài liệu kiến trúc & tham khảo
│   ├── CAN_BUS_CAR_SYSTEM_DESIGN.md            # Đặc tả hệ thống & ma trận DBC 13 bản tin
│   ├── can_network_architecture.html           # Giao diện mô phỏng kiến trúc
│   ├── smart_car.dbc                           # File DBC chuẩn công nghiệp (dùng soi bus / sinh code)
│   └── reference/
│       └── Example_CAN_Driver/                 # Tách khỏi firmware/ để tránh trùng vector ngắt
│
├── firmware/
│   ├── Common/                                 # [SHARED CONTRACT] Cả 3 IDE trỏ Include Path tới đây
│   │   ├── can_messages.h                      # Đổi tên từ CAN_Messagea.h: ID, DLC, enum
│   │   └── can_codec.h / .c                    # Hàm Pack/Unpack payload chuẩn C99 cho 13 bản tin
│   │
│   ├── Node1_Gateway_ESP32/                    # -> Mở thư mục này bằng VS Code + PlatformIO
│   │   ├── platformio.ini                      # Khai báo build_flags = -I../Common
│   │   ├── data/                               # Web UI (HTML/CSS/JS) nạp SPIFFS/LittleFS
│   │   └── src/                                # main.cpp, twai_if.cpp, web_bridge.cpp
│   │
│   ├── Node2_MainECU_S32K144/                  # -> Mở thư mục này bằng S32 Design Studio
│   │   ├── .cproject / .project / *.mex        # File dự án & cấu hình Clock/Pins/FTM0 của S32DS
│   │   ├── Generated_Code/                     # Code sinh từ Config Tool (không thêm FlexCAN)
│   │   └── Sources/                            # Toàn bộ code tự viết của Node 2
│   │       ├── PTM_CAN_Driver/                 # Driver FlexCAN thanh ghi (ptmcan_driver.c/.h)
│   │       ├── HAL/                            # hal_motor_l298n.c/.h, hal_encoder.c/.h
│   │       ├── Services/                       # node2_can_if.c/.h, node2_safety.c/.h
│   │       └── App/                            # main.c, app_drive_sm.c, app_pid_cruise.c, app_virtual_map.c
│   │
│   ├── Node3_ADAS_STM32/                       # -> Mở thư mục này bằng STM32CubeIDE
│   │   ├── Node3_ADAS_STM32.ioc                # Cấu hình PB8/PB9 bxCAN, I2C1 ToF, PA4/PA5 XSHUT
│   │   ├── Core/                               # Code khung CubeMX
│   │   └── App_ADAS/                           # tof_vl53l0x.c, aeb_controller.c, bxcan_if.c
│   │
│   └── Node4_Cluster_STM32/                    # -> Mở thư mục này bằng STM32CubeIDE
│       ├── Node4_Cluster_STM32.ioc             # Cấu hình PB8/PB9 bxCAN, I2C2 LCD/IMU, PA0 ADC
│       ├── Core/                               # Code khung CubeMX
│       └── App_Cluster/                        # mpu6050_imu.c, lcd2004_dash.c, bcm_io.c, bxcan_if.c
│
└── .gitignore                                  # Chặn file build & file nhị phân nặng