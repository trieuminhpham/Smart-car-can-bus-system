#!/bin/sh
# Test Node 3 trên máy tính (stub Arduino/TWAI/VL53): giữ số đo khi lỗi thoáng qua,
# tự khởi tạo lại cảm biến ToF khi lỗi kéo dài, không rò RAM khi cảm biến hỏng hẳn.
set -e
cd "$(dirname "$0")"
OUT=$(mktemp -d)
g++ -std=gnu++17 -Wall -Wno-unused-function -Wno-misleading-indentation -Wno-format-security \
    -Istub -I../../Node3_ADAS_ESP32/Node3_ADAS_Single -o "$OUT/test_recover" test_recover.cpp
"$OUT/test_recover"
