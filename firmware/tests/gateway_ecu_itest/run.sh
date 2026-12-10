#!/bin/sh
# Bài thử tích hợp chạy trên máy tính (Linux/macOS/WSL, cần gcc + g++):
#   sh firmware/tests/gateway_ecu_itest/run.sh
# Ghép Gateway C++ thật (Node1_Gateway_3N.ino, với stub Arduino/WiFi/WebServer/TWAI) + ECU C thật
# (main.c, ecu.c, distance.c, motion.c, wheel_input.c, vehicle_encoder.c) + mô hình xe, nối qua bus
# CAN giả; Node 3 / Node 4 được giả lập (ToF, heartbeat, IMU 0x300/0x310). Gọi API web như trình duyệt.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
FW=$(cd "$HERE/../.." && pwd)
SRC=$FW/Node2_MainECU_S32K144/Sources
B=$(mktemp -d)
trap 'rm -rf "$B"' EXIT
mkdir -p "$B/Sources" "$B/inc"
cp -r "$SRC/App" "$SRC/Services" "$SRC/HAL" "$B/Sources/"
cp -r "$FW/Common" "$B/Sources/Common"
ln -s App "$B/Sources/APP"
cp "$FW/Common/can_messages.h" "$B/inc/CAN_Messages.h"
cp "$FW/tests/distance_sim/fake/"*.h "$B/inc/"
cp "$HERE/bridge.c" "$B/"
cp "$FW/Node1_Gateway_ESP32/Node1_Gateway_3N/Node1_Gateway_3N.ino" "$B/gw.inc"
cd "$B"
F="-std=gnu11 -O1 -Wall -Wextra -Wno-unused-parameter -I inc"
gcc $F -Dmain=ecu_main -c Sources/App/main.c -o main.o
for f in App/ecu App/distance App/motion Services/route HAL/wheel_input HAL/vehicle_encoder; do
  gcc $F -c "Sources/$f.c" -o "$(basename $f).o"
done
gcc $F -c bridge.c -o bridge.o
g++ -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -I "$HERE/stub" -I . -c "$HERE/itest.cpp" -o itest.o
g++ ./*.o -lm -o itest
./itest
