#!/bin/sh
# Mô phỏng Node 2 trên máy tính (Linux/macOS/WSL, cần gcc):
#   sh firmware/tests/distance_sim/run.sh        # chạy 15 kịch bản
#   sh firmware/tests/distance_sim/run.sh v      # in thêm log 0x151
# Biên dịch main.c, ecu.c, distance.c, wheel_input.c, vehicle_encoder.c THẬT với thanh ghi giả,
# bus CAN giả và mô hình xe (vùng chết motor, quán tính, encoder LM393 1 kênh 0,51 cm/xung).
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
cp "$HERE/fake/"*.h "$B/inc/"
cp "$HERE/sim.c" "$B/"
cd "$B"
F="-std=gnu11 -O1 -Wall -Wextra -Wno-unused-parameter -I inc"
sed -i 's/^static Ecu ecu;/static Ecu ecu; Ecu *sim_ecu=\&ecu;/' Sources/App/main.c
gcc $F -Dmain=ecu_main -c Sources/App/main.c -o main.o
for f in App/ecu App/distance App/motion Services/route HAL/wheel_input; do
  gcc $F -c "Sources/$f.c" -o "$(basename $f).o"
done
gcc $F -Wno-unused-variable -c Sources/HAL/vehicle_encoder.c -o vehicle_encoder.o
gcc $F -c sim.c -o sim.o
gcc ./*.o -lm -o sim
./sim "$@"
