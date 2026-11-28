# Unit test chay tren PC (gcc / clang / zig cc). Khong can board.
#   make          -> bien dich + chay
#   make CC=clang

CC     ?= cc
APP     = ../App_Cluster
COMMON  = ../../Common
CFLAGS  = -std=c11 -Wall -Wextra -Wshadow -Wdouble-promotion -Werror -O1 -I$(APP) -I$(COMMON)

SRCS = test_main.c \
       $(COMMON)/can_codec.c \
       $(APP)/can_codec_ext.c \
       $(APP)/crash_detect.c \
       $(APP)/battery.c \
       $(APP)/heartbeat_monitor.c \
       $(APP)/imu_filter.c \
       $(APP)/lcd_fb.c \
       $(APP)/bcm_lights.c \
       $(APP)/vehicle_state.c \
       $(APP)/cluster_display.c

run: run_tests
	./run_tests

run_tests: $(SRCS) $(wildcard $(APP)/*.h) $(wildcard $(COMMON)/*.h)
	$(CC) $(CFLAGS) $(SRCS) -lm -o $@

clean:
	rm -f run_tests run_tests.exe

.PHONY: run clean
