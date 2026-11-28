##############################################################################
# Node 4 - Cluster / BCM / IMU (STM32F103C8T6)
#
#   make            -> build/Node4_Cluster.elf / .hex / .bin
#   make clean
#   make check-tests -> bien dich thu bo unit test bang ARM GCC (chi kiem tra cu phap)
#
# Can arm-none-eabi-gcc va make trong PATH (co san trong STM32CubeIDE:
#   <CubeIDE>/plugins/...gnu-tools-for-stm32.../tools/bin
#   <CubeIDE>/plugins/...externaltools.make.../tools/bin )
# hoac truyen GCC_PATH=... khi goi make.
##############################################################################

TARGET    = Node4_Cluster
BUILD_DIR = build
DEBUG    ?= 1
OPT      ?= -Og

ifdef GCC_PATH
PREFIX = $(GCC_PATH)/arm-none-eabi-
else
PREFIX = arm-none-eabi-
endif
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

HAL_DIR    = Drivers/STM32F1xx_HAL_Driver/Src
# firmware/Common - hop dong CAN dung chung ca nhom (can_messages.h, can_codec.c/.h)
COMMON_DIR = ../Common

C_SOURCES = \
  $(wildcard Core/Src/*.c) \
  $(wildcard App_Cluster/*.c) \
  $(COMMON_DIR)/can_codec.c \
  $(HAL_DIR)/stm32f1xx_hal.c \
  $(HAL_DIR)/stm32f1xx_hal_cortex.c \
  $(HAL_DIR)/stm32f1xx_hal_rcc.c \
  $(HAL_DIR)/stm32f1xx_hal_rcc_ex.c \
  $(HAL_DIR)/stm32f1xx_hal_gpio.c \
  $(HAL_DIR)/stm32f1xx_hal_gpio_ex.c \
  $(HAL_DIR)/stm32f1xx_hal_can.c \
  $(HAL_DIR)/stm32f1xx_hal_i2c.c \
  $(HAL_DIR)/stm32f1xx_hal_adc.c \
  $(HAL_DIR)/stm32f1xx_hal_adc_ex.c \
  $(HAL_DIR)/stm32f1xx_hal_dma.c \
  $(HAL_DIR)/stm32f1xx_hal_flash.c \
  $(HAL_DIR)/stm32f1xx_hal_flash_ex.c \
  $(HAL_DIR)/stm32f1xx_hal_pwr.c \
  $(HAL_DIR)/stm32f1xx_hal_exti.c \
  $(HAL_DIR)/stm32f1xx_hal_iwdg.c

ASM_SOURCES = Core/Startup/startup_stm32f103c8tx.s

MCU    = -mcpu=cortex-m3 -mthumb
C_DEFS = -DUSE_HAL_DRIVER -DSTM32F103xB

C_INCLUDES = \
  -ICore/Inc \
  -IApp_Cluster \
  -I$(COMMON_DIR) \
  -IDrivers/STM32F1xx_HAL_Driver/Inc \
  -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F1xx/Include \
  -IDrivers/CMSIS/Include

CFLAGS  = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -std=gnu11 -Wall \
          -fdata-sections -ffunction-sections -MMD -MP
ifeq ($(DEBUG), 1)
CFLAGS += -g3 -gdwarf-2
endif
ASFLAGS = $(MCU) $(OPT) -Wall

# Code Node 4 tu viet (App_Cluster/) bien dich voi canh bao nghiem ngat, coi canh bao la loi.
# Core/ (CubeMX sinh tu .ioc), firmware/Common va HAL cua ST chi dung -Wall.
STRICT_FLAGS = -Wextra -Wshadow -Wdouble-promotion -Wformat=2 -Wundef -Werror

LDSCRIPT = STM32F103C8TX_FLASH.ld
LIBS     = -lc -lm -lnosys
LDFLAGS  = $(MCU) -specs=nano.specs -specs=nosys.specs -T$(LDSCRIPT) $(LIBS) \
           -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections \
           -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

# File .o dat phang trong build/ (giong Makefile CubeMX sinh ra) -> duong dan ngan,
# tranh loi gioi han 260 ky tu cua Windows khi project nam trong thu muc sau.
OWN_SOURCES = $(filter App_Cluster/%,$(C_SOURCES))
OWN_OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(OWN_SOURCES:.c=.o)))
OBJECTS  = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

$(OWN_OBJECTS): EXTRA_CFLAGS = $(STRICT_FLAGS)

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $(EXTRA_CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	$(CP) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	$(CP) -O binary -S $< $@

# Bien dich thu unit test bang ARM GCC (khong chay duoc tren chip, chi bat loi cu phap / kieu)
TEST_SRCS = tests/test_main.c $(COMMON_DIR)/can_codec.c \
            $(addprefix App_Cluster/,can_codec_ext.c imu_filter.c crash_detect.c battery.c \
              heartbeat_monitor.c bcm_lights.c lcd_fb.c vehicle_state.c cluster_display.c)
check-tests:
	$(CC) $(MCU) -IApp_Cluster -I$(COMMON_DIR) -std=gnu11 -Wall $(STRICT_FLAGS) -fsyntax-only $(TEST_SRCS)
	@echo "Unit test bien dich OK (chay that tren PC: cd tests && make)"

clean:
	rm -rf $(BUILD_DIR)

-include $(OBJECTS:.o=.d)

.PHONY: all clean check-tests
