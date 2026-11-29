# ==========================================================
# Rugged Monitoring Firmware - Host (WSL) & STM32 Build
# ==========================================================

TARGET = rm_firmware
TEST_TARGET = run_tests
PD_TARGET = pd_analyzer
BUILD_DIR = build

# Host C99 Toolchain
HOST_CC = gcc
HOST_CFLAGS = -std=c99 -Wall -Wextra -Werror -O2 -g -Iinc

HOST_FW_SOURCES = \
	main.c \
	src/app_rm_core.c \
	src/sample_ring.c \
	src/fault_det.c \
	src/median_filter.c \
	src/pt100.c \
	src/alarm_sm.c \
	src/modbus_ctx.c \
	hal/hal_wsl_mock.c

HOST_TEST_SOURCES = \
	test/test_main.c \
	test/test_rm_core.c \
	test/unity/unity.c \
	src/app_rm_core.c \
	src/sample_ring.c \
	src/fault_det.c \
	src/median_filter.c \
	src/pt100.c \
	src/alarm_sm.c \
	src/modbus_ctx.c \
	stretch/S1_partial_discharge/pd_proc.c \
	hal/hal_wsl_mock.c

# ARM GCC Toolchain (STM32CubeF4 NUCLEO-F401RE)
PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SZ = $(PREFIX)size

CUBE_DIR = third_party/STM32CubeF4
HAL_DIR = $(CUBE_DIR)/Drivers/STM32F4xx_HAL_Driver
CMSIS_DIR = $(CUBE_DIR)/Drivers/CMSIS
CMSIS_DEVICE_DIR = $(CMSIS_DIR)/Device/ST/STM32F4xx
STARTUP_DIR = $(CMSIS_DEVICE_DIR)/Source/Templates/gcc
TEMPLATE_INC_DIR = $(CUBE_DIR)/Projects/STM32F401RE-Nucleo/Templates/Inc
TEMPLATE_IDE_DIR = $(CUBE_DIR)/Projects/STM32F401RE-Nucleo/Templates/STM32CubeIDE

CPU = -mcpu=cortex-m4
MCU = $(CPU) -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

STM32_COMMON_FLAGS = $(MCU) -std=c99 -Wall -Wextra -g -O2 \
	-DUSE_HAL_DRIVER \
	-DSTM32F401xE \
	-Iinc \
	-I$(TEMPLATE_INC_DIR) \
	-I$(HAL_DIR)/Inc \
	-I$(CMSIS_DIR)/Include \
	-I$(CMSIS_DEVICE_DIR)/Include

STM32_APP_CFLAGS = $(STM32_COMMON_FLAGS) -Werror
STM32_CUBE_CFLAGS = $(STM32_COMMON_FLAGS)

LDSCRIPT = $(TEMPLATE_IDE_DIR)/STM32F401RETX_FLASH.ld
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

STM32_APP_SOURCES = \
	main.c \
	src/app_rm_core.c \
	src/sample_ring.c \
	src/fault_det.c \
	src/median_filter.c \
	src/pt100.c \
	src/alarm_sm.c \
	src/modbus_ctx.c \
	hal/hal_stm32.c

STM32_CUBE_SOURCES = \
	$(CMSIS_DEVICE_DIR)/Source/Templates/system_stm32f4xx.c \
	$(HAL_DIR)/Src/stm32f4xx_hal.c \
	$(HAL_DIR)/Src/stm32f4xx_hal_gpio.c \
	$(HAL_DIR)/Src/stm32f4xx_hal_rcc.c \
	$(HAL_DIR)/Src/stm32f4xx_hal_cortex.c

ASM_SOURCES = \
	$(STARTUP_DIR)/startup_stm32f401xe.s

STM32_APP_OBJS = $(addprefix $(BUILD_DIR)/stm32/, $(notdir $(STM32_APP_SOURCES:.c=.o)))
STM32_CUBE_OBJS = $(addprefix $(BUILD_DIR)/stm32/, $(notdir $(STM32_CUBE_SOURCES:.c=.o)))
STM32_ASM_OBJS = $(addprefix $(BUILD_DIR)/stm32/, $(notdir $(ASM_SOURCES:.s=.o)))
STM32_OBJECTS = $(STM32_APP_OBJS) $(STM32_CUBE_OBJS) $(STM32_ASM_OBJS)

vpath %.c $(sort $(dir $(STM32_APP_SOURCES) $(STM32_CUBE_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

.PHONY: all test pd fuzz stm32 clean

all: $(TARGET) $(TEST_TARGET) $(PD_TARGET)

$(TARGET): $(HOST_FW_SOURCES)
	$(HOST_CC) $(HOST_CFLAGS) $(HOST_FW_SOURCES) -o $@

$(TEST_TARGET): $(HOST_TEST_SOURCES)
	$(HOST_CC) $(HOST_CFLAGS) -Itest/unity -Istretch/S1_partial_discharge $(HOST_TEST_SOURCES) -o $@

$(PD_TARGET): stretch/S1_partial_discharge/pd_cli.c stretch/S1_partial_discharge/pd_proc.c
	$(HOST_CC) $(HOST_CFLAGS) -Istretch/S1_partial_discharge stretch/S1_partial_discharge/pd_cli.c stretch/S1_partial_discharge/pd_proc.c -o $@

test: $(TEST_TARGET)
	./$(TEST_TARGET)

pd: $(PD_TARGET)
	./$(PD_TARGET)

fuzz:
	mkdir -p $(BUILD_DIR)
	$(HOST_CC) -std=c99 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinc \
		stretch/S5_modbus_fuzz/fuzz_modbus.c src/app_rm_core.c src/sample_ring.c src/fault_det.c src/median_filter.c \
		src/pt100.c src/alarm_sm.c src/modbus_ctx.c hal/hal_wsl_mock.c -o $(BUILD_DIR)/fuzz_modbus
	./$(BUILD_DIR)/fuzz_modbus

stm32: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex

$(STM32_APP_OBJS): $(BUILD_DIR)/stm32/%.o: %.c | $(BUILD_DIR)/stm32
	@echo "[CC] $<"
	@$(CC) -c $(STM32_APP_CFLAGS) $< -o $@

$(STM32_CUBE_OBJS): $(BUILD_DIR)/stm32/%.o: %.c | $(BUILD_DIR)/stm32
	@echo "[CC] $<"
	@$(CC) -c $(STM32_CUBE_CFLAGS) $< -o $@

$(STM32_ASM_OBJS): $(BUILD_DIR)/stm32/%.o: %.s | $(BUILD_DIR)/stm32
	@echo "[AS] $<"
	@$(CC) -c $(STM32_CUBE_CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(STM32_OBJECTS)
	@echo "[LINK] $@"
	@$(CC) $(STM32_OBJECTS) $(LDFLAGS) -o $@
	@$(SZ) $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	@echo "[OBJCOPY BIN] $@"
	@$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	@echo "[OBJCOPY HEX] $@"
	@$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/stm32:
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR) $(TARGET) $(TEST_TARGET) $(PD_TARGET)
