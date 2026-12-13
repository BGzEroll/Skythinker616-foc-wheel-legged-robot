CROSS_COMPILE ?= arm-none-eabi-
BUILD_DIR ?= build
CMSIS := ../../../资料/foc-wheel-legged-robot/stm32-foc/software/Drivers/CMSIS
CC := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size
CPU_FLAGS := -mcpu=cortex-m3 -mthumb
CPPFLAGS += -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32F1xx/Include -I../shared -I../../common
CFLAGS += -std=c11 -Os -g -Wall -Wextra -Werror -flto -ffreestanding -ffunction-sections -fdata-sections

.PHONY: all
all: $(BUILD_DIR)/$(IMAGE).bin

$(BUILD_DIR)/$(IMAGE).elf: startup.S $(SOURCES) $(wildcard *.h ../shared/*.h) $(wildcard ../../common/*.h) $(SCRIPT) Makefile ../shared/build.mk
	mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CPU_FLAGS) $(CFLAGS) -nostdlib -Wl,--gc-sections,-z,noexecstack,-Map,$(@:.elf=.map) -T $(SCRIPT) startup.S $(SOURCES) -o $@
	$(SIZE) $@

$(BUILD_DIR)/$(IMAGE).bin: $(BUILD_DIR)/$(IMAGE).elf
	$(OBJCOPY) -O binary $< $@
