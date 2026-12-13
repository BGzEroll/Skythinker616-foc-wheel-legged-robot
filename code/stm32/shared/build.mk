CROSS_COMPILE ?= arm-none-eabi-
BUILD_DIR ?= build
BOARD ?= modified
OUT := $(BUILD_DIR)/$(BOARD)
CMSIS := ../../../资料/foc-wheel-legged-robot/stm32-foc/software/Drivers/CMSIS
CC := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size
CPU_FLAGS := -mcpu=cortex-m3 -mthumb
CPPFLAGS += -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32F1xx/Include -I../shared -I../../common
CFLAGS += -std=c11 -Os -g -Wall -Wextra -Werror -flto -ffreestanding -ffunction-sections -fdata-sections
ifeq ($(BOARD),original)
IMAGE := original-pa4-$(IMAGE)
CPPFLAGS += -DORIGINAL_BOARD
endif

.PHONY: all
all: $(OUT)/$(IMAGE).bin

$(OUT)/$(IMAGE).elf: startup.S $(SOURCES) $(wildcard *.h ../shared/*.h) ../../common/can_protocol.h $(SCRIPT) Makefile ../shared/build.mk
	mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CPU_FLAGS) $(CFLAGS) -nostdlib -Wl,--gc-sections,-z,noexecstack,-Map,$(@:.elf=.map) -T $(SCRIPT) startup.S $(SOURCES) -o $@
	$(SIZE) $@

$(OUT)/$(IMAGE).bin: $(OUT)/$(IMAGE).elf
	$(OBJCOPY) -O binary $< $@
