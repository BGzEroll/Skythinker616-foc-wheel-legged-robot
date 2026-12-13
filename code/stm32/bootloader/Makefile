CROSS_COMPILE ?= arm-none-eabi-
BUILD_DIR ?= build
BOARD ?= modified
APP_VERSION ?= 4
OUT := $(BUILD_DIR)/$(BOARD)
CMSIS := ../../../资料/foc-wheel-legged-robot/stm32-foc/software/Drivers/CMSIS
CC := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size

CPU_FLAGS := -mcpu=cortex-m3 -mthumb
CPPFLAGS += -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32F1xx/Include -I. -I../../common
CFLAGS += -std=c11 -Os -g -Wall -Wextra -Werror -flto -ffreestanding -ffunction-sections -fdata-sections

.PHONY: all iap test-app
all: iap
iap: $(OUT)/iap.bin
test-app: $(OUT)/test-app-$(APP_VERSION).bin

$(OUT):
	mkdir -p $@

$(OUT)/iap.o: iap.c iap.h board.h ../../common/can_protocol.h | $(OUT)
	$(CC) $(CPPFLAGS) $(CPU_FLAGS) $(CFLAGS) -c $< -o $@

$(OUT)/startup.o: startup.S | $(OUT)
	$(CC) $(CPU_FLAGS) -g -c $< -o $@

$(OUT)/iap.elf: $(OUT)/startup.o $(OUT)/iap.o iap.ld
	$(CC) $(CPU_FLAGS) -flto -nostdlib -Wl,--gc-sections,-z,noexecstack,-Map,$(OUT)/iap.map -T iap.ld $(filter %.o,$^) -o $@
	$(SIZE) $@

$(OUT)/iap.bin: $(OUT)/iap.elf
	$(OBJCOPY) -O binary $< $@

ifeq ($(BOARD),original)
CPPFLAGS += -DORIGINAL_BOARD
endif

$(OUT)/test-app-$(APP_VERSION).elf: $(OUT)/startup.o test_app.c board.h iap.h ../../common/can_protocol.h iap.ld
	$(CC) $(CPU_FLAGS) $(CPPFLAGS) $(CFLAGS) -DAPP_VERSION=$(APP_VERSION) -nostdlib \
	    -Wl,--gc-sections,-z,noexecstack,--defsym=APP_BUILD=1,--defsym=VERSION_CODE=$(APP_VERSION) -T iap.ld $(OUT)/startup.o test_app.c -o $@
	$(SIZE) $@

$(OUT)/test-app-$(APP_VERSION).bin: $(OUT)/test-app-$(APP_VERSION).elf
	$(OBJCOPY) -O binary $< $@
