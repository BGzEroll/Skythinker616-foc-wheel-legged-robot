APP_VERSION ?= 1.7.0
# 主版本 6 位，次版本和修订号各 5 位。零留给引导模式。
VERSION_CODE := $(shell echo '$(APP_VERSION)' | awk -F. '\
    /^[0-9]+\.[0-9]+\.[0-9]+$$/ && $$1 < 64 && $$2 < 32 && $$3 < 32 \
    { print $$1 * 1024 + $$2 * 32 + $$3 }')
ifeq ($(filter-out 0,$(VERSION_CODE)),)
$(error APP_VERSION 应为 0.0.1 至 63.31.31，次版本和修订号最大为 31)
endif

IMAGE := app-$(APP_VERSION)
SCRIPT := app.ld
SOURCES := main.cpp can.cpp encoder.cpp motor.cpp
FTH ?= 0
TRACE ?= 0
BUILD_DIR ?= build$(if $(filter 1,$(TRACE)),/trace)$(if $(filter-out 0,$(FTH)),/fth-$(FTH))
CPPFLAGS += -DENCODER_TRACE=$(TRACE)
CPPFLAGS += -DAS5600_FTH=$(FTH) -DAPP_VERSION=$(VERSION_CODE)
include ../shared/build.mk
CC := $(CROSS_COMPILE)g++
CFLAGS := $(filter-out -std=c11 -Os -fdata-sections,$(CFLAGS)) -std=c++17 -O2 -fno-exceptions -fno-rtti -fstack-usage
