APP_VERSION ?= 5
IMAGE := app-$(APP_VERSION)
SCRIPT := app.ld
SOURCES := main.c can.c encoder.c motor.c
CPPFLAGS += -DAPP_VERSION=$(APP_VERSION)
include ../shared/build.mk
