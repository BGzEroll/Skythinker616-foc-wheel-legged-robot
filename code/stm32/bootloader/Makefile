IMAGE := iap
SCRIPT := bootloader.ld
SOURCES := main.c can.c flash.c
CPPFLAGS += -DBOOT_VERSION=3
include ../shared/build.mk

.PHONY: iap
iap: all
