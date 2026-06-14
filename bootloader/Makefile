# Project Name
PROJECT_NAME = dsy_bootloader

VERSION_MAJ=6
VERSION_MIN=5

# ──────────────────────────────────────────────────────────────────────
# Alchemy Lab V2 build configuration
#
# The V2 front-panel USB-C port is wired to the Seed2 DFM's external
# USB pins (PB14/PB15 = USB1 OTG_HS in FS mode), so DFU is served on
# the HS peripheral ("extdfu") by default. Build with
# DSY_DFU_USE_EXT_USB=0 to serve DFU on the Seed2 DFM's onboard
# micro-USB (PA11/PA12, "intdfu") for bench work instead. USB-drive
# firmware loading is only available in intdfu builds — the USB host
# stack needs the external pins.
DSY_DFU_USE_EXT_USB ?= 1

# Grace window (ms) before the bootloader jumps to the application.
# Pressing B3 (or the BOOT pin) inside the window latches DFU mode
# until the next reset.
DSY_BOOT_TIMEOUT_MS ?= 2000

ifeq ($(DSY_DFU_USE_EXT_USB),1)
USB_VARIANT = extdfu
else
USB_VARIANT = intdfu
endif

C_DEFS += -DDSY_DFU_USE_EXT_USB=$(DSY_DFU_USE_EXT_USB)
C_DEFS += -DDSY_BOOT_TIMEOUT_MS=$(DSY_BOOT_TIMEOUT_MS)

# Ad-hoc extra defines (e.g. custom USB descriptor strings — see README).
EXTRA_C_DEFS ?=
C_DEFS += $(EXTRA_C_DEFS)

TARGET_SUFFIX ?= -alchemyv2-$(USB_VARIANT)-$(DSY_BOOT_TIMEOUT_MS)ms

TARGET = dsy_bootloader_v$(VERSION_MAJ)_$(VERSION_MIN)$(TARGET_SUFFIX)

# See ci/build_release.sh for building the distributable variants.

# Sources
CPP_SOURCES = main.cpp \
$(wildcard ../shared/*.cpp)

USE_FATFS = 1

C_INCLUDES = -Isrc \
             -I../shared

C_SOURCES += \
../cube_dfu/Middlewares/ST/STM32_USB_Device_Library/Class/DFU/Src/usbd_dfu.c \
../cube_dfu/USB_DEVICE/App/usbd_desc.c

C_INCLUDES += \
-I. \
-I../cube_dfu/Middlewares/ST/STM32_USB_Device_Library/Class/DFU/Inc \
-I../cube_dfu/USB_DEVICE/App

LDSCRIPT = boot_linker.lds

# WARNING -- an opt of -O3 causes the jump to fail and makes USB connectivity unreliable
OPT = -Os
DEBUG=1

# Library Locations
LIBDAISY_DIR = ../libDaisy

# `make program-boot` flashes the freshly-built bootloader via the STM32
# ROM DFU (hold BOOT, then reset/power-on to enumerate as 0483:df11).
# Override libDaisy's default of the stale stock binary bundled under
# core/, and add a prereq so a clean tree builds first.
BOOT_BIN = build/$(TARGET).bin
program-boot: build/$(TARGET).bin

# Core location, and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
