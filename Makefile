# Copyright (c) 2026, A64Core Contributors. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

LLVM_BIN ?= $(shell if [ -x /opt/homebrew/opt/llvm/bin/clang ]; then echo /opt/homebrew/opt/llvm/bin; else dirname "$$(command -v clang)"; fi)

CC      := $(LLVM_BIN)/clang
LD      := $(shell if [ -x $(LLVM_BIN)/ld.lld ]; then echo $(LLVM_BIN)/ld.lld; elif command -v ld.lld >/dev/null 2>&1; then command -v ld.lld; else echo /opt/homebrew/bin/ld.lld; fi)
OBJCOPY := $(LLVM_BIN)/llvm-objcopy
READELF := $(LLVM_BIN)/llvm-readelf
CF      := $(LLVM_BIN)/clang-format

BUILD_DIR := build
TARGET_ELF := $(BUILD_DIR)/A64CoreMonitor.elf
TARGET_BIN := $(BUILD_DIR)/A64CoreMonitor.bin

CFLAGS := \
	--target=aarch64-none-elf \
	-ffreestanding \
	-nostdlib \
	-nostdinc \
	-isystem $(shell $(CC) --target=aarch64-none-elf -print-file-name=include) \
	-fno-pic \
	-fno-pie \
	-mcmodel=small \
	-mgeneral-regs-only \
	-mstrict-align \
	-O2 \
	-Wall -Wextra -Werror \
	-Iinclude

ASFLAGS := \
	--target=aarch64-none-elf \
	-ffreestanding \
	-nostdlib \
	-Iinclude

LDFLAGS := \
	-T linker.ld \
	--gc-sections \
	-Map=$(BUILD_DIR)/A64CoreMonitor.map

ASM_SRCS := src/entry.S src/vectors.S src/simd_regs.S
C_SRCS   := src/uart.c src/smmu.c src/dwc3_dev.c src/usb_cdc.c src/gdb_stub.c src/gic.c src/sysreg.c src/gxf.c src/insn_emu.c src/el2_mmu.c src/stage2.c src/mmio.c src/smp.c src/trap.c src/el2_init.c
OBJS     := $(patsubst src/%.S,$(BUILD_DIR)/%.o,$(ASM_SRCS)) \
            $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(C_SRCS))
PIC_CHECK_OBJS := $(filter-out $(BUILD_DIR)/entry.o,$(OBJS))

.PHONY: all clean fmt fmt-check

all: $(TARGET_BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.S include/monitor_abi.h | $(BUILD_DIR)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: src/%.c include/monitor.h include/monitor_abi.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET_ELF): $(OBJS) linker.ld
	@if $(READELF) -r $(PIC_CHECK_OBJS) | grep -E "R_AARCH64_ABS(64|32|16)"; then \
	  echo "ERROR: non-PIC absolute relocation found in A64CoreMonitor objects!"; \
	  exit 1; \
	fi
	$(LD) $(LDFLAGS) $(OBJS) -o $@

$(TARGET_BIN): $(TARGET_ELF)
	$(OBJCOPY) -O binary $< $@
	@ls -lh $@

fmt:
	$(CF) -i include/*.h src/*.c

fmt-check:
	$(CF) --dry-run --Werror include/*.h src/*.c

clean:
	rm -rf $(BUILD_DIR)
