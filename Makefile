CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size
PYTHON  := python3

CPU_FLAGS := -mcpu=cortex-m3 -mthumb
OPT_FLAGS ?= -O1
COMMON_CFLAGS := $(CPU_FLAGS) $(OPT_FLAGS) -std=c99 -ffunction-sections -fdata-sections -fno-common
APP_WARN      := -Wall -Wextra -Werror
LIB_WARN      := -Wall -Wno-unused-parameter -Wno-unused-but-set-variable
AS_FLAGS      := $(CPU_FLAGS) -x assembler-with-cpp
LDFLAGS       := $(CPU_FLAGS) -T gcc/stm32f103c8.ld -Wl,--gc-sections --specs=nano.specs

CPLUS_RT_TARGET    := Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus
CPLUS_BENCH_TARGET := Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus
R3V45_RT_TARGET    := Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10R3V45
R3V45_BENCH_TARGET := Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10R3V45

G_APP_SRCS := \
	Gateway/USER/main.c \
	Gateway/USER/stm32f10x_it.c \
	Gateway/APP/control_round.c \
	Gateway/APP/gateway.c \
	Gateway/APP/session.c \
	Gateway/HARDWARE/BOARD/board.c \
	Gateway/HARDWARE/SPI2_P2/spi2_p2.c \
	Gateway/HARDWARE/SPI1_M/spi1_m.c \
	Gateway/HARDWARE/TIME/timebase.c \
	Gateway/HARDWARE/USART1_DEBUG/usart1_debug.c \
	Gateway/HARDWARE/USART2_P1/usart2_p1.c \
	Gateway/PROTOCOL/hardware_links.c \
	Gateway/PROTOCOL/p1_link.c \
	Gateway/PROTOCOL/session_wire.c \
	Gateway/PROTOCOL/wire.c \
	Gateway/PROTOCOL/wire_identity.c \
	Gateway/PROTOCOL/wire_self_test.c \
	Gateway/MATERIAL/dealer.c \
	Gateway/MATERIAL/field.c \
	Gateway/MATERIAL/refill.c \
	Gateway/DIAGNOSTICS/records.c \
	Gateway/TEST/dealer_test.c \
	Gateway/TEST/public_replay.c \
	Gateway/TEST/three_board_test.c \
	Gateway/TEST/uart_link_test.c \
	Gateway/MOTOR/motor_test.c \
	Gateway/MOTOR/dz_trim.c \
	motor/REMOTE/motor_wire.c \
	gcc/core_cm3_gcc.c

G_R3_EXTRA_SRCS := \
	Common/r3_v45_common.c \
	Gateway/APP/r3_v45_gateway.c

G_LIB_SRCS := \
	Gateway/USER/system_stm32f10x.c \
	Gateway/STM32F10x_FWLib/src/misc.c \
	Gateway/STM32F10x_FWLib/src/stm32f10x_dma.c \
	Gateway/STM32F10x_FWLib/src/stm32f10x_gpio.c \
	Gateway/STM32F10x_FWLib/src/stm32f10x_rcc.c \
	Gateway/STM32F10x_FWLib/src/stm32f10x_spi.c \
	Gateway/STM32F10x_FWLib/src/stm32f10x_usart.c

G_ASM_SRCS := \
	gcc/startup_stm32f10x_md_gcc.S \
	experiments/p25519/p25519_m3_gcc.S

G_INCS := \
	-ICommon \
	-IGateway/USER -IGateway/CONFIG -IGateway/APP -IGateway/PROTOCOL -IGateway/MATERIAL \
	-IGateway/DIAGNOSTICS -IGateway/TEST -IGateway/CORE -IGateway/HARDWARE/BOARD \
	-IGateway/HARDWARE/TIME -IGateway/HARDWARE/USART2_P1 -IGateway/HARDWARE/USART1_DEBUG \
	-IGateway/STM32F10x_FWLib/inc -IGateway/HARDWARE/SPI2_P2 -IGateway/HARDWARE/SPI1_M \
	-IGateway/MOTOR -Imotor/REMOTE

G_BASE_DEFS := \
	-DLIVE52_FAST_LINKS=7 -DLIVE52_RETRY=1 -DLIVE52_RECEIPT=1 -DLIVE52_COMPACT=1 \
	-DLIVE52_GUARD=1 -DLIVE52_SHARED_RETRY=1 -DLIVE52_MG1125=1 -DLIVE52_MG_GPIO10=1 \
	-DLIVE52_CPLUS=1 -DUSE_STDPERIPH_DRIVER -DSTM32F10X_MD -DGW_ENABLE_MOTOR_SPI=1 \
	-DTHREE_BOARD_LONG_RUN=1 -DMR_LONG_RUN=1 -DTHREE_BOARD_IP570=1 \
	-DTHREE_BOARD_IP570_SHADOW=1 -DTHREE_BOARD_IP570_DRIVE=1 -DTHREE_BOARD_IP570_STATE3=1 \
	-DMR_INPUT_PUBLIC=0 -DGW_STATE3_FULL_TRACE=1 -DTHREE_BOARD_IP570_VENDOR_MATCH=8 \
	-DIP570_PUBLIC_CORRECTION_TEST_SEED=1 -DGW_PREFILL_STOCK=2 -DGW_LIVE_REFILL_TRACE=1

PEER_COMMON_APP_SRCS := \
	Common/field.c \
	Common/wire.c \
	Common/wire_self_test.c \
	Common/wire_identity.c \
	Common/secure_compute.c \
	Common/round_runtime.c \
	Common/material_pool.c \
	Common/p2_client.c \
	Common/test_records.c \
	Platform/board_transport.c \
	Platform/peer_board.c \
	Platform/peer_export.c \
	Platform/peer_service.c \
	Platform/peer_spi2.c \
	Gateway/PROTOCOL/p1_link.c \
	Gateway/PROTOCOL/session_wire.c \
	gcc/core_cm3_gcc.c

PEER_R3_EXTRA_SRCS := \
	Common/r3_v45_common.c \
	Common/r3_v45_peer.c

P1_APP_SRCS := \
	P1/Source/board.c P1/Source/main.c P1/Source/oled.c P1/Source/oled_graphics.c P1/Source/stm32f10x_it.c \
	Gateway/HARDWARE/USART2_P1/usart2_p1.c \
	$(PEER_COMMON_APP_SRCS)

P1_LIB_SRCS := \
	P1/Libraries/CMSIS/system_stm32f10x.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/misc.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_dma.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_gpio.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_i2c.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_rcc.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_spi.c \
	P1/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c

P1_ASM_SRCS := \
	gcc/startup_stm32f10x_md_gcc.S \
	experiments/p25519/p25519_m3_gcc.S

P1_INCS := \
	-IP1/Include -ICommon -IPlatform -IP1/Libraries/CMSIS \
	-IP1/Libraries/STM32F10x_StdPeriph_Driver/inc \
	-IGateway/PROTOCOL -IGateway/HARDWARE/USART2_P1 -IGateway/CONFIG

P2_APP_SRCS := \
	P2/Source/board.c P2/Source/main.c P2/Source/oled.c P2/Source/oled_graphics.c P2/Source/stm32f10x_it.c \
	$(PEER_COMMON_APP_SRCS)

P2_LIB_SRCS := \
	P2/Libraries/CMSIS/system_stm32f10x.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/misc.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_dma.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_gpio.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_i2c.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_rcc.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_spi.c \
	P2/Libraries/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c

P2_ASM_SRCS := \
	gcc/startup_stm32f10x_md_gcc.S \
	experiments/p25519/p25519_m3_gcc.S

P2_INCS := \
	-IP2/Include -ICommon -IPlatform -IP2/Libraries/CMSIS \
	-IP2/Libraries/STM32F10x_StdPeriph_Driver/inc \
	-IGateway/PROTOCOL -IGateway/HARDWARE/USART2_P1 -IGateway/CONFIG

PEER_BASE_DEFS := \
	-DLIVE52_FAST_LINKS=7 -DLIVE52_RETRY=1 -DLIVE52_RECEIPT=1 -DLIVE52_COMPACT=1 \
	-DLIVE52_CPLUS=1 -DUSE_STDPERIPH_DRIVER -DSTM32F10X_MD \
	-DTHREE_BOARD_LONG_RUN=1 -DTHREE_BOARD_IP570=1 -DTHREE_BOARD_IP570_SHADOW=1 \
	-DTHREE_BOARD_IP570_DRIVE=1 -DTHREE_BOARD_IP570_STATE3=1 \
	-DTHREE_BOARD_IP570_VENDOR_MATCH=8 -DIP570_PUBLIC_CORRECTION_TEST_SEED=1

.PHONY: all cplus cplus-rt cplus-bench r3-v45 r3-v45-rt r3-v45-bench test-cplus receipt-inc r3-v45-fixture clean

all: cplus r3-v45

receipt-inc:
	$(PYTHON) tools/package_gcc.py --prepare-receipt

r3-v45-fixture:
	$(PYTHON) tools/live52_r3_v45_fixture.py

define BUILD_BOARD_TEMPLATE
# $(1)=board (G|P1|P2), $(2)=folder (Gateway|P1|P2), $(3)=target, $(4)=extra_defs, $(5)=extra_srcs
$(2)_$(3)_OBJDIR := $(2)/Build/$(3)/obj
$(2)_$(3)_APP_OBJS := $$(patsubst %.c,$$($(2)_$(3)_OBJDIR)/%.o,$$($(1)_APP_SRCS) $(5))
$(2)_$(3)_LIB_OBJS := $$(patsubst %.c,$$($(2)_$(3)_OBJDIR)/%.o,$$($(1)_LIB_SRCS))
$(2)_$(3)_ASM_OBJS := $$(patsubst %.S,$$($(2)_$(3)_OBJDIR)/%.o,$$($(1)_ASM_SRCS))
$(2)_$(3)_ELF := $(2)/Build/$(3)/$(1).elf
$(2)_$(3)_HEX := $(2)/Build/$(3)/$(1).hex
$(2)_$(3)_MAP := $(2)/Build/$(3)/$(1).map

$$($(2)_$(3)_APP_OBJS): $$($(2)_$(3)_OBJDIR)/%.o: %.c | receipt-inc r3-v45-fixture
	@mkdir -p $$(dir $$@)
	$(CC) $(COMMON_CFLAGS) $(APP_WARN) $$($(1)_INCS) $$(if $$(filter G,$(1)),$(G_BASE_DEFS),$(PEER_BASE_DEFS)) $(4) -c $$< -o $$@

$$($(2)_$(3)_LIB_OBJS): $$($(2)_$(3)_OBJDIR)/%.o: %.c | receipt-inc r3-v45-fixture
	@mkdir -p $$(dir $$@)
	$(CC) $(COMMON_CFLAGS) $(LIB_WARN) $$($(1)_INCS) $$(if $$(filter G,$(1)),$(G_BASE_DEFS),$(PEER_BASE_DEFS)) $(4) -c $$< -o $$@

$$($(2)_$(3)_ASM_OBJS): $$($(2)_$(3)_OBJDIR)/%.o: %.S
	@mkdir -p $$(dir $$@)
	$(CC) $(AS_FLAGS) -c $$< -o $$@

$$($(2)_$(3)_ELF): $$($(2)_$(3)_APP_OBJS) $$($(2)_$(3)_LIB_OBJS) $$($(2)_$(3)_ASM_OBJS) gcc/stm32f103c8.ld
	@mkdir -p $$(dir $$@)
	$(CC) $$($(2)_$(3)_APP_OBJS) $$($(2)_$(3)_LIB_OBJS) $$($(2)_$(3)_ASM_OBJS) $(LDFLAGS) -Wl,-Map=$$($(2)_$(3)_MAP) -o $$@

$$($(2)_$(3)_HEX): $$($(2)_$(3)_ELF)
	$(OBJCOPY) -O ihex $$< $$@
endef

$(eval $(call BUILD_BOARD_TEMPLATE,G,Gateway,$(CPLUS_RT_TARGET),-DLIVE52_BENCH=0,))
$(eval $(call BUILD_BOARD_TEMPLATE,P1,P1,$(CPLUS_RT_TARGET),-DLIVE52_BENCH=0,))
$(eval $(call BUILD_BOARD_TEMPLATE,P2,P2,$(CPLUS_RT_TARGET),-DLIVE52_BENCH=0,))

$(eval $(call BUILD_BOARD_TEMPLATE,G,Gateway,$(CPLUS_BENCH_TARGET),-DLIVE52_BENCH=1,))
$(eval $(call BUILD_BOARD_TEMPLATE,P1,P1,$(CPLUS_BENCH_TARGET),-DLIVE52_BENCH=1,))
$(eval $(call BUILD_BOARD_TEMPLATE,P2,P2,$(CPLUS_BENCH_TARGET),-DLIVE52_BENCH=1,))

$(eval $(call BUILD_BOARD_TEMPLATE,G,Gateway,$(R3V45_RT_TARGET),-DLIVE52_BENCH=0 -DLIVE52_R3_V45=1,$(G_R3_EXTRA_SRCS)))
$(eval $(call BUILD_BOARD_TEMPLATE,P1,P1,$(R3V45_RT_TARGET),-DLIVE52_BENCH=0 -DLIVE52_R3_V45=1,$(PEER_R3_EXTRA_SRCS)))
$(eval $(call BUILD_BOARD_TEMPLATE,P2,P2,$(R3V45_RT_TARGET),-DLIVE52_BENCH=0 -DLIVE52_R3_V45=1,$(PEER_R3_EXTRA_SRCS)))

$(eval $(call BUILD_BOARD_TEMPLATE,G,Gateway,$(R3V45_BENCH_TARGET),-DLIVE52_BENCH=1 -DLIVE52_R3_V45=1,$(G_R3_EXTRA_SRCS)))
$(eval $(call BUILD_BOARD_TEMPLATE,P1,P1,$(R3V45_BENCH_TARGET),-DLIVE52_BENCH=1 -DLIVE52_R3_V45=1,$(PEER_R3_EXTRA_SRCS)))
$(eval $(call BUILD_BOARD_TEMPLATE,P2,P2,$(R3V45_BENCH_TARGET),-DLIVE52_BENCH=1 -DLIVE52_R3_V45=1,$(PEER_R3_EXTRA_SRCS)))

cplus-rt: Gateway/Build/$(CPLUS_RT_TARGET)/G.hex P1/Build/$(CPLUS_RT_TARGET)/P1.hex P2/Build/$(CPLUS_RT_TARGET)/P2.hex
	$(PYTHON) tools/package_gcc.py --target $(CPLUS_RT_TARGET)

cplus-bench: Gateway/Build/$(CPLUS_BENCH_TARGET)/G.hex P1/Build/$(CPLUS_BENCH_TARGET)/P1.hex P2/Build/$(CPLUS_BENCH_TARGET)/P2.hex
	$(PYTHON) tools/package_gcc.py --target $(CPLUS_BENCH_TARGET) --bench

cplus: cplus-rt cplus-bench

r3-v45-rt: Gateway/Build/$(R3V45_RT_TARGET)/G.hex P1/Build/$(R3V45_RT_TARGET)/P1.hex P2/Build/$(R3V45_RT_TARGET)/P2.hex
	$(PYTHON) tools/package_gcc.py --target $(R3V45_RT_TARGET) --r3v45

r3-v45-bench: Gateway/Build/$(R3V45_BENCH_TARGET)/G.hex P1/Build/$(R3V45_BENCH_TARGET)/P1.hex P2/Build/$(R3V45_BENCH_TARGET)/P2.hex
	$(PYTHON) tools/package_gcc.py --target $(R3V45_BENCH_TARGET) --bench --r3v45

r3-v45: r3-v45-rt r3-v45-bench

test-cplus: cplus
	$(PYTHON) tests/check_live52_baseline.py
	$(PYTHON) tests/test_live52_cplus.py
	$(PYTHON) tests/test_live52_cplus.py --bench

clean:
	rm -rf Build/$(CPLUS_RT_TARGET) Build/$(CPLUS_BENCH_TARGET) \
	       Build/$(R3V45_RT_TARGET) Build/$(R3V45_BENCH_TARGET) \
	       Gateway/Build/$(CPLUS_RT_TARGET) Gateway/Build/$(CPLUS_BENCH_TARGET) \
	       Gateway/Build/$(R3V45_RT_TARGET) Gateway/Build/$(R3V45_BENCH_TARGET) \
	       P1/Build/$(CPLUS_RT_TARGET) P1/Build/$(CPLUS_BENCH_TARGET) \
	       P1/Build/$(R3V45_RT_TARGET) P1/Build/$(R3V45_BENCH_TARGET) \
	       P2/Build/$(CPLUS_RT_TARGET) P2/Build/$(CPLUS_BENCH_TARGET) \
	       P2/Build/$(R3V45_RT_TARGET) P2/Build/$(R3V45_BENCH_TARGET) \
	       Build/receipt Build/r3_v45

test-r3-v45: r3-v45
	$(PYTHON) tests/test_r3_v45_emu.py
	$(PYTHON) tests/test_r3_v45_emu.py --bench
