# Shared build rules. The board Makefile sets: PROJECT VERSION CORE PROTO DEFS
CROSS     ?= arm-none-eabi-
CC         = $(CROSS)gcc
PYTHON    ?= python3
OUT        = bin/$(PROJECT)
START      = 0x26000
SRC        = $(wildcard $(CORE)/source/*.c) $(CORE)/port/nrf52/port_nrf52840.c $(wildcard $(PROTO)/source/*.c)
OBJ        = $(addprefix obj/,$(notdir $(SRC:.c=.o)))
ARCH       = -mthumb -mcpu=cortex-m4
CFLAGS     = -std=gnu11 -Os -g $(ARCH) -I$(CORE)/include -I$(PROTO)/include -DARISR_FW_VERSION='"$(VERSION:v%=%)"' $(DEFS) -Wall -Wextra \
             -ffunction-sections -fdata-sections -fno-common -MMD -MP
LDFLAGS    = $(ARCH) -T$(CORE)/port/nrf52/nrf52840.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-z,max-page-size=4096 -Wl,-Map=$(OUT).map
VPATH      = $(sort $(dir $(SRC)))

all: check $(OUT).hex $(OUT).uf2
check:
	@test -d "$(CORE)" -a -d "$(PROTO)" || { echo "Missing libraries: run ./lib/configure.sh"; exit 1; }
$(OUT).elf: $(OBJ) $(CORE)/port/nrf52/nrf52840.ld
	@mkdir -p bin
	$(CC) $(OBJ) $(LDFLAGS) -o $@
	@$(CROSS)size $@
$(OUT).bin: $(OUT).elf
	$(CROSS)objcopy -O binary $< $@
$(OUT).hex: $(OUT).elf
	$(CROSS)objcopy -O ihex $< $@
$(OUT).uf2: $(OUT).bin
	$(PYTHON) $(CORE)/port/nrf52/uf2.py $< $(START) $@
obj/%.o: %.c
	@mkdir -p obj
	$(CC) $(CFLAGS) -c $< -o $@

clean cleanall:
	rm -rf obj bin
.PHONY: all check clean cleanall
-include $(wildcard obj/*.d)
