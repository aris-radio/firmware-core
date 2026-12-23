# Shared build rules. The board Makefile sets: PROJECT CPU MCU FAMILY LDSCRIPT HAL_MODULES DEFS CORE PROTO
CROSS     ?= arm-none-eabi-
CC         = $(CROSS)gcc
OUT        = bin/$(PROJECT)
DMCU       = $(shell echo $(MCU) | sed 's/stm32f\([0-9]*\)x\(.\)/STM32F\1x\2/' | awk '{print substr($$0,1,length($$0)-1) toupper(substr($$0,length($$0)))}')
SRC        = $(wildcard core/source/*.c) $(addprefix hal/source/$(FAMILY)_,$(addsuffix .c,$(HAL_MODULES))) \
             $(wildcard $(CORE)/source/*.c) $(CORE)/port/stm32/port_stm32.c $(filter-out %/lib_arisr.c,$(wildcard $(PROTO)/source/*.c)) \
             $(PROTO)/source/lib_arisr.c
STARTUP    = cmsis/device/source/startup_$(MCU).s
OBJ        = $(addprefix obj/,$(notdir $(SRC:.c=.o))) obj/startup.o
INC        = -Icmsis/include -Icmsis/device/include -Icore/include -Ihal/include -I$(CORE)/include -I$(PROTO)/include
ARCH       = -mthumb -mcpu=$(CPU)
CFLAGS     = -std=gnu11 -Os -g $(ARCH) $(INC) -D$(DMCU) -DUSE_HAL_DRIVER -DARISR_FW_VERSION='"$(VERSION:v%=%)"' $(DEFS) -Wall -Wextra -Wno-unused-parameter \
             -Wno-unused-const-variable -ffunction-sections -fdata-sections -fno-common -fstack-usage -MMD -MP
LDFLAGS    = $(ARCH) -T$(LDSCRIPT) -L$(CORE)/port/stm32 --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(OUT).map
VPATH      = $(sort $(dir $(SRC)))

all: check $(OUT).bin $(OUT).hex
check:
	@test -d "$(CORE)" -a -d "$(PROTO)" || { echo "Missing libraries: run ./lib/configure.sh"; exit 1; }
$(OUT).elf: $(OBJ) $(LDSCRIPT)
	@mkdir -p bin
	$(CC) $(OBJ) $(LDFLAGS) -o $@
	@$(CROSS)size $@
$(OUT).bin: $(OUT).elf
	$(CROSS)objcopy -O binary $< $@
$(OUT).hex: $(OUT).elf
	$(CROSS)objcopy -O ihex $< $@
obj/%.o: %.c
	@mkdir -p obj
	$(CC) $(CFLAGS) -c $< -o $@
obj/startup.o: $(STARTUP)
	@mkdir -p obj
	$(CC) $(ARCH) -c $< -o $@

# The .hex and the .bin never touch the configuration store. A mass erase does: provision the module again.
FLASH ?= swd
USB   ?= /dev/ttyUSB0
RATE  ?= 115200
flash: $(OUT).bin
ifeq ($(FLASH),uart)
	stm32flash -b $(RATE) -w $< -v -g 0x08000000 $(USB)
else ifeq ($(FLASH),usb)
	dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D $<
else ifeq ($(FLASH),swd)
	st-flash --reset write $< 0x08000000
else
	STM32_Programmer_CLI -c port=SWD -w $(OUT).hex -v -rst
endif

clean cleanall:
	rm -rf obj bin
.PHONY: all check flash clean cleanall
-include $(wildcard obj/*.d)
