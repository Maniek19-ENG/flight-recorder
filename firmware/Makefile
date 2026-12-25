# make test   runs the firmware core on this PC against simulated chips
# make        builds build/fr1.elf and build/fr1.bin for the board (needs arm-none-eabi-gcc)
# make dfu    flashes over USB: hold BOOT0, press RESET, then run it (needs dfu-util)
CORE   := $(wildcard core/*.c)
WARN   := -std=c11 -Wall -Wextra -Wshadow -Wdouble-promotion -Werror
CROSS  ?= arm-none-eabi-
TFLAGS := -mcpu=cortex-m0 -mthumb -O2 -g -ffunction-sections -fdata-sections -DSTM32F072xB -Icore -Itarget -isystem vendor/cmsis -isystem vendor/st
TSRC   := $(CORE) $(wildcard target/*.c) vendor/st/system_stm32f0xx.c vendor/st/startup_stm32f072xb.s

all: build/fr1.bin

build/fr1.elf: $(TSRC) $(wildcard core/*.h target/*.h) target/STM32F072CB.ld
	mkdir -p build
	$(CROSS)gcc $(TFLAGS) $(WARN) $(TSRC) -T target/STM32F072CB.ld --specs=nano.specs --specs=nosys.specs \
		-Wl,--gc-sections -Wl,-Map=build/fr1.map -lm -o $@
	$(CROSS)size $@

build/fr1.bin: build/fr1.elf
	$(CROSS)objcopy -O binary $< $@

build/tests: $(CORE) $(wildcard core/*.h test/*.c test/*.h)
	mkdir -p build
	$(CC) -g -O2 $(WARN) -fsanitize=address,undefined -Icore $(CORE) $(wildcard test/*.c) -lm -o $@

test: build/tests
	./build/tests

dfu: build/fr1.bin
	dfu-util -a 0 -s 0x08000000:leave -D $<

clean:
	rm -rf build

.PHONY: all test dfu clean
