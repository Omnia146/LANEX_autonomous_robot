# Plain arm-none-eabi-gcc build (alternative to PlatformIO), Nucleo-F401RE.
#   make cmsis    once: fetch the CMSIS headers/startup from STMicroelectronics on GitHub into .cmsis/
#   make          build build/motor_bench.elf/.bin
#   make flash    flash with st-flash (stlink-tools) through the Nucleo's ST-LINK
#   make test     host unit test of the speed math (gcc)
CMSIS_DIR   ?= .cmsis
CMSIS_DEV   := $(CMSIS_DIR)/cmsis_device_f4
CMSIS_CORE  := $(CMSIS_DIR)/cmsis_core/CMSIS/Core/Include
DEVICE      ?= STM32F401xE
STARTUP     ?= $(CMSIS_DEV)/Source/Templates/gcc/startup_stm32f401xe.s
LDSCRIPT    ?= stm32f401re.ld

CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size
ARCH    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  := $(ARCH) -O2 -g -std=c11 -Wall -Wextra -ffunction-sections -fdata-sections \
           -D$(DEVICE) -Iinclude -I$(CMSIS_CORE) -I$(CMSIS_DEV)/Include
LDFLAGS := $(ARCH) -T$(LDSCRIPT) --specs=nano.specs -Wl,--gc-sections \
           -Wl,-Map=build/motor_bench.map

SRCS := src/main.c src/hw.c src/syscalls.c $(CMSIS_DEV)/Source/Templates/system_stm32f4xx.c
OBJS := $(patsubst %.c,build/%.o,$(notdir $(SRCS))) build/startup.o

all: build/motor_bench.bin

build/%.o: src/%.c include/*.h | build
	$(CC) $(CFLAGS) -c $< -o $@
build/system_stm32f4xx.o: $(CMSIS_DEV)/Source/Templates/system_stm32f4xx.c | build
	$(CC) $(CFLAGS) -c $< -o $@
build/startup.o: $(STARTUP) | build
	$(CC) $(ARCH) -c $< -o $@
build/motor_bench.elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@
build/motor_bench.bin: build/motor_bench.elf
	$(OBJCOPY) -O binary $< $@
build:
	mkdir -p build

cmsis:
	mkdir -p $(CMSIS_DIR)
	test -d $(CMSIS_DEV) || git clone --depth 1 https://github.com/STMicroelectronics/cmsis_device_f4 $(CMSIS_DEV)
	test -d $(CMSIS_DIR)/cmsis_core || git clone --depth 1 https://github.com/STMicroelectronics/cmsis_core $(CMSIS_DIR)/cmsis_core

flash: build/motor_bench.bin
	st-flash --reset write $< 0x08000000

test:
	mkdir -p build
	gcc -std=c11 -Wall -Wextra -Iinclude test/test_speed.c -o build/test_speed -lm
	./build/test_speed

clean:
	rm -rf build

.PHONY: all cmsis flash test clean
