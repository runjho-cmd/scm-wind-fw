TARGET = SCM-WIND_Ver7.056

CC = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE = arm-none-eabi-size

BUILD_DIR = build
SPL_DIR = Libraries

C_SOURCES = \
  main.c \
  uart.c \
  MCP3426_WDD.c \
  External_INT.c \
  stm32f10x_it.c \
  $(SPL_DIR)/CMSIS/CM3/CoreSupport/core_cm3.c \
  $(SPL_DIR)/CMSIS/CM3/DeviceSupport/ST/STM32F10x/system_stm32f10x.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/misc.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_rcc.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_gpio.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_tim.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_exti.c \
  $(SPL_DIR)/STM32F10x_StdPeriph_Driver/src/stm32f10x_flash.c

ASM_SOURCES = startup_stm32f10x_md.s

C_DEFS = -DUSE_STDPERIPH_DRIVER -DSTM32F10X_MD

C_INCLUDES = \
  -I. \
  -I$(SPL_DIR)/CMSIS/CM3/CoreSupport \
  -I$(SPL_DIR)/CMSIS/CM3/DeviceSupport/ST/STM32F10x \
  -I$(SPL_DIR)/STM32F10x_StdPeriph_Driver/inc

MCU = -mcpu=cortex-m3 -mthumb

CFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) -O0 -Wall -fdata-sections -ffunction-sections -std=gnu99
ASFLAGS = $(MCU) -x assembler-with-cpp
LDFLAGS = $(MCU) -specs=nano.specs -specs=nosys.specs -Tstm32f10x_md.ld -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections -lm

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(CC) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(OBJCOPY) -O binary -S $< $@

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)
