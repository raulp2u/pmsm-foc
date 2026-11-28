CROSS_COMPILE ?= arm-none-eabi-
CC = $(CROSS_COMPILE)gcc
SIZE = $(CROSS_COMPILE)size
BUILD ?= build

CPU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
HAL := Drivers/STM32G4xx_HAL_Driver
CMSIS := Drivers/CMSIS
CPPFLAGS += -DSTM32G431xx -DUSE_HAL_DRIVER -DARM_MATH_CM4 \
            -ICore/Inc -I$(HAL)/Inc -I$(CMSIS)/Device/ST/STM32G4xx/Include \
            -I$(CMSIS)/Include -I$(CMSIS)/DSP/Include
CFLAGS += $(CPU_FLAGS) -std=gnu11 -O2 -g3 -Wall -Wextra -ffunction-sections -fdata-sections
LDFLAGS += $(CPU_FLAGS) -TSTM32G431CBUX_FLASH.ld -Wl,--gc-sections,-Map=$(BUILD)/pmsm-foc.map
LDLIBS += $(CMSIS)/Lib/GCC/libarm_cortexM4lf_math.a -lm
HAL_DRIVERS := adc adc_ex cortex dac dac_ex dma dma_ex exti flash flash_ex gpio \
               opamp opamp_ex pwr pwr_ex rcc rcc_ex tim tim_ex uart uart_ex
SOURCES := $(wildcard Core/Src/*.c) $(HAL)/Src/stm32g4xx_hal.c \
           $(foreach driver,$(HAL_DRIVERS),$(HAL)/Src/stm32g4xx_hal_$(driver).c)
OBJECTS := $(addprefix $(BUILD)/,$(SOURCES:.c=.o)) $(BUILD)/startup_stm32g431cbux.o

.PHONY: all
all: $(BUILD)/pmsm-foc.elf

$(BUILD)/pmsm-foc.elf: $(OBJECTS) STM32G431CBUX_FLASH.ld $(CMSIS)/Lib/GCC/libarm_cortexM4lf_math.a
	$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@
	$(SIZE) $@

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/startup_stm32g431cbux.o: Core/Startup/startup_stm32g431cbux.s
	@mkdir -p $(@D)
	$(CC) $(CPU_FLAGS) -c $< -o $@

-include $(OBJECTS:.o=.d)
