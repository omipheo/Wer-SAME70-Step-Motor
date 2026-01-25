BUILD = build
BIN = StepMotorSAME70Port

.PHONY: all directory clean size

CC = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE = arm-none-eabi-size

#	Keep this for compatibility on windows
ifeq ($(OS), Windows_NT)
  MKDIR = mkdir
  RM = rmdir /s /q
  RMFILE = del /q
  MKDIRFLAGS = 
else
  MKDIR = mkdir
  RM = rm -rf
  RMFILE = rm -f
  MKDIRFLAGS = -p
endif

CFLAGS += -W -Wall --std=gnu99 -g3 -O0
CFLAGS += -fno-diagnostics-show-caret
CFLAGS += -fdata-sections -ffunction-sections
CFLAGS += -funsigned-char -funsigned-bitfields
CFLAGS += -mcpu=cortex-m7 -mthumb
CFLAGS += -mfloat-abi=hard -mfpu=fpv5-d16
CFLAGS += -MD -MP -MT $(BUILD)/$(*F).o -MF $(BUILD)/$(@F).d

LDFLAGS += -mcpu=cortex-m7 -mthumb
LDFLAGS += -mfloat-abi=hard -mfpu=fpv5-d16
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -Wl,--script=linker-script/same70q21.ld

INCLUDES += \
  -Iinclude \
  -Iinc

SRCS += \
  startup-file/startup_same70.c \
  src/main.c \
  src/sys_init.c \
  src/uart.c \
  src/timer.c \
  src/cordic.c  \
  src/hx711_load_cell.c \
  src/stepper_control.c \
  src/encoder.c \
  src/switch.c \
  src/dm556t_driver.c

DEFINES += \
  -D__SAME70Q21__ \
  -DDONT_USE_CMSIS_INIT \
  -DF_CPU=150000000 # peripheral frequency

CFLAGS += $(INCLUDES) $(DEFINES)

OBJS = $(addprefix $(BUILD)/, $(notdir %/$(subst .c,.o, $(SRCS))))

all: directory $(BUILD)/$(BIN).elf $(BUILD)/$(BIN).hex $(BUILD)/$(BIN).bin size

$(BUILD)/$(BIN).elf: $(OBJS)
	@echo LD $@
	@$(CC) $(LDFLAGS) $(OBJS) $(LIBS) -o $@

$(BUILD)/$(BIN).hex: $(BUILD)/$(BIN).elf
	@echo OBJCOPY $@
	@$(OBJCOPY) -O ihex $^ $@

$(BUILD)/$(BIN).bin: $(BUILD)/$(BIN).elf
	@echo OBJCOPY $@
	@$(OBJCOPY) -O binary $^ $@

%.o:
	@echo CC $@
	@$(CC) $(CFLAGS) $(filter %/$(subst .o,.c,$(notdir $@)), $(SRCS)) -c -o $@

directory:
	@$(MKDIR) $(MKDIRFLAGS) $(BUILD)

size: $(BUILD)/$(BIN).elf
	@echo size:
	@$(SIZE) -t $^

flash: $(BUILD)/$(BIN).bin
	@echo Flashing to ATSAME70...
	openocd -f interface/cmsis-dap.cfg -f target/atsamv.cfg -c "program $(BUILD)/$(BIN).bin verify reset exit 0x00400000"

clean:
	@echo clean
	@-$(RM) $(BUILD)

-include $(wildcard $(BUILD)/*.d)

