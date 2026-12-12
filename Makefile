#---------------------------------------------------------------------------------
# Gorilla Tag 3DS prototype - simple single-pass Makefile
# (devkitARM + libctru + citro3d).  Layout:
#     source/main.c            game
#     source/vshader.v.pica    vertex shader (assembled with picasso)
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(DEVKITPRO)),)
$(error "DEVKITPRO is not set (the GitHub Action container sets it for you)")
endif
DEVKITARM ?= $(DEVKITPRO)/devkitARM
export PATH := $(DEVKITPRO)/tools/bin:$(DEVKITARM)/bin:$(PATH)

TARGET   := gorilla3ds
BUILD    := build
SOURCES  := source
CTRULIB  := $(DEVKITPRO)/libctru
PORTLIBS := $(DEVKITPRO)/portlibs/3ds

CC := arm-none-eabi-gcc
AS := arm-none-eabi-as

ARCH    := -march=armv6k -mtune=mpcore -mfloat-abi=hard -mtp=soft
CFLAGS  := -g -Wall -O2 -mword-relocations -ffunction-sections $(ARCH) \
           -D__3DS__ -std=gnu11 \
           -I$(CTRULIB)/include -I$(PORTLIBS)/include -I$(BUILD)
LDFLAGS := -specs=3dsx.specs -g $(ARCH)
LIBPATHS := -L$(CTRULIB)/lib -L$(PORTLIBS)/lib
LIBS     := -lcitro3d -lmbedtls -lmbedx509 -lmbedcrypto -lctru -lm

CFILES    := $(wildcard $(SOURCES)/*.c)
PICAFILES := $(wildcard $(SOURCES)/*.v.pica)
OBJS      := $(patsubst $(SOURCES)/%.c,$(BUILD)/%.o,$(CFILES)) \
             $(patsubst $(SOURCES)/%.v.pica,$(BUILD)/%.shbin.o,$(PICAFILES))

.PHONY: all clean
.SECONDARY:

all: $(TARGET).3dsx

$(BUILD):
	@mkdir -p $@

# C code
$(BUILD)/%.o: $(SOURCES)/%.c | $(BUILD)
	@echo compiling $<
	$(CC) $(CFLAGS) -c $< -o $@

# GPU shader: .v.pica -> .shbin -> object file exporting <name>_shbin / <name>_shbin_size
$(BUILD)/%.shbin: $(SOURCES)/%.v.pica | $(BUILD)
	@echo assembling shader $<
	picasso -o $@ $<

$(BUILD)/%.shbin.o: $(BUILD)/%.shbin
	@echo embedding $<
	cd $(BUILD) && bin2s $*.shbin | $(AS) -o $*.shbin.o

$(TARGET).elf: $(OBJS)
	@echo linking $@
	$(CC) $(LDFLAGS) $(OBJS) $(LIBPATHS) $(LIBS) -o $@

# Optional icon/title file (ignored if smdhtool or the default icon is missing)
$(TARGET).smdh:
	-smdhtool --create "Gorilla Tag 3DS" "Gorilla Tag style movement prototype" "Homebrew" $(CTRULIB)/default_icon.png $@

$(TARGET).3dsx: $(TARGET).elf $(TARGET).smdh
	3dsxtool $< $@ $(if $(wildcard $(TARGET).smdh),--smdh=$(TARGET).smdh,)
	@echo built $@

clean:
	@rm -rf $(BUILD) $(TARGET).3dsx $(TARGET).elf $(TARGET).smdh
