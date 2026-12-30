# Cyclone Console firmware. Needs arm-none-eabi-gcc, and external/RasterIX with its patch applied (see README.md).
#
#   make                                            -> build/firmware.elf, .bin and .hex
#   make EXTRA_DEFS="-DSRH_BOOT_CUBE_N=16"          cubes in the demo scene at power-on
#   make clean

TARGET   = firmware
BUILDDIR = build

.DEFAULT_GOAL := all

PREFIX   = arm-none-eabi-
CC       = $(PREFIX)gcc
CXX      = $(PREFIX)g++
AR       = $(PREFIX)ar
OBJCOPY  = $(PREFIX)objcopy
SIZE     = $(PREFIX)size

RIXGL_DIR = ../external/RasterIX

CPU      = -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb

C_DEFS   = -DSTM32H723xx -DUSE_HAL_DRIVER

C_INCLUDES = \
  -ICore/Inc \
  -IDrivers/STM32H7xx_HAL_Driver/Inc \
  -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32H7xx/Include \
  -IDrivers/CMSIS/Include \
  -IMiddlewares/Third_Party/FatFs/src

C_SOURCES = \
  $(wildcard Core/Src/*.c) \
  Middlewares/Third_Party/FatFs/src/ff.c \
  $(wildcard Drivers/STM32H7xx_HAL_Driver/Src/*.c)

CXX_SOURCES = $(wildcard Core/Src/*.cpp)

ASM_SOURCES = startup_stm32h723xx.s

CFLAGS  = $(CPU) $(C_DEFS) $(C_INCLUDES) -Wall -Wno-unused-variable -O2 -g -std=gnu11
CFLAGS += -ffunction-sections -fdata-sections
ASFLAGS = $(CPU) -g

# No --gc-sections: it silently drops the display list buffers. --allow-multiple-definition: cxx_runtime.cpp replaces
# functions of the C++ library.
LDSCRIPT = STM32H723ZGTX_FLASH.ld
LDFLAGS  = $(CPU) -T$(LDSCRIPT) -specs=nano.specs -specs=nosys.specs \
           -Wl,-Map=$(BUILDDIR)/$(TARGET).map -Wl,--allow-multiple-definition

OBJECTS  = $(addprefix $(BUILDDIR)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(BUILDDIR)/,$(notdir $(CXX_SOURCES:.cpp=.o)))
OBJECTS += $(addprefix $(BUILDDIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.cpp $(sort $(dir $(CXX_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

# ---- RasterIX driver ----
# These settings must match the FPGA (rtl/gpu_top.v): frame buffer size, texture size and banks, SDRAM addresses. A
# mismatch is not a build error, it is a broken picture.

RIX_DL_SIZE     ?= 20480   # bytes per display list; 8 of them must fit into AXI SRAM
RIX_FB_LG       ?= 14      # log2 of the pixels in the on-chip frame buffer: 4 strips of 320 x 48
RIX_TEX_UL_SIZE ?= 20520   # upload queue: 5 texture pages of 4 KB with their headers

RIX_DEFS = \
  -DRIX_CORE_TMU_COUNT=1 -DRIX_CORE_MAX_TEXTURE_SIZE=256 -DRIX_CORE_TEXTURE_BUFFER_BYTES=32768 \
  -DRIX_CORE_TEXTURE_PALETTE_WRAPS=false -DRIX_CORE_TEXTURE_BANKS=2 \
  -DRIX_CORE_ENABLE_MIPMAPPING=false -DRIX_CORE_ENABLE_STENCIL=false \
  -DRIX_CORE_MAX_DISPLAY_WIDTH=320 -DRIX_CORE_MAX_DISPLAY_HEIGHT=192 \
  -DRIX_CORE_FRAMEBUFFER_SIZE_IN_PIXEL_LG=$(strip $(RIX_FB_LG)) \
  -DRIX_CORE_USE_FLOAT_INTERPOLATION=false \
  -DRIX_CORE_NUMBER_OF_TEXTURE_PAGES=512 -DRIX_CORE_NUMBER_OF_TEXTURES=256 \
  -DRIX_CORE_TEXTURE_PAGE_SIZE=4096 -DRIX_CORE_GRAM_MEMORY_LOC=0x0 \
  -DRIX_CORE_COLOR_BUFFER_LOC_0=0x00E00000 \
  -DRIX_CORE_COLOR_BUFFER_LOC_1=0x00D00000 \
  -DRIX_CORE_COLOR_BUFFER_LOC_2=0x00C00000 \
  -DRIX_CORE_DEPTH_BUFFER_LOC=0x00A00000 \
  -DRIX_CORE_STENCIL_BUFFER_LOC=0x00900000 \
  -DRIX_CORE_THREADED_RASTERIZATION=true \
  -DRIX_CORE_THREADED_RASTERIZATION_DISPLAY_LIST_SIZE=$(strip $(RIX_DL_SIZE)) \
  -DRIX_CORE_THREADED_RASTERIZATION_TEXTURE_UPLOAD_BUFFER_SIZE=$(strip $(RIX_TEX_UL_SIZE)) \
  -DRIX_CORE_ENABLE_VSYNC=false -DRIX_CORE_MAX_VBO_COUNT=256 \
  -DRIX_CORE_PERFORMANCE_MODE=true -DRIX_CORE_SOFTWARE_RENDERING=false

# lib/stubs/spdlog: a logger that does nothing; the real one needs iostream
RIX_INCLUDES = \
  -I$(RIXGL_DIR)/lib/gl -I$(RIXGL_DIR)/lib \
  -I$(RIXGL_DIR)/lib/threadrunner \
  -I$(RIXGL_DIR)/lib/stubs/spdlog \
  -I$(RIXGL_DIR)/lib/3rdParty/span/include -I$(RIXGL_DIR)/lib/3rdParty

# -Os, because the driver's hot code runs from the 64 KB ITCM and does not fit at -O2
RIX_OPT     ?= -Os
RIX_OPT_HOT ?= -O3
CXXFLAGS = $(CPU) $(C_DEFS) $(C_INCLUDES) $(RIX_DEFS) $(RIX_INCLUDES) $(RIX_OPT) -g -std=c++17 \
           -fno-exceptions -fno-rtti -fno-threadsafe-statics \
           -ffunction-sections -fdata-sections -Wno-psabi $(EXTRA_DEFS)

RIXLIB = $(BUILDDIR)/librixgl.a

all: $(BUILDDIR)/$(TARGET).elf $(BUILDDIR)/$(TARGET).bin $(BUILDDIR)/$(TARGET).hex
	$(SIZE) $(BUILDDIR)/$(TARGET).elf

$(RIXLIB): | $(BUILDDIR)
	@OBJDIR="$(BUILDDIR)/rixobj" RIXGL_DIR="$(RIXGL_DIR)" CXX="$(CXX)" CXXFLAGS="$(CXXFLAGS)" RIX_OPT_HOT="$(RIX_OPT_HOT)" AR="$(AR)" OUT="$@" sh build_rixgl.sh

$(BUILDDIR)/%.o: %.c Makefile | $(BUILDDIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILDDIR)/%.o: %.cpp Makefile | $(BUILDDIR)
	$(CXX) -c $(CXXFLAGS) $< -o $@

$(BUILDDIR)/%.o: %.s Makefile | $(BUILDDIR)
	$(CC) -c $(ASFLAGS) $< -o $@

$(BUILDDIR)/$(TARGET).elf: $(OBJECTS) $(RIXLIB) $(LDSCRIPT) Makefile
	$(CXX) $(OBJECTS) $(RIXLIB) $(LDFLAGS) -o $@

$(BUILDDIR)/%.bin: $(BUILDDIR)/%.elf
	$(OBJCOPY) -O binary -S $< $@

$(BUILDDIR)/%.hex: $(BUILDDIR)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILDDIR):
	mkdir -p $@

clean:
	rm -rf $(BUILDDIR)

.PHONY: all clean
