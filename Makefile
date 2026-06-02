# bbraster Makefile

SRC_DIR ?= src
BUILD_DIR ?= .build
BIN_DIR ?= bin
TARGET_BASE ?= bbraster
UNIX_WINDOW_BACKEND ?= auto

IS_WINDOWS := $(filter Windows_NT,$(OS))

EXEEXT :=
ifeq ($(IS_WINDOWS),Windows_NT)
EXEEXT := .exe
endif

TARGET := $(BIN_DIR)/$(TARGET_BASE)$(EXEEXT)

# Generic sources are always included.
# Platform sources are selected by suffix:
#   *_win32.c on Windows, *_unix.c on Linux, *_osx.c on macOS.
GENERIC_SRCS := $(filter-out %_win32.c %_unix.c %_osx.c \
	%/bbr_transform_sse2.c %/bbr_transform_avx.c %/bbr_transform_avx512.c \
	%/mesh_culler_simd_sse2.c %/mesh_culler_simd_avx.c,$(wildcard $(SRC_DIR)/*.c))
CPP_SRCS := $(wildcard $(SRC_DIR)/*.cpp)
WIN32_SRCS := $(wildcard $(SRC_DIR)/*_win32.c)
UNIX_SRCS := $(wildcard $(SRC_DIR)/*_unix.c)
OSX_SRCS := $(wildcard $(SRC_DIR)/*_osx.c)

ifeq ($(IS_WINDOWS),Windows_NT)
PLAT_SRCS := $(WIN32_SRCS)
else
UNAME_S := $(shell uname -s 2>/dev/null || echo unknown)
ifeq ($(UNAME_S),Darwin)
PLAT_SRCS := $(OSX_SRCS)
else
PLAT_SRCS := $(UNIX_SRCS)
endif
endif

SRCS := $(GENERIC_SRCS) $(PLAT_SRCS)

# Respect user-specified CC; otherwise default to cc.
ifneq ($(filter undefined default,$(origin CC)),)
ifeq ($(IS_WINDOWS),Windows_NT)
CC := $(strip $(shell powershell -NoProfile -NoLogo -Command "try { $$cmd = Get-Command clang,gcc,cl,clang-cl -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source; if ($$cmd) { Write-Output $$cmd } } catch {}"))
ifeq ($(CC),)
$(error No C compiler found in PATH. Install LLVM/Clang, GCC (MinGW), or MSVC Build Tools, or run make CC=<path-to-compiler>)
endif
else
CC := cc
endif
endif
CC_BASE := $(notdir $(CC))
CC_IS_MSVC_LIKE := $(filter cl clang-cl cl.exe clang-cl.exe,$(CC_BASE))

ifneq ($(filter undefined default,$(origin CXX)),)
ifeq ($(IS_WINDOWS),Windows_NT)
CXX := $(strip $(shell powershell -NoProfile -NoLogo -Command "try { $$cmd = Get-Command clang++,g++,cl,clang-cl -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source; if ($$cmd) { Write-Output $$cmd } } catch {}"))
ifeq ($(CXX),)
$(error No C++ compiler found in PATH. Install LLVM/Clang, GCC (MinGW), or MSVC Build Tools, or run make CXX=<path-to-compiler>)
endif
else
CXX := c++
endif
endif
CXX_BASE := $(notdir $(CXX))
CXX_IS_MSVC_LIKE := $(filter cl clang-cl cl.exe clang-cl.exe,$(CXX_BASE))

LINKER := $(if $(strip $(CPP_SRCS)),$(CXX),$(CC))

CPPFLAGS ?=

ifeq ($(CC_IS_MSVC_LIKE),)
OBJEXT := .o
COBJS := $(SRCS:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.o)
CPPOBJS := $(CPP_SRCS:$(SRC_DIR)/%.cpp=$(BUILD_DIR)/%.o)
OBJS := $(COBJS) $(CPPOBJS)
CFLAGS ?= -std=c23 -O3 -g -Wall -Wpedantic -Wshadow -Wformat=2 -Wundef \
	-Wconversion -Wsign-conversion
CXXFLAGS ?= -std=c++17 -O3 -g -Wall -Wpedantic -Wshadow -Wformat=2 -Wundef \
	-Wconversion -Wsign-conversion
LDFLAGS ?=
LDLIBS ?=
ifeq ($(IS_WINDOWS),)
ifneq ($(UNAME_S),Darwin)
ifeq ($(UNIX_WINDOW_BACKEND),auto)
HAVE_WAYLAND := $(strip $(shell pkg-config --exists wayland-client 2>/dev/null && echo 1))
ifeq ($(HAVE_WAYLAND),1)
UNIX_WINDOW_BACKEND_RESOLVED := wayland
else
UNIX_WINDOW_BACKEND_RESOLVED := x11
endif
else
UNIX_WINDOW_BACKEND_RESOLVED := $(UNIX_WINDOW_BACKEND)
endif

ifeq ($(UNIX_WINDOW_BACKEND_RESOLVED),wayland)
CPPFLAGS += -DBBR_USE_WAYLAND=1 $(shell pkg-config --cflags wayland-client 2>/dev/null)
LDLIBS += $(shell pkg-config --libs wayland-client 2>/dev/null)
else ifeq ($(UNIX_WINDOW_BACKEND_RESOLVED),x11)
LDLIBS += -lX11 -lm
else
$(error Unsupported UNIX_WINDOW_BACKEND='$(UNIX_WINDOW_BACKEND)'. Use auto, x11 or wayland)
endif
endif
endif
else
OBJEXT := .obj
COBJS := $(SRCS:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.obj)
CPPOBJS := $(CPP_SRCS:$(SRC_DIR)/%.cpp=$(BUILD_DIR)/%.obj)
OBJS := $(COBJS) $(CPPOBJS)
CFLAGS ?= /nologo /std:c23 /W4 /Zi
CXXFLAGS ?= /nologo /std:c++17 /W4 /EHsc /Zi
LDFLAGS ?=
LDLIBS ?= user32.lib
endif

# SSE2 transform path (x86 hosts only).
ifeq ($(IS_WINDOWS),Windows_NT)
BBR_HOST_IS_X86 := x86_64
else
BBR_HOST_TRIPLET := $(strip $(shell "$(CC)" -dumpmachine 2>/dev/null))
BBR_HOST_IS_X86 := $(filter x86_64_amd64_i686_i386,$(subst -,_,$(BBR_HOST_TRIPLET)))
endif
ifneq ($(BBR_HOST_IS_X86),)
TRANSFORM_SSE2_OBJ := $(BUILD_DIR)/bbr_transform_sse2$(OBJEXT)
TRANSFORM_AVX_OBJ := $(BUILD_DIR)/bbr_transform_avx$(OBJEXT)
TRANSFORM_AVX512_OBJ := $(BUILD_DIR)/bbr_transform_avx512$(OBJEXT)
MESH_CULL_SSE2_OBJ := $(BUILD_DIR)/mesh_culler_simd_sse2$(OBJEXT)
MESH_CULL_AVX_OBJ := $(BUILD_DIR)/mesh_culler_simd_avx$(OBJEXT)
OBJS += $(TRANSFORM_SSE2_OBJ) $(TRANSFORM_AVX_OBJ) $(TRANSFORM_AVX512_OBJ) \
	$(MESH_CULL_SSE2_OBJ) $(MESH_CULL_AVX_OBJ)
CPPFLAGS += -DBBR_TRANSFORM_HAVE_SSE2=1 -DBBR_TRANSFORM_HAVE_AVX=1 -DBBR_TRANSFORM_HAVE_AVX512=1 \
	-DBBR_MESH_CULL_HAVE_SSE2=1 -DBBR_MESH_CULL_HAVE_AVX=1
endif

.PHONY: all help clean distclean run

all: $(TARGET)

help:
	@echo Usage: make [target] [VAR=value]
	@echo.
	@echo Targets:
	@echo "  all       Build $(TARGET)"
	@echo "  run       Build and run executable"
	@echo "  clean     Remove object files and target"
	@echo "  distclean Alias for clean"
	@echo.
	@echo Variables:
	@echo "  CC CXX CPPFLAGS CFLAGS CXXFLAGS LDFLAGS LDLIBS SRC_DIR BUILD_DIR BIN_DIR TARGET_BASE UNIX_WINDOW_BACKEND=auto|x11|wayland MODEL=<obj-path>"

$(TARGET): $(OBJS) | $(BIN_DIR)
ifeq ($(CXX_IS_MSVC_LIKE),)
	"$(LINKER)" $(LDFLAGS) -o "$@" $(OBJS) $(LDLIBS)
else
	"$(LINKER)" $(OBJS) /Fe"$@" $(LDFLAGS) $(LDLIBS)
endif

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -c -o "$@" "$<"

ifeq ($(BBR_HOST_IS_X86),)
else
ifneq ($(CC_IS_MSVC_LIKE),)
$(BUILD_DIR)/bbr_transform_sse2$(OBJEXT): $(SRC_DIR)/bbr_transform_sse2.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /arch:SSE2 /c "$<" /Fo"$@"
$(BUILD_DIR)/bbr_transform_avx$(OBJEXT): $(SRC_DIR)/bbr_transform_avx.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /arch:AVX /c "$<" /Fo"$@"
$(BUILD_DIR)/bbr_transform_avx512$(OBJEXT): $(SRC_DIR)/bbr_transform_avx512.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /arch:AVX512 /c "$<" /Fo"$@"
$(BUILD_DIR)/mesh_culler_simd_sse2$(OBJEXT): $(SRC_DIR)/mesh_culler_simd_sse2.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /arch:SSE2 /c "$<" /Fo"$@"
$(BUILD_DIR)/mesh_culler_simd_avx$(OBJEXT): $(SRC_DIR)/mesh_culler_simd_avx.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /arch:AVX /c "$<" /Fo"$@"
else
$(BUILD_DIR)/bbr_transform_sse2.o: $(SRC_DIR)/bbr_transform_sse2.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -msse2 -c -o "$@" "$<"
$(BUILD_DIR)/bbr_transform_avx.o: $(SRC_DIR)/bbr_transform_avx.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -mavx -c -o "$@" "$<"
$(BUILD_DIR)/bbr_transform_avx512.o: $(SRC_DIR)/bbr_transform_avx512.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -mavx512f -c -o "$@" "$<"
$(BUILD_DIR)/mesh_culler_simd_sse2.o: $(SRC_DIR)/mesh_culler_simd_sse2.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -msse2 -c -o "$@" "$<"
$(BUILD_DIR)/mesh_culler_simd_avx.o: $(SRC_DIR)/mesh_culler_simd_avx.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -mavx -c -o "$@" "$<"
endif
endif

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	"$(CXX)" $(CPPFLAGS) $(CXXFLAGS) -c -o "$@" "$<"

$(BUILD_DIR)/%.obj: $(SRC_DIR)/%.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /c "$<" /Fo"$@"

$(BUILD_DIR)/%.obj: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	"$(CXX)" $(CPPFLAGS) $(CXXFLAGS) /c "$<" /Fo"$@"

$(BUILD_DIR):
ifeq ($(IS_WINDOWS),Windows_NT)
	if not exist "$(BUILD_DIR)" mkdir "$(BUILD_DIR)"
else
	mkdir -p "$(BUILD_DIR)"
endif

$(BIN_DIR):
ifeq ($(IS_WINDOWS),Windows_NT)
	if not exist "$(BIN_DIR)" mkdir "$(BIN_DIR)"
else
	mkdir -p "$(BIN_DIR)"
endif

clean:
ifeq ($(IS_WINDOWS),Windows_NT)
	@-cmd /C del /Q "$(subst /,\,$(BUILD_DIR)\*$(OBJEXT))" "$(subst /,\,$(TARGET))" 2>nul
else
	@rm -f $(OBJS) "$(TARGET)"
endif

distclean: clean
RUN_MODEL_GOAL := $(word 1,$(filter-out all help clean distclean run,$(MAKECMDGOALS)))
RUN_MODEL := $(if $(MODEL),$(MODEL),$(RUN_MODEL_GOAL))
ifneq ($(RUN_MODEL_GOAL),)
$(RUN_MODEL_GOAL):
	@:
endif
run: $(TARGET)
ifeq ($(IS_WINDOWS),Windows_NT)
	"$(TARGET)" $(if $(RUN_MODEL),"$(RUN_MODEL)")
else
	./"$(TARGET)" $(if $(RUN_MODEL),"$(RUN_MODEL)")
endif

