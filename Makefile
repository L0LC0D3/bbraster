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
GENERIC_SRCS := $(filter-out %_win32.c %_unix.c %_osx.c,$(wildcard $(SRC_DIR)/*.c))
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

CPPFLAGS ?=

ifeq ($(CC_IS_MSVC_LIKE),)
OBJEXT := .o
OBJS := $(SRCS:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.o)
CFLAGS ?= -std=c23 -O2 -g -Wall -Wpedantic -Wshadow -Wformat=2 -Wundef \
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
LDLIBS += -lX11
else
$(error Unsupported UNIX_WINDOW_BACKEND='$(UNIX_WINDOW_BACKEND)'. Use auto, x11 or wayland)
endif
endif
endif
else
OBJEXT := .obj
OBJS := $(SRCS:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.obj)
CFLAGS ?= /nologo /std:c23 /W4 /Zi
LDFLAGS ?=
LDLIBS ?= user32.lib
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
	@echo "  CC CPPFLAGS CFLAGS LDFLAGS LDLIBS SRC_DIR BUILD_DIR BIN_DIR TARGET_BASE UNIX_WINDOW_BACKEND=auto|x11|wayland"

$(TARGET): $(OBJS) | $(BIN_DIR)
ifeq ($(CC_IS_MSVC_LIKE),)
	"$(CC)" $(LDFLAGS) -o "$@" $(OBJS) $(LDLIBS)
else
	"$(CC)" $(OBJS) /Fe"$@" $(LDFLAGS) $(LDLIBS)
endif

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -c -o "$@" "$<"

$(BUILD_DIR)/%.obj: $(SRC_DIR)/%.c | $(BUILD_DIR)
	"$(CC)" $(CPPFLAGS) $(CFLAGS) /c "$<" /Fo"$@"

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

run: $(TARGET)
ifeq ($(IS_WINDOWS),Windows_NT)
	"$(TARGET)"
else
	./"$(TARGET)"
endif

