# Makefile -- Build the host C replay harness against the pure C99 firmware algorithms.
# Any accidental HAL or CMSIS include inside tilt.c, compfilter.c, mapping.c, or calib.c
# immediately breaks this host build, enforcing decision D12 automatically.

APP := ../firmware/LaserPointer/Application
SRCS := replay.c $(APP)/tilt.c $(APP)/compfilter.c $(APP)/mapping.c $(APP)/calib.c
CFLAGS := -std=c99 -O2 -Wall -Wextra -Werror -I$(APP)

ifeq ($(OS),Windows_NT)
TARGET := replay.exe
RM := cmd /C del /Q
else
TARGET := replay
RM := rm -f
endif

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRCS) $(APP)/algo_types.h $(APP)/config.h $(APP)/tilt.h $(APP)/compfilter.h $(APP)/mapping.h $(APP)/calib.h
	gcc $(CFLAGS) $(SRCS) -lm -o $@

clean:
	$(RM) $(TARGET)
