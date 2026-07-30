CROSS_COMPILE ?= /home/pi/orangepi-build/toolchains/gcc-arm-11.2-2022.02-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-
ARCH ?= arm64
CC  := $(CROSS_COMPILE)gcc

CFLAGS  := -Wall -Wextra -O2 -std=gnu11 -pthread
LDFLAGS := -lm -lrt -pthread

SRCS := gatewayd.c spi_reader.c can_reader.c data_fusion.c ipc_server.c
OBJS := $(SRCS:.c=.o)
TARGET := gatewayd

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.c gatewayd.h
	$(CC) $(CFLAGS) -c -o $@ $<

install: $(TARGET)
	install -m 755 $(TARGET) /usr/local/bin/
	install -m 644 gatewayd.service /etc/systemd/system/
	systemctl daemon-reload

uninstall:
	rm -f /usr/local/bin/$(TARGET)
	rm -f /etc/systemd/system/gatewayd.service
	systemctl daemon-reload

clean:
	rm -f $(TARGET) $(OBJS)
