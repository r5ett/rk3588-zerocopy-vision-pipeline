# 交叉编译器路径 (可通过命令行覆盖: make CROSS_COMPILE=arm-linux-gnueabihf-)
CROSS_COMPILE ?= /home/pi/orangepi-build/toolchains/gcc-arm-11.2-2022.02-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-
ARCH ?= arm64

# 定义应用层程序的交叉编译器
CC := $(CROSS_COMPILE)gcc

CFLAGS  := -Wall -Wextra -O2 -std=gnu11
LDFLAGS := -lm -lrt

TARGETS := spi_bench can_latency

# 默认目标
all: $(TARGETS)

spi_bench: spi_bench.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

can_latency: can_latency.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

# 清理生成的文件
clean:
	rm -f $(TARGETS)
	rm -rf v4l2_bench_results perf_results
