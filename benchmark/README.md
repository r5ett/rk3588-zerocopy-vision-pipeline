# Performance Benchmark Suite

用于 RK3588-HeteroVision-Hub 项目的性能数据采集与分析。

## 工具概览

| 工具 | 测量目标 | 输出 |
|------|---------|------|
| `spi_bench` | SPI mmap 零拷贝 vs read() 路径延迟/吞吐对比 | CSV + 统计报告 |
| `can_latency` | CAN 总线报文接收延迟/抖动 | CSV + 统计报告 |
| `v4l2_bench.sh` | V4L2 视频管线帧率稳定性和丢帧率 | 日志 + 统计 |
| `perf_measure.sh` | IRQ 频率、cache miss、CPU cycles | perf 采样数据 |
| `analyze_results.py` | 多工具 CSV 结果汇总分析 | 文本报告 / HTML |

## 快速开始

### 前提条件

```bash
# 开发板本地编译
cd benchmark/ && make

# 或交叉编译 (在 x86 宿主机)
cd benchmark/
make CROSS_COMPILE=aarch64-none-linux-gnu-
scp spi_bench can_latency *.sh root@<BOARD_IP>:/root/benchmark/
```

### 步骤 1: 加载驱动

```bash
sudo insmod spi_drv.ko        # SPI 驱动 (提供 /dev/h7_mmap)
sudo ip link set can0 up type can bitrate 500000  # CAN 初始化
```

### 步骤 2: SPI 零拷贝基准测试

```bash
# 仅 mmap 测试 (5000 帧)
sudo ./spi_bench -n 5000

# mmap vs read() 对比测试
sudo ./spi_bench -n 5000 -c -o spi_mmap_raw.csv

# 分析结果
python3 analyze_results.py spi_mmap_raw.csv
```

**预期输出:**
```
╔═══════════════════════════════════════════════╗
║  SPI Benchmark Report: MMAP (zero-copy)       ║
╠═══════════════════════════════════════════════╣
║ Avg latency:  xx.x us  (inter-frame interval) ║
║ Throughput:   xx.x KB/s                        ║
║ P99 jitter:   xx.x us                          ║
╚═══════════════════════════════════════════════╝

╔═══════════════════════════════════════════════╗
║  MMAP vs read() COMPARISON                    ║
╠═══════════════════════════════════════════════╣
║  read() overhead: ~X us per 32B frame         ║
║  Zero-copy saves:  ~X% CPU at 100Hz           ║
╚═══════════════════════════════════════════════╝
```

### 步骤 3: CAN 总线延迟测试

```bash
# 模式 A: 本地回环 (测 CAN 协议栈 RTT)
sudo ./can_latency -m loopback -n 2000 -o can_rtt.csv

# 模式 B: 收外部 STM32 报文, 测接收间隔抖动
# (需要 STM32 端以固定频率发包)
sudo ./can_latency -m listen -n 2000 -o can_jitter.csv
```

### 步骤 4: V4L2 视频管线测试

```bash
sudo bash v4l2_bench.sh -d /dev/video11 -n 300
```

### 步骤 5: 系统级 perf profiling

```bash
# 10 秒采样 (需要 root)
sudo bash perf_measure.sh -t 10

# 30 秒深度采样
sudo bash perf_measure.sh -t 30
```

### 步骤 6: 汇总分析

```bash
# 文本报告
python3 analyze_results.py spi_mmap_raw.csv can_jitter.csv

# HTML 报告 (适合面试时展示)
python3 analyze_results.py --html spi_mmap_raw.csv can_jitter.csv
```

## 面试数据准备清单

完成以下测试后, 你将在简历/面试中拥有这些可量化的数据:

- [ ] **SPI 吞吐量**: `xx KB/s` @ 20MHz SPI clock
- [ ] **帧间隔抖动**: P99 < `xx us`
- [ ] **零拷贝优势**: mmap 比 read() 快 `x.x` 倍 (每帧节省 `xx us`)
- [ ] **CAN 接收延迟**: P50 < `xx us`, P99 < `xx us`
- [ ] **视频帧率**: 稳定 `xx fps`, 丢帧率 < `x%`
- [ ] **SPI IRQ 频率**: `xx Hz` (与预期一致?)
- [ ] **CPU 占用**: `< x%` (在 100Hz SPI 吞吐下)
- [ ] **D-cache miss rate**: `< x%` (DMA 一致性验证)

## 目录结构

```
benchmark/
├── README.md              # 本文档
├── Makefile               # 编译脚本
├── spi_bench.c            # SPI mmap 基准测试 (C)
├── can_latency.c          # CAN 延迟测试 (C)
├── v4l2_bench.sh          # V4L2 帧率测试 (Shell)
├── perf_measure.sh        # perf 系统级采样 (Shell)
├── analyze_results.py     # CSV → 统计报告 (Python)
├── v4l2_bench_results/    # v4l2_bench.sh 输出目录 (gitignore)
└── perf_results/          # perf 采样输出目录 (gitignore)
```
