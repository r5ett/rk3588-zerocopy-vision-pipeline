# RK3588-HeteroVision-Hub

基于 RK3588 的异构多总线边缘网关与多路视觉协同系统

![Platform](https://img.shields.io/badge/Platform-RK3588%20(Orange%20Pi%205%20Max)-blue)
![Kernel](https://img.shields.io/badge/Kernel-6.1-orange)
![Language](https://img.shields.io/badge/Language-C%20%7C%20Python-green)

## 一、项目简介

面向商用车边缘计算场景，基于 RK3588（Orange Pi 5 Max）主控与 STM32 下位机架构，融合 IMU 姿态数据（SPI）、底盘 CAN 总线数据和双路 MIPI/USB 视觉流，实现多源异构数据的采集、传输与 Web 端实时可视化。

## 二、系统架构

```
[下位机]                          [RK3588 核心网关]                      [用户端]
 STM32H743 ──(SPI DMA)──→  spi_drv.ko ─→ /dev/h7_mmap ─┐
 STM32F103 ──(CAN)──────→  SocketCAN ──→ can0          ┤
 OV13855   ──(MIPI CSI)──→  V4L2/ISP ──→ /dev/video11  ├→ gatewayd ─→ Unix Socket ─→ nc / Web
 USB Cam   ──(USB UVC)───→  V4L2 ──────→ /dev/video20  ┤      │
                                                       │      ├→ /sys/kernel/h7_gateway/
                                                       │      └→ web_streamer.py (Flask)
                                                       │
                                                  [IPC: /var/run/gatewayd.sock]
```

## 三、快速开始

### 3.1 加载内核驱动

```bash
sudo insmod led_drv.ko        # LED 警报灯驱动
sudo insmod spi_drv.ko        # SPI DMA + mmap 驱动
sudo ip link set can0 up type can bitrate 500000
```

### 3.2 启动数据融合守护进程

```bash
# 前台运行
sudo ./gatewayd

# 或 systemd 管理 (推荐)
sudo make -C gatewayd install
sudo systemctl start gatewayd
sudo systemctl enable gatewayd     # 开机自启
```

### 3.3 验证数据通路

```bash
# 方式 1: Unix Socket (纯 C，推荐)
nc -U /var/run/gatewayd.sock
# 输出: {"ts_ns":...,"acc_x":0.01,"speed":60.0,...}

# 方式 2: sysfs 接口 (驱动统计)
cat /sys/kernel/h7_gateway/frame_count   # 累计帧数
cat /sys/kernel/h7_gateway/spi_speed     # 当前 SPI 时钟
echo 10000000 | sudo tee /sys/kernel/h7_gateway/spi_speed  # 动态调整

# 方式 3: Web Dashboard (需要 Python + OpenCV)
python3 web_streamer.py
# 浏览器访问 http://<开发板IP>:5000
```

## 四、实测性能数据

### 4.1 SPI DMA + mmap 零拷贝通道
| 指标 | 数值 |
|------|------|
| 帧率 | **337 Hz** 持续 |
| 帧间隔抖动 (σ) | **145 μs (4.9%)** |
| copy_to_user 开销 | 1.1 μs / 32B |
| mmap 访问开销 | ≈0 (DMA 内存直映射，零 syscall) |

### 4.2 V4L2 ISP 视频管线
| 指标 | 数值 |
|------|------|
| 帧率 | **29.95 fps** 稳定 |
| 丢帧 | **0 / 100 帧** |
| 帧间隔抖动 | σ = 0.12 ms (0.36%) |
| ISP 输出 | 640×480 NV12 (硬件缩放自 4224×3136) |

### 4.3 CAN 总线
| 测试 | 结果 |
|------|------|
| 协议栈回环 RTT | avg **10 μs**, P99 33 μs |
| F103 端到端接收 | **0 丢帧** |

> 完整 benchmark 工具及使用方法见 `benchmark/README.md`

## 五、项目结构

```
RK3588-HeteroVision-Hub/
├── README.md
│
├── rk3588/                          # 内核驱动 & 应用层
│   ├── spi_drv.c                    # SPI 内核驱动 (IIO + misc device + sysfs)
│   ├── led_drv.c                    # LED GPIO 驱动 (platform device)
│   ├── ov13855.c                    # OV13855 V4L2 subdev 驱动 (基于 Rockchip BSP)
│   ├── r5ett.dtsi                   # 设备树: SPI4 + CAN0 + LED pinctrl
│   ├── rk3588-orangepi-5-max-camera1.dtsi  # 摄像头 MIPI pipeline
│   ├── spi_test.c / can_test.c      # 底层测试程序
│   ├── spi_can.c                    # SPI+CAN+LED 联合测试
│   ├── web_streamer.py              # Flask Web Dashboard
│   ├── templates/index.html
│   └── Makefile
│
├── gatewayd/                        # 数据融合守护进程 (C)
│   ├── gatewayd.h                   # 公共类型 & 无锁环形缓冲区
│   ├── gatewayd.c                   # 入口: 后台化 + 信号处理
│   ├── spi_reader.c                 # SPI mmap 轮询线程
│   ├── can_reader.c                 # CAN epoll 监听线程
│   ├── data_fusion.c                # 数据融合 + LED 联动线程
│   ├── ipc_server.c                 # Unix Socket JSON 广播线程
│   ├── gatewayd.service             # systemd service 文件
│   └── Makefile
│
├── benchmark/                       # 性能测试套件
│   ├── spi_bench.c                  # SPI mmap vs read() 对比
│   ├── can_latency.c                # CAN 延迟/抖动测量
│   ├── v4l2_bench.sh                # V4L2 帧率稳定性测试
│   ├── perf_measure.sh              # perf 系统级采样
│   ├── analyze_results.py           # CSV → 统计报告
│   └── Makefile
│
├── STM32H7/H7-HS-Bus/               # STM32H7 SPI 从机固件
├── STM32F103C8T6/                   # STM32F103 CAN 节点固件
└── doc/                             # 文档 & 原理图
```

## 六、引脚连接

```
Pin 3  (CAN0_RX_M0  ) → CAN 收发器 RXD
Pin 5  (CAN0_TX_M0  ) → CAN 收发器 TXD
Pin 11 (SPI4_MISO_M2) → H7 SPI_MISO (PI2)
Pin 12 (GPIO4_A6    ) → H7 中断输出 (PD6, 下降沿)
Pin 13 (SPI4_MOSI_M2) → H7 SPI_MOSI (PI3)
Pin 15 (SPI4_CLK_M2 ) → H7 SPI_SCK  (PI1)
Pin 16 (SPI4_CS0_M2 ) → H7 SPI_NSS  (PI0)
Pin 18 (GPIO1_A4    ) → LED 警报灯
```

## 七、sysfs 接口

```bash
/sys/kernel/h7_gateway/
├── frame_count   # 只读: 累计 SPI 帧数
├── overflow      # 只读: 环形缓冲区覆写次数 (read() 路径)
└── spi_speed     # 读写: 运行时调整 SPI 时钟 (Hz)
```

## 八、更新日志

**v2.0** — 数据融合守护进程 gatewayd + sysfs 接口 + benchmark 套件
**v1.0** — 基础功能: SPI 驱动、CAN 监听、Web Dashboard

## 九、许可证

MIT License
