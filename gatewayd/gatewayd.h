/*
 * gatewayd.h — 异构多总线数据融合守护进程
 *
 * 线程架构:
 *   SPI Thread  ──→  Ring Buffer  ──┐
 *   CAN Thread  ──→  Ring Buffer  ──┤
 *                                     ├── Fusion Thread ──→ IPC Clients
 *   Main Thread ──→ Signal / Watchdog ┘
 */

#ifndef GATEWAYD_H
#define GATEWAYD_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>

/* ==================== 配置常量 ==================== */
#define SPI_DEV_PATH     "/dev/h7_mmap"
#define CAN_IFACE        "can0"
#define LED_DEV_PATH     "/dev/led_drv"
#define IPC_SOCK_PATH    "/var/run/gatewayd.sock"

#define SPI_DATA_LEN     32
#define MAX_FRAMES       100
#define PAGE_SIZE        4096

/* 环形缓冲区大小 (必须是 2 的幂) */
#define RING_SIZE        256

/* ==================== 内核共享内存布局 (与 spi_drv.c 一致) ==================== */
struct h7_mmap_ctrl {
    volatile uint32_t head_idx;
    volatile uint32_t update_count;
    uint8_t  tx_dummy[SPI_DATA_LEN];
    uint8_t  buffer[MAX_FRAMES][SPI_DATA_LEN];
};

/* ==================== CAN 解析结果 ==================== */
typedef struct {
    float    speed;        /* 车速 km/h, ID:0x201 */
    uint8_t  brake;        /* 刹车状态, ID:0x101 */
    uint8_t  alarm;        /* 紧急警报, ID:0x050 */
    uint32_t frame_count;  /* 累计 CAN 帧数 */
} can_data_t;

/* ==================== SPI / IMU 解析结果 ==================== */
typedef struct {
    float  acc_x, acc_y, acc_z;  /* 加速度 (g) */
    float  pitch, roll;          /* 姿态角 (度) */
    uint32_t frame_count;        /* 对应 update_count */
} imu_data_t;

/* ==================== 融合后的完整传感器帧 ==================== */
typedef struct {
    uint64_t ts_ns;         /* CLOCK_MONOTONIC 时间戳 */
    imu_data_t imu;
    can_data_t can;
    uint8_t   alarm_active; /* 当前警报状态 */
} sensor_frame_t;

/* ==================== 无锁 SPSC 环形缓冲区 ==================== */
typedef struct {
    sensor_frame_t data[RING_SIZE];
    volatile uint32_t head __attribute__((aligned(64)));
    volatile uint32_t tail __attribute__((aligned(64)));
} ring_buffer_t;

static inline bool ring_push(ring_buffer_t *r, const sensor_frame_t *f)
{
    uint32_t next = (r->head + 1) & (RING_SIZE - 1);
    if (next == r->tail) return false;  /* 满了 */
    r->data[r->head] = *f;
    __sync_synchronize();
    r->head = next;
    return true;
}

static inline bool ring_pop(ring_buffer_t *r, sensor_frame_t *f)
{
    uint32_t t = r->tail;
    if (t == r->head) return false;  /* 空了 */
    __sync_synchronize();
    *f = r->data[t];
    r->tail = (t + 1) & (RING_SIZE - 1);
    return true;
}

/* ==================== 守护进程全局状态 ==================== */
typedef struct {
    volatile bool running;
    ring_buffer_t   imu_ring;     /* SPI → Fusion */
    ring_buffer_t   output_ring;  /* Fusion → IPC */
    pthread_mutex_t led_lock;
    int led_fd;
    int ipc_fd;

    volatile uint32_t spi_frames_total;
    volatile uint32_t can_frames_total;
    volatile uint32_t spi_overruns;
    volatile uint32_t ring_drops;
} gateway_ctx_t;

extern gateway_ctx_t g_ctx;

#endif /* GATEWAYD_H */
