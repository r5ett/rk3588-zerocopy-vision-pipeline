/*
 * spi_reader.c — SPI mmap 零拷贝读取线程
 *
 * 工作流程:
 *   1. open /dev/h7_mmap → mmap → 获得 DMA 环形缓冲区指针
 *   2. 轮询 update_count 检测新帧
 *   3. 解析大端序 int16 加速度 → 转物理单位 (g)
 *   4. 计算 pitch/roll 姿态角
 *   5. 填充 imu_data_t → 推入全局环形缓冲区
 */

#include "gatewayd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <math.h>
#include <time.h>

static double tick_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e9 + ts.tv_nsec;
}

/* 从环形缓冲区读最新一帧的索引 */
static inline uint32_t latest_idx(struct h7_mmap_ctrl *c)
{
    uint32_t h = c->head_idx;
    if (h >= MAX_FRAMES) h = 0;
    return (h == 0) ? (MAX_FRAMES - 1) : (h - 1);
}

void *spi_thread_fn(void *arg)
{
    (void)arg;
    struct h7_mmap_ctrl *ctrl = NULL;
    static imu_data_t imu;
    sensor_frame_t frame;
    uint32_t last_count = 0;

    /* 1. 打开设备 */
    int fd = open(SPI_DEV_PATH, O_RDONLY);
    if (fd < 0) {
        perror("[spi] open /dev/h7_mmap");
        return NULL;
    }

    /* 2. mmap 映射 */
    ctrl = mmap(NULL, PAGE_SIZE, PROT_READ, MAP_SHARED, fd, 0);
    if (ctrl == MAP_FAILED) {
        perror("[spi] mmap");
        close(fd);
        return NULL;
    }

    printf("[spi] Thread started (mmap zero-copy, %d bytes mapped)\n", PAGE_SIZE);

    /* 等第一帧 */
    while (g_ctx.running && ctrl->update_count == 0)
        usleep(5000);

    last_count = ctrl->update_count;

    while (g_ctx.running) {
        uint32_t cur = ctrl->update_count;
        if (cur != last_count) {
            uint32_t idx = latest_idx(ctrl);
            uint8_t *buf = ctrl->buffer[idx];

            /* 大端序 int16_t → 物理值 */
            int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
            int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
            int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);

            float ax = raw_ax / 16384.0f;
            float ay = raw_ay / 16384.0f;
            float az = raw_az / 16384.0f;

            /* 姿态角 (度) */
            float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
            float roll  = atan2f(ay, az) * 180.0f / M_PI;

            imu.acc_x = ax;
            imu.acc_y = ay;
            imu.acc_z = az;
            imu.pitch = pitch;
            imu.roll  = roll;
            imu.frame_count = cur;

            /* 组装帧并推送 */
            memset(&frame, 0, sizeof(frame));
            frame.ts_ns = (uint64_t)tick_ns();
            frame.imu = imu;

            if (!ring_push(&g_ctx.imu_ring, &frame))
                g_ctx.spi_overruns++;

            g_ctx.spi_frames_total++;
            last_count = cur;
        }
        usleep(100); /* ~10kHz 轮询上限, 337Hz 场景足够 */
    }

    munmap(ctrl, PAGE_SIZE);
    close(fd);
    printf("[spi] Thread stopped (%u frames)\n", g_ctx.spi_frames_total);
    return NULL;
}
