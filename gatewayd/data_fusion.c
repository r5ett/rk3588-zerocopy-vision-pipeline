/*
 * data_fusion.c — 数据融合线程
 *
 * 工作流程:
 *   1. 从 imu_ring 取出 SPI/IMU 帧
 *   2. 获取 CAN 数据快照 (来自 can_reader 线程)
 *   3. 拼接为完整传感器帧
 *   4. 检查警报状态 → 控制 LED (/dev/led_drv)
 *   5. 推送融合帧到 output_ring → IPC 线程对外发布
 */

#include "gatewayd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>

/* 外部接口: can_reader.c */
extern void can_get_snapshot(can_data_t *out);

void *fusion_thread_fn(void *arg)
{
    (void)arg;
    sensor_frame_t imu_frame, fused;
    uint32_t fused_count = 0;

    /* 打开 LED 设备 */
    pthread_mutex_lock(&g_ctx.led_lock);
    g_ctx.led_fd = open(LED_DEV_PATH, O_WRONLY);
    if (g_ctx.led_fd < 0)
        fprintf(stderr, "[fusion] Warning: cannot open %s, LED disabled\n",
                LED_DEV_PATH);
    else
        printf("[fusion] LED device %s opened\n", LED_DEV_PATH);
    pthread_mutex_unlock(&g_ctx.led_lock);

    printf("[fusion] Thread started\n");

    while (g_ctx.running) {
        /* 从 imu_ring 取一帧 (阻塞等待) */
        if (!ring_pop(&g_ctx.imu_ring, &imu_frame)) {
            usleep(500); /* 没数据，等 0.5ms */
            continue;
        }

        /* 附着 CAN 数据快照 */
        fused = imu_frame;
        can_get_snapshot(&fused.can);

        /* 警报联动: 如果 CAN 发来 0xFF 警报，点亮 LED */
        uint8_t alarm_now = (fused.can.alarm == 0xFF);
        if (alarm_now != fused.alarm_active && g_ctx.led_fd >= 0) {
            pthread_mutex_lock(&g_ctx.led_lock);
            if (g_ctx.led_fd >= 0) {
                char cmd = alarm_now ? '1' : '0';
                write(g_ctx.led_fd, &cmd, 1);
            }
            pthread_mutex_unlock(&g_ctx.led_lock);
            fused.alarm_active = alarm_now;
            printf("[fusion] ALARM %s → LED %s\n",
                   alarm_now ? "ON" : "OFF", alarm_now ? "ON" : "OFF");
        }

        /* 推送到 IPC 输出环形缓冲区 */
        if (!ring_push(&g_ctx.output_ring, &fused))
            g_ctx.ring_drops++;

        fused_count++;
    }

    /* 清理: 关 LED */
    if (g_ctx.led_fd >= 0) {
        char cmd = '0';
        write(g_ctx.led_fd, &cmd, 1);
        close(g_ctx.led_fd);
        g_ctx.led_fd = -1;
    }
    printf("[fusion] Thread stopped (%u fused frames, %u drops)\n",
           fused_count, g_ctx.ring_drops);
    return NULL;
}
