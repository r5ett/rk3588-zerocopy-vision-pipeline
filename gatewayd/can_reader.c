/*
 * can_reader.c — CAN 总线异步监听线程 (epoll + SocketCAN)
 *
 * 监听 can0，解析底盘 CAN 帧:
 *   0x101: 刹车状态 (data[0])
 *   0x201: 车速 / 胎压 (data[0:1] → uint16)
 *   0x050: 紧急警报 (data[0])
 *
 * 使用 epoll 替代 select/read 循环，支持多路复用扩展。
 */

#include "gatewayd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <time.h>
#include <errno.h>

#define MAX_EVENTS 4

/* 全局 CAN 解析状态 (进程级) */
static can_data_t g_can = {0};

void *can_thread_fn(void *arg)
{
    (void)arg;
    int s, epfd;

    s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        perror("[can] socket");
        return NULL;
    }

    struct sockaddr_can addr = { .can_family = AF_CAN };
    struct ifreq ifr;
    strncpy(ifr.ifr_name, CAN_IFACE, IFNAMSIZ - 1);
    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
        perror("[can] ioctl SIOCGIFINDEX");
        close(s);
        return NULL;
    }
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("[can] bind");
        close(s);
        return NULL;
    }

    /* 只收我们关心的三个 ID */
    struct can_filter filters[] = {
        { .can_id = 0x101, .can_mask = 0x7FF },
        { .can_id = 0x201, .can_mask = 0x7FF },
        { .can_id = 0x050, .can_mask = 0x7FF },
    };
    setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters));

    /* epoll */
    epfd = epoll_create1(0);
    if (epfd < 0) {
        perror("[can] epoll_create1");
        close(s);
        return NULL;
    }

    struct epoll_event ev = { .events = EPOLLIN, .data.fd = s };
    epoll_ctl(epfd, EPOLL_CTL_ADD, s, &ev);

    printf("[can] Thread started (epoll on %s, filter: 0x101|0x201|0x050)\n",
           CAN_IFACE);

    struct epoll_event events[MAX_EVENTS];

    while (g_ctx.running) {
        int nfds = epoll_wait(epfd, events, MAX_EVENTS, 100); /* 100ms 超时 */
        if (nfds < 0) {
            if (errno == EINTR) continue;
            perror("[can] epoll_wait");
            break;
        }

        for (int i = 0; i < nfds; i++) {
            struct can_frame frame;

            while (g_ctx.running &&
                   read(s, &frame, sizeof(frame)) == sizeof(frame)) {
                uint32_t id = frame.can_id & CAN_SFF_MASK;

                switch (id) {
                case 0x101:
                    g_can.brake = frame.data[0];
                    break;
                case 0x201:
                    g_can.speed = (float)((frame.data[0] << 8) | frame.data[1]) / 10.0f;
                    break;
                case 0x050:
                    g_can.alarm = frame.data[0];
                    break;
                }

                g_can.frame_count++;
                g_ctx.can_frames_total++;
            }
        }
    }

    close(epfd);
    close(s);
    printf("[can] Thread stopped (%u frames)\n", g_ctx.can_frames_total);
    return NULL;
}

/* 获取当前 CAN 数据的快照 (线程安全: 简单拷贝) */
void can_get_snapshot(can_data_t *out)
{
    __sync_synchronize();
    memcpy(out, &g_can, sizeof(can_data_t));
}
