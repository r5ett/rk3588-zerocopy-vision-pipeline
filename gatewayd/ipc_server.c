/*
 * ipc_server.c — Unix Domain Socket IPC 服务
 *
 * 对外提供 JSON 格式的融合传感器数据。
 * 客户端连接 → 持续接收实时数据帧 → 断开。
 *
 * JSON 格式 (每帧一行):
 * {"ts_ns":1234567890,"acc_x":0.01,"acc_y":-0.02,"acc_z":0.98,
 *  "pitch":0.5,"roll":-1.2,"speed":60.0,"brake":0,"alarm":0,
 *  "spi_frame":12345,"can_frame":67}
 */

#include "gatewayd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/epoll.h>
#include <errno.h>

#define MAX_CLIENTS 8
#define JSON_BUF_LEN 512

static int listen_fd = -1;
static int client_fds[MAX_CLIENTS];
static int epfd = -1;

static int make_json(const sensor_frame_t *f, char *buf, size_t len)
{
    return snprintf(buf, len,
        "{\"ts_ns\":%lu,\"acc_x\":%.2f,\"acc_y\":%.2f,\"acc_z\":%.2f,"
        "\"pitch\":%.2f,\"roll\":%.2f,"
        "\"speed\":%.1f,\"brake\":%u,\"alarm\":%u,"
        "\"spi_frame\":%u,\"can_frame\":%u}\n",
        (unsigned long)f->ts_ns,
        f->imu.acc_x, f->imu.acc_y, f->imu.acc_z,
        f->imu.pitch, f->imu.roll,
        f->can.speed, f->can.brake, f->can.alarm,
        f->imu.frame_count, f->can.frame_count);
}

/* 接受新客户端 */
static void accept_client(void)
{
    int fd = accept(listen_fd, NULL, NULL);
    if (fd < 0) return;

    /* 设置非阻塞 */
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (client_fds[i] <= 0) {
            client_fds[i] = fd;
            struct epoll_event ev = { .events = 0, .data.fd = fd };
            epoll_ctl(epfd, EPOLL_CTL_ADD, fd, &ev);
            printf("[ipc] Client connected (fd=%d, slot %d)\n", fd, i);
            return;
        }
    }
    /* 满了 */
    fprintf(stderr, "[ipc] Client rejected (max %d connections)\n",
            MAX_CLIENTS);
    close(fd);
}

/* 移除断开的客户端 */
static void remove_client(int fd)
{
    epoll_ctl(epfd, EPOLL_CTL_DEL, fd, NULL);
    close(fd);
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (client_fds[i] == fd) {
            client_fds[i] = -1;
            printf("[ipc] Client disconnected (fd=%d, slot %d)\n", fd, i);
            break;
        }
    }
}

/* 广播一帧数据给所有客户端 */
static void broadcast_frame(const sensor_frame_t *f)
{
    char buf[JSON_BUF_LEN];
    int len = make_json(f, buf, sizeof(buf));
    if (len <= 0 || len >= (int)sizeof(buf)) return;

    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (client_fds[i] > 0) {
            ssize_t n = send(client_fds[i], buf, (size_t)len, MSG_NOSIGNAL);
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                remove_client(client_fds[i]);
            }
        }
    }
}

/* ---- 对外接口 ---- */
int ipc_init(void)
{
    struct sockaddr_un addr;

    unlink(IPC_SOCK_PATH);

    listen_fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        perror("[ipc] socket");
        return -1;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, IPC_SOCK_PATH, sizeof(addr.sun_path) - 1);

    if (bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("[ipc] bind");
        close(listen_fd);
        return -1;
    }

    if (listen(listen_fd, 5) < 0) {
        perror("[ipc] listen");
        close(listen_fd);
        return -1;
    }

    /* 设置非阻塞 */
    int flags = fcntl(listen_fd, F_GETFL, 0);
    fcntl(listen_fd, F_SETFL, flags | O_NONBLOCK);

    epfd = epoll_create1(0);
    struct epoll_event ev = { .events = EPOLLIN, .data.fd = listen_fd };
    epoll_ctl(epfd, EPOLL_CTL_ADD, listen_fd, &ev);

    for (int i = 0; i < MAX_CLIENTS; i++)
        client_fds[i] = -1;

    g_ctx.ipc_fd = listen_fd;
    printf("[ipc] Listening on %s\n", IPC_SOCK_PATH);
    return 0;
}

void ipc_cleanup(void)
{
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (client_fds[i] > 0) close(client_fds[i]);
    }
    if (listen_fd >= 0) close(listen_fd);
    if (epfd >= 0) close(epfd);
    unlink(IPC_SOCK_PATH);
}

/* IPC 主线程 */
void *ipc_thread_fn(void *arg)
{
    (void)arg;
    sensor_frame_t frame;
    struct epoll_event events[16];

    printf("[ipc] Thread started\n");

    while (g_ctx.running) {
        /* 1. 处理新连接 (非阻塞) */
        int nfds = epoll_wait(epfd, events, 16, 5); /* 5ms 超时 */
        for (int i = 0; i < nfds; i++) {
            if (events[i].data.fd == listen_fd)
                accept_client();
            /* 客户端断开由 write 时的错误处理 */
        }

        /* 2. 从 output_ring 取帧并广播 */
        while (ring_pop(&g_ctx.output_ring, &frame))
            broadcast_frame(&frame);
    }

    printf("[ipc] Thread stopped\n");
    return NULL;
}
