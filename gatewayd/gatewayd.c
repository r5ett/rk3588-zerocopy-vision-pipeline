/*
 * gatewayd.c — 主入口：后台化、信号处理、线程生命周期管理
 *
 * 用法:
 *   sudo ./gatewayd                     # 前台运行
 *   sudo ./gatewayd -d                  # 后台守护进程
 *   sudo ./gatewayd -d -p /run/gw.pid   # 指定 pid 文件
 */

#define _GNU_SOURCE
#include "gatewayd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/signalfd.h>
#include <fcntl.h>
#include <getopt.h>
#include <time.h>

/* ==================== 全局变量 ==================== */
gateway_ctx_t g_ctx = {
    .running  = true,
    .led_fd   = -1,
    .ipc_fd   = -1,
};
static const char *pidfile = "/var/run/gatewayd.pid";

/* ==================== daemonize() ==================== */
static void daemonize(void)
{
    pid_t pid = fork();
    if (pid < 0)  { perror("fork"); exit(1); }
    if (pid > 0)  { printf("%d\n", pid); exit(0); } /* 父进程退出 */

    setsid();
    umask(0);
    chdir("/");

    /* 重定向标准 IO 到 /dev/null */
    int fd = open("/dev/null", O_RDWR);
    if (fd >= 0) {
        dup2(fd, STDIN_FILENO);
        dup2(fd, STDOUT_FILENO);
        dup2(fd, STDERR_FILENO);
        if (fd > 2) close(fd);
    }

    /* 写 pid 文件 */
    FILE *fp = fopen(pidfile, "w");
    if (fp) {
        fprintf(fp, "%d\n", getpid());
        fclose(fp);
    }
}

/* ==================== 信号处理 (signalfd) ==================== */
static int setup_signalfd(void)
{
    sigset_t mask;
    sigemptyset(&mask);
    sigaddset(&mask, SIGINT);
    sigaddset(&mask, SIGTERM);
    sigaddset(&mask, SIGHUP);
    sigprocmask(SIG_BLOCK, &mask, NULL);
    return signalfd(-1, &mask, SFD_CLOEXEC);
}

/* 各模块入口 (定义在各自的 .c 文件中) */
extern void *spi_thread_fn(void *arg);
extern void *can_thread_fn(void *arg);
extern void *fusion_thread_fn(void *arg);
extern void *ipc_thread_fn(void *arg);
extern int  ipc_init(void);
extern void ipc_cleanup(void);

/* ==================== main() ==================== */
static void usage(const char *p)
{
    fprintf(stderr, "Usage: %s [-d] [-p PIDFILE] [-h]\n"
            "  -d  Daemonize (run in background)\n"
            "  -p  PID file path (default: /var/run/gatewayd.pid)\n"
            "  -h  Show this help\n", p);
}

int main(int argc, char *argv[])
{
    int daemon = 0, opt;

    while ((opt = getopt(argc, argv, "dp:h")) != -1) {
        switch (opt) {
        case 'd': daemon = 1; break;
        case 'p': pidfile = optarg; break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }

    if (geteuid() != 0) {
        fprintf(stderr, "gatewayd: must run as root (needs /dev/h7_mmap, /dev/led_drv, can0)\n");
        return 1;
    }

    /* 忽略 SIGPIPE: 客户端断开时 write() 返回 EPIPE 而非杀进程 */
    signal(SIGPIPE, SIG_IGN);

    if (daemon) daemonize();

    printf("[gatewayd] Starting HeteroCore Gateway Daemon (PID %d)\n", getpid());

    /* 初始化信号 */
    int sfd = setup_signalfd();
    if (sfd < 0) { perror("signalfd"); return 1; }

    /* 初始化 IPC */
    if (ipc_init() < 0) {
        fprintf(stderr, "[gatewayd] IPC init failed, continuing without clients\n");
    }

    /* 启动工作线程 */
    pthread_t spi_tid, can_tid, fusion_tid, ipc_tid;
    pthread_create(&spi_tid,    NULL, spi_thread_fn,    NULL);
    pthread_create(&can_tid,    NULL, can_thread_fn,    NULL);
    pthread_create(&fusion_tid, NULL, fusion_thread_fn, NULL);
    pthread_create(&ipc_tid,    NULL, ipc_thread_fn,    NULL);

    printf("[gatewayd] All threads started. SPI + CAN + Fusion + IPC running.\n");

    /* 主循环：等待信号 */
    while (g_ctx.running) {
        struct signalfd_siginfo si;
        ssize_t n = read(sfd, &si, sizeof(si));
        if (n != sizeof(si)) break;

        switch (si.ssi_signo) {
        case SIGINT:
        case SIGTERM:
            printf("\n[gatewayd] Shutting down...\n");
            g_ctx.running = false;
            break;
        case SIGHUP:
            printf("[gatewayd] SIGHUP received (reload config stub)\n");
            break;
        }
    }

    /* 等待线程退出 */
    printf("[gatewayd] Waiting for threads...\n");
    g_ctx.running = false;
    pthread_join(spi_tid,    NULL);
    pthread_join(can_tid,    NULL);
    pthread_join(fusion_tid, NULL);
    pthread_join(ipc_tid,    NULL);

    ipc_cleanup();
    close(sfd);
    unlink(pidfile);

    printf("[gatewayd] Goodbye.\n");
    return 0;
}
