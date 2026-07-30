/*
 * CAN 总线端到端延迟测量工具
 *
 * 测量方式:
 *   A. 本地回环测试 (Loopback): 发 CAN 帧 → 收 CAN 帧, 测 RTT
 *   B. 外部节点测试: 收外部 STM32 发来的 CAN 帧, 测量帧间隔 jitter
 *      (需要在 STM32 端配合: 帧中携带发送时间戳或固定周期发送)
 *
 * 用法:
 *   sudo ./can_latency --iface can0 --mode loopback --count 1000
 *   sudo ./can_latency --iface can0 --mode listen  --count 2000
 *   sudo ./can_latency --iface can0 --mode listen  --count 5000 -o can_raw.csv
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <math.h>
#include <errno.h>
#include <getopt.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

/* ---- 统计结构 ---- */
typedef struct {
    double min_us, max_us, avg_us, stddev_us;
    double p50_us, p95_us, p99_us;
    uint64_t samples, lost;
    double elapsed_s;
} can_stats_t;

static inline double tick_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e9 + ts.tv_nsec;
}

static int cmp_d(const void *a, const void *b)
{
    double d = *(const double *)a - *(const double *)b;
    return (d > 0) - (d < 0);
}

static void analyze(double *data, uint64_t n, double elapsed, can_stats_t *s)
{
    if (n == 0) { memset(s, 0, sizeof(*s)); return; }
    qsort(data, n, sizeof(double), cmp_d);

    double sum = 0, varsum = 0;
    for (uint64_t i = 0; i < n; i++) sum += data[i];
    double mean = sum / n;
    for (uint64_t i = 0; i < n; i++) {
        double d = data[i] - mean;
        varsum += d * d;
    }

    s->samples    = n;
    s->elapsed_s  = elapsed;
    s->min_us     = data[0] / 1000.0;
    s->max_us     = data[n - 1] / 1000.0;
    s->avg_us     = mean / 1000.0;
    s->stddev_us  = sqrt(varsum / n) / 1000.0;
    s->p50_us     = data[n / 2] / 1000.0;
    s->p95_us     = data[(uint64_t)(n * 0.95)] / 1000.0;
    s->p99_us     = data[(uint64_t)(n * 0.99)] / 1000.0;
}

static void print_stats(const char *title, can_stats_t *s)
{
    printf("\n╔══════════════════════════════════════════╗\n");
    printf("║  CAN Latency: %-26s ║\n", title);
    printf("╠══════════════════════════════════════════╣\n");
    printf("║ Samples: %8lu   Elapsed: %6.1f s     ║\n",
           (unsigned long)s->samples, s->elapsed_s);
    printf("║ Lost:    %8lu                         ║\n",
           (unsigned long)s->lost);
    printf("╠══════════════════════════════════════════╣\n");
    printf("║ latency (us):                           ║\n");
    printf("║   Min:  %8.1f       Avg:  %8.1f    ║\n",
           s->min_us, s->avg_us);
    printf("║   Max:  %8.1f       σ:    %8.1f    ║\n",
           s->max_us, s->stddev_us);
    printf("║   P50:  %8.1f       P95:  %8.1f    ║\n",
           s->p50_us, s->p95_us);
    printf("║   P99:  %8.1f                         ║\n", s->p99_us);
    printf("╚══════════════════════════════════════════╝\n");
}

static void save_csv(const char *path, double *data, uint64_t n)
{
    FILE *f = fopen(path, "w");
    if (!f) { perror("fopen"); return; }
    fprintf(f, "sample,latency_ns,latency_us\n");
    for (uint64_t i = 0; i < n; i++)
        fprintf(f, "%lu,%.0f,%.3f\n", (unsigned long)i, data[i],
                data[i] / 1000.0);
    fclose(f);
    printf("📊 CSV → %s\n", path);
}

/* ================================================================
 * Mode A: Loopback — 测量本地 CAN 协议栈 RTT
 * ================================================================ */
static int mode_loopback(const char *iface, int count, const char *csv)
{
    printf("\n┌── CAN Loopback RTT Test ───────────────────┐\n");

    int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) { perror("socket"); return -1; }

    /* 启用回环 */
    int loopback = 1;
    setsockopt(s, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &loopback, sizeof(loopback));

    /* 设置接收超时 */
    struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_can addr = { .can_family = AF_CAN };
    struct ifreq ifr;
    strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
    ioctl(s, SIOCGIFINDEX, &ifr);
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr));

    double *rtts = malloc((size_t)count * sizeof(double));
    if (!rtts) { close(s); return -1; }

    uint64_t idx = 0, lost = 0;
    double t0 = tick_ns();

    for (int i = 0; i < count && idx < (uint64_t)count; i++) {
        struct can_frame tx_frame = {
            .can_id  = 0x7FF,
            .can_dlc = 8,
            .data    = {0,0,0,0,0,0,0,0}
        };
        *(uint64_t *)tx_frame.data = (uint64_t)i;

        double send_ts = tick_ns();
        if (write(s, &tx_frame, sizeof(tx_frame)) != sizeof(tx_frame)) {
            lost++;
            continue;
        }

        /* 立即收——loopback 帧在同一 socket buffer 里 */
        struct can_frame rx_frame;
        ssize_t n = read(s, &rx_frame, sizeof(rx_frame));
        double recv_ts = tick_ns();

        if (n == sizeof(rx_frame) &&
            rx_frame.can_id == 0x7FF &&
            *(uint64_t *)rx_frame.data == (uint64_t)i) {
            rtts[idx++] = recv_ts - send_ts;
        } else {
            lost++;
        }

        /* 小延时防止 socket buffer 溢出 */
        usleep(200);
    }
    double t1 = tick_ns();
    close(s);

    can_stats_t stats = { .lost = lost };
    analyze(rtts, idx, (t1 - t0) / 1e9, &stats);
    print_stats("Local Loopback RTT (socket→driver→socket)", &stats);

    if (csv) save_csv(csv, rtts, idx);
    free(rtts);

    printf("  ⚠️  Loopback RTT measures CAN stack latency, NOT wire latency.\n");
    printf("  💡 For true end-to-end latency, run mode=listen with STM32\n");
    printf("     sending fixed-interval frames with embedded timestamps.\n");
    return 0;
}

/* ================================================================
 * Mode B: Listen — 测量外部节点报文接收间隔 jitter
 *
 * 适用于 STM32 以固定频率 (如 100Hz) 发送 CAN 报文的场景。
 * 测量接收间隔的 jitter = 实际链路延迟抖动 + 发送端抖动
 * ================================================================ */
static int mode_listen(const char *iface, int count, const char *csv)
{
    printf("\n┌── CAN Listen Jitter Test ───────────────────┐\n");
    printf("│  Measuring inter-frame interval jitter       │\n");
    printf("│  (Expects fixed-rate CAN frames from STM32)  │\n");

    int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) { perror("socket"); return -1; }

    struct sockaddr_can addr = { .can_family = AF_CAN };
    struct ifreq ifr;
    strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
    ioctl(s, SIOCGIFINDEX, &ifr);
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr));

    double *intervals = malloc((size_t)count * sizeof(double));
    if (!intervals) { close(s); return -1; }

    uint64_t idx = 0, lost = 0;
    struct can_frame frame;
    double last_ts = 0;
    int first = 1;
    double t0 = tick_ns();

    printf("  Listening on %s (all IDs, blocking mode)...\n", iface);

    while (idx < (uint64_t)count) {
        ssize_t n = read(s, &frame, sizeof(frame));
        if (n == sizeof(frame)) {
            double now = tick_ns();
            if (!first)
                intervals[idx++] = now - last_ts;
            else
                first = 0;
            last_ts = now;
            if ((idx & 0x3F) == 0)
                printf("\r  received: %lu frames", (unsigned long)idx);
        }
    }
    double t1 = tick_ns();
    close(s);

    can_stats_t stats = { .lost = lost };
    analyze(intervals, idx, (t1 - t0) / 1e9, &stats);
    print_stats("Receive Interval Jitter", &stats);

    if (csv) save_csv(csv, intervals, idx);
    free(intervals);

    printf("  💡 Jitter = local scheduling jitter + STM32 TX jitter +\n");
    printf("     CAN bus arbitration delay. If STM32 sends at exactly\n");
    printf("     100Hz, avg interval should be ~10000us.\n");
    return 0;
}

/* ================================================================ */
static void usage(const char *p)
{
    fprintf(stderr,
        "Usage: %s [OPTIONS]\n"
        "  -i, --iface NAME    CAN interface (default: can0)\n"
        "  -m, --mode MODE     loopback | listen (default: listen)\n"
        "  -n, --count N       Sample count (default: 2000)\n"
        "  -o, --output PATH   Save raw CSV\n"
        "  -h, --help          Show help\n", p);
}

int main(int argc, char *argv[])
{
    const char *iface = "can0";
    const char *mode  = "listen";
    const char *csv   = NULL;
    int count = 2000;

    static struct option lopts[] = {
        {"iface",  1, 0, 'i'}, {"mode",   1, 0, 'm'},
        {"count",  1, 0, 'n'}, {"output", 1, 0, 'o'},
        {"help",   0, 0, 'h'}, {0, 0, 0, 0}
    };
    int c;
    while ((c = getopt_long(argc, argv, "i:m:n:o:h", lopts, NULL)) != -1) {
        switch (c) {
        case 'i': iface = optarg;       break;
        case 'm': mode  = optarg;       break;
        case 'n': count = atoi(optarg); break;
        case 'o': csv   = optarg;       break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }

    if (geteuid() != 0) {
        fprintf(stderr, "❗ Need root (sudo) for raw CAN socket.\n");
        return 1;
    }

    printf("╔════════════════════════════════════════╗\n");
    printf("║  CAN Bus Latency Benchmark            ║\n");
    printf("║  Interface: %-6s  Mode: %-10s     ║\n", iface, mode);
    printf("║  Samples: %-6d                       ║\n", count);
    printf("╚════════════════════════════════════════╝\n");

    if (strcmp(mode, "loopback") == 0)
        return mode_loopback(iface, count, csv);
    else if (strcmp(mode, "listen") == 0)
        return mode_listen(iface, count, csv);
    else {
        fprintf(stderr, "Unknown mode: %s (use loopback or listen)\n", mode);
        return 1;
    }
}
