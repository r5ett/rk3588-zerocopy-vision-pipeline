/*
 * SPI mmap 零拷贝通道性能基准测试
 *
 * 测量内容：
 *   1. 帧间间隔 (inter-frame jitter) 的 min/max/avg/stddev + 分位数
 *   2. mmap vs read() 两种读取路径的延迟对比
 *   3. 有效吞吐量 (effective throughput in KB/s)
 *
 * 用法：
 *   sudo ./spi_bench --samples 5000                    # 仅 mmap
 *   sudo ./spi_bench --samples 5000 --compare          # mmap vs read
 *   sudo ./spi_bench -n 10000 -o spi_raw.csv           # 保存原始数据
 *
 * 注意: read() 对比测试需要将驱动 fd 设为非阻塞 (fcntl O_NONBLOCK),
 *       以测量真正的 copy_to_user 路径开销，而非阻塞等待时间。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <time.h>
#include <math.h>
#include <errno.h>
#include <getopt.h>

/* ---- 驱动共享内存布局 (必须与 spi_drv.c 完全一致) ---- */
#define SPI_DATA_LEN    32
#define MAX_FRAMES      100
#define PAGE_SIZE       4096

struct h7_mmap_ctrl {
    volatile uint32_t head_idx;
    volatile uint32_t update_count;
    uint8_t tx_dummy[SPI_DATA_LEN];
    uint8_t buffer[MAX_FRAMES][SPI_DATA_LEN];
};

/* ---- 统计结果 ---- */
typedef struct {
    const char *method;
    double min_us, max_us, avg_us, stddev_us;
    double p50_us, p95_us, p99_us;
    double throughput_kbps, effective_fps;
    uint64_t samples;
    double elapsed_s;
} bench_result_t;

/* ---- 纳秒时钟 ---- */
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

/* 从间隔数组计算统计量 */
static void analyze(double *intervals, uint64_t n, double elapsed_s,
                    bench_result_t *r)
{
    if (n == 0) { memset(r, 0, sizeof(*r)); return; }

    qsort(intervals, n, sizeof(double), cmp_d);

    double sum = 0;
    for (uint64_t i = 0; i < n; i++) sum += intervals[i];

    double mean = sum / n, varsum = 0;
    for (uint64_t i = 0; i < n; i++) {
        double d = intervals[i] - mean;
        varsum += d * d;
    }

    r->samples      = n;
    r->elapsed_s    = elapsed_s;
    r->min_us       = intervals[0] / 1000.0;
    r->max_us       = intervals[n - 1] / 1000.0;
    r->avg_us       = mean / 1000.0;
    r->stddev_us    = sqrt(varsum / n) / 1000.0;
    r->p50_us       = intervals[n / 2] / 1000.0;
    r->p95_us       = intervals[(uint64_t)(n * 0.95)] / 1000.0;
    r->p99_us       = intervals[(uint64_t)(n * 0.99)] / 1000.0;
    r->throughput_kbps = (n * SPI_DATA_LEN) / (elapsed_s * 1024.0);
    r->effective_fps   = (r->avg_us > 0) ? 1e6 / r->avg_us : 0;
}

/* ---- 格式化打印 ---- */
static void print_result(const bench_result_t *r)
{
    printf("  %-25s %8lu frames, %6.1f s,  %7.1f KB/s,  %6.1f Hz\n",
           r->method, (unsigned long)r->samples, r->elapsed_s,
           r->throughput_kbps, r->effective_fps);
    printf("    latency (us): min=%6.1f  avg=%6.1f  max=%6.1f  σ=%5.1f\n",
           r->min_us, r->avg_us, r->max_us, r->stddev_us);
    printf("    percentile:   P50=%6.1f  P95=%6.1f  P99=%6.1f\n",
           r->p50_us, r->p95_us, r->p99_us);
}

/* ---- 保存原始 CSV ---- */
static void save_csv(const char *path, double *data, uint64_t n)
{
    FILE *f = fopen(path, "w");
    if (!f) { perror("fopen"); return; }
    fprintf(f, "sample,interval_ns,interval_us\n");
    for (uint64_t i = 0; i < n; i++)
        fprintf(f, "%lu,%.0f,%.3f\n", (unsigned long)i, data[i],
                data[i] / 1000.0);
    fclose(f);
    printf("  📊 Raw CSV → %s\n", path);
}

/* ================================================================
 * 测试 A: mmap 零拷贝路径
 * ================================================================ */
static int test_mmap(int fd, int N, const char *csv, bench_result_t *out)
{
    printf("\n┌── MMAP (zero-copy) ──────────────────────────┐\n");

    struct h7_mmap_ctrl *ctrl = mmap(NULL, PAGE_SIZE,
                                      PROT_READ, MAP_SHARED, fd, 0);
    if (ctrl == MAP_FAILED) { perror("mmap"); return -1; }

    double *intervals = malloc((size_t)N * sizeof(double));
    if (!intervals) { munmap(ctrl, PAGE_SIZE); return -1; }

    /* 等第一帧 */
    uint32_t last = ctrl->update_count;
    while (ctrl->update_count == last) usleep(500);
    last = ctrl->update_count;

    double t0 = tick_ns(), prev = t0;
    uint64_t idx = 0;

    while (idx < (uint64_t)N) {
        uint32_t cur = ctrl->update_count;
        if (cur != last) {
            double now = tick_ns();
            intervals[idx++] = now - prev;
            prev = now;
            last = cur;
        }
    }
    double t1 = tick_ns();
    munmap(ctrl, PAGE_SIZE);

    out->method = "mmap (DMA → userspace, zero copy)";
    analyze(intervals, idx, (t1 - t0) / 1e9, out);
    print_result(out);
    if (csv) save_csv(csv, intervals, idx);
    free(intervals);
    return 0;
}

/* ================================================================
 * 测试 B: read() 路径 — 测量单次 read() + copy_to_user 耗时
 *
 * 对比逻辑:
 *   mmap:  用户态直接读 DMA 内存 (无 syscall, 无拷贝)
 *   read(): 用户态调用 read() → 内核 copy_to_user → 返回
 *
 *   mmap 路径的"数据访问时间"为纯内存访问 (~ns 级, 可忽略)
 *   read() 路径包含: syscall 上下文切换 + copy_to_user(32B)
 * ================================================================ */
static int test_read(int fd, int N, bench_result_t *out)
{
    printf("\n┌── read() copy_to_user overhead ───────────────┐\n");

    struct h7_mmap_ctrl *ctrl = mmap(NULL, PAGE_SIZE,
                                      PROT_READ, MAP_SHARED, fd, 0);
    if (ctrl == MAP_FAILED) { perror("mmap for polling"); return -1; }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    double *durations = malloc((size_t)N * sizeof(double));
    if (!durations) { munmap(ctrl, PAGE_SIZE); return -1; }

    uint32_t last = ctrl->update_count;
    while (ctrl->update_count == last) usleep(500);
    last = ctrl->update_count;

    double t0 = tick_ns();
    uint64_t idx = 0;
    uint8_t buf[SPI_DATA_LEN];

    while (idx < (uint64_t)N) {
        uint32_t cur = ctrl->update_count;
        if (cur != last) {
            double r0 = tick_ns();
            if (read(fd, buf, sizeof(buf)) == sizeof(buf))
                durations[idx++] = tick_ns() - r0;
            last = cur;
        }
    }
    double t1 = tick_ns();
    munmap(ctrl, PAGE_SIZE);

    out->method = "read() syscall + copy_to_user(32B)";
    analyze(durations, idx, (t1 - t0) / 1e9, out);
    print_result(out);
    free(durations);
    return 0;
}

/* ================================================================
 * 对比报告
 * ================================================================ */
static void print_comparison(const bench_result_t *mmap_interval,
                              const bench_result_t *read_overhead)
{
    printf("\n");
    printf("╔══════════════════════════════════════════════════════╗\n");
    printf("║         MMAP vs read() 数据访问路径对比              ║\n");
    printf("╠══════════════════════════════════════════════════════╣\n");
    printf("║ Speed: %.1f Hz (%.1f KB/s)                          ║\n",
           mmap_interval->effective_fps, mmap_interval->throughput_kbps);
    printf("║ Inter-frame jitter: σ=%.0f us (%.1f%% of mean)       ║\n",
           mmap_interval->stddev_us,
           mmap_interval->stddev_us / mmap_interval->avg_us * 100);
    printf("╠══════════════════════════════════════════════════════╣\n");
    printf("║ Per-frame data access cost:                          ║\n");
    printf("║   mmap:      ~0 ns   (DMA buf mapped, no syscall)    ║\n");
    printf("║   read():   %5.1f us  (syscall + copy_to_user 32B)  ║\n",
           read_overhead->avg_us);
    printf("║                                                      ║\n");
    printf("║ copy_to_user overhead: %5.1f us per 32B              ║\n",
           read_overhead->avg_us);
    printf("║ CPU time saved @ %.0f Hz: %.2f ms/s                 ║\n",
           mmap_interval->effective_fps,
           read_overhead->avg_us * mmap_interval->effective_fps / 1000.0);
    printf("║                                                      ║\n");
    printf("║ Note: per-frame savings are small for 32B frames.    ║\n");
    printf("║ The real win is architectural: no syscall per frame, ║\n");
    printf("║ DMA buffer shared across processes (MAP_SHARED),     ║\n");
    printf("║ and savings scale linearly with frame size.          ║\n");
    printf("╚══════════════════════════════════════════════════════╝\n");
}

/* ================================================================
 * 主入口
 * ================================================================ */
static void usage(const char *p)
{
    fprintf(stderr,
        "Usage: %s [OPTIONS]\n"
        "  -d, --device PATH   Device node (default: /dev/h7_mmap)\n"
        "  -n, --samples N     Frame count (default: 5000)\n"
        "  -o, --output PATH   Save raw CSV to PATH\n"
        "  -c, --compare       Benchmark both mmap and read()\n"
        "  -h, --help          Show this help\n", p);
}

int main(int argc, char *argv[])
{
    const char *dev   = "/dev/h7_mmap";
    const char *csv   = NULL;
    int N = 5000;
    int compare = 0;

    static struct option lopts[] = {
        {"device",  1, 0, 'd'}, {"samples", 1, 0, 'n'},
        {"output",  1, 0, 'o'}, {"compare", 0, 0, 'c'},
        {"help",    0, 0, 'h'}, {0, 0, 0, 0}
    };
    int c;
    while ((c = getopt_long(argc, argv, "d:n:o:ch", lopts, NULL)) != -1) {
        switch (c) {
        case 'd': dev = optarg;        break;
        case 'n': N = atoi(optarg);    break;
        case 'o': csv = optarg;        break;
        case 'c': compare = 1;         break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }

    if (geteuid() != 0) {
        fprintf(stderr, "❗ Need root (sudo). mmap /dev/h7_mmap requires privilege.\n");
        return 1;
    }

    printf("╔═══════════════════════════════════════════════╗\n");
    printf("║  SPI mmap Benchmark — %s ║\n", dev);
    printf("║  Frame size: %d bytes  Samples: %d             ║\n",
           SPI_DATA_LEN, N);
    printf("╚═══════════════════════════════════════════════╝\n");

    int fd = open(dev, O_RDWR);
    if (fd < 0) { perror(dev); return 1; }

    bench_result_t r_mmap, r_read;

    if (test_mmap(fd, N, csv, &r_mmap) != 0) { close(fd); return 1; }

    if (compare) {
        if (test_read(fd, N, &r_read) == 0)
            print_comparison(&r_mmap, &r_read);
    }

    close(fd);

    printf("\n┌── Tips ──────────────────────────────────────┐\n");
    printf("│ Run this in parallel for IRQ stats:           │\n");
    printf("│   sudo perf stat -e irq:irq_handler_entry \\   │\n");
    printf("│       -e kmem:mm_page_alloc -a sleep 10       │\n");
    printf("│                                               │\n");
    printf("│ Run this for cache-miss analysis:             │\n");
    printf("│   sudo perf stat -e cache-misses,cache-       │\n");
    printf("│       references ./spi_bench -n 10000         │\n");
    printf("└───────────────────────────────────────────────┘\n");

    return 0;
}
