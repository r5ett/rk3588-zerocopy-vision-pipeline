#!/usr/bin/env python3
"""
性能数据分析与可视化脚本

读取 benchmark 工具生成的 CSV 文件, 计算深度统计指标并生成报告。

用法:
  python3 analyze_results.py spi_raw.csv              # 分析单文件
  python3 analyze_results.py spi_raw.csv can_raw.csv  # 批量分析
  python3 analyze_results.py --html spi_raw.csv       # 生成 HTML 报告
"""

import sys
import csv
import math
import os
from datetime import datetime


def load_csv(path):
    """从 CSV 加载 interval_ns 列 (第二列)."""
    data = []
    with open(path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                ns = float(row.get('interval_ns', row.get('latency_ns', 0)))
                data.append(ns)
            except (ValueError, KeyError):
                continue
    return data


def percentiles(sorted_data, *ps):
    """计算分位数."""
    n = len(sorted_data)
    result = {}
    for p in ps:
        idx = int(n * p / 100.0)
        idx = min(idx, n - 1)
        result[p] = sorted_data[idx]
    return result


def analyze(data):
    """返回统计字典."""
    n = len(data)
    if n == 0:
        return {'count': 0}

    srt = sorted(data)
    total = sum(srt)
    avg = total / n
    var = sum((x - avg) ** 2 for x in srt) / n
    stddev = math.sqrt(var)

    ps = percentiles(srt, 50, 90, 95, 99, 99.9)
    effective_fps = 1e9 / avg if avg > 0 else 0

    # 抖动: stddev / avg
    jitter_pct = (stddev / avg * 100) if avg > 0 else 0

    # 长尾比: P99.9 / P50
    tail_ratio = (ps[99.9] / ps[50]) if ps.get(50, 0) > 0 else 0

    return {
        'count': n,
        'min_ns': srt[0],
        'max_ns': srt[-1],
        'avg_ns': avg,
        'stddev_ns': stddev,
        'p50_ns': ps[50],
        'p90_ns': ps[90],
        'p95_ns': ps[95],
        'p99_ns': ps[99],
        'p99_9_ns': ps[99.9],
        'effective_fps': effective_fps,
        'jitter_pct': jitter_pct,
        'tail_ratio': tail_ratio,
    }


def fmt_ns(ns):
    """友好的时间格式化."""
    if ns < 1000:
        return f"{ns:.1f} ns"
    elif ns < 1_000_000:
        return f"{ns/1000:.1f} µs"
    else:
        return f"{ns/1_000_000:.2f} ms"


def print_report(path, stats):
    """打印单文件分析报告."""
    name = os.path.basename(path)
    print(f"\n{'='*60}")
    print(f"  Analysis: {name}")
    print(f"{'='*60}")

    if stats.get('count', 0) == 0:
        print("  (empty dataset)")
        return

    print(f"  Samples:       {stats['count']:>10,d}")
    print(f"  Effective FPS: {stats['effective_fps']:>10.1f} Hz")
    print(f"  Jitter (σ/μ):  {stats['jitter_pct']:>9.2f}%")
    print(f"  Tail (P99.9/P50): {stats['tail_ratio']:>6.2f}x")
    print()
    print(f"  {'Latency':<12} {'Value':>12}")
    print(f"  {'-'*12} {'-'*12}")
    print(f"  {'Min':<12} {fmt_ns(stats['min_ns']):>12}")
    print(f"  {'Avg':<12} {fmt_ns(stats['avg_ns']):>12}")
    print(f"  {'Max':<12} {fmt_ns(stats['max_ns']):>12}")
    print(f"  {'StdDev':<12} {fmt_ns(stats['stddev_ns']):>12}")
    print(f"  {'P50':<12} {fmt_ns(stats['p50_ns']):>12}")
    print(f"  {'P90':<12} {fmt_ns(stats['p90_ns']):>12}")
    print(f"  {'P95':<12} {fmt_ns(stats['p95_ns']):>12}")
    print(f"  {'P99':<12} {fmt_ns(stats['p99_ns']):>12}")
    print(f"  {'P99.9':<12} {fmt_ns(stats['p99_9_ns']):>12}")

    # 质量评级
    print()
    if stats['jitter_pct'] < 5:
        print("  🟢 Quality: EXCELLENT — jitter < 5%")
    elif stats['jitter_pct'] < 15:
        print("  🟡 Quality: GOOD — jitter < 15%")
    elif stats['jitter_pct'] < 30:
        print("  🟠 Quality: FAIR — jitter < 30%")
    else:
        print("  🔴 Quality: POOR — jitter > 30%, investigate IRQ latency")


def generate_html(paths, output_path="benchmark_report.html"):
    """生成 HTML 报告."""
    title = f"RK3588 Benchmark Report — {datetime.now().strftime('%Y-%m-%d %H:%M')}"
    sections = []

    for path in paths:
        name = os.path.basename(path)
        data = load_csv(path)
        stats = analyze(data)
        if stats.get('count', 0) == 0:
            continue

        sections.append(f"""
        <section>
            <h2>{name}</h2>
            <table>
                <tr><td>Samples</td><td>{stats['count']:,}</td></tr>
                <tr><td>Effective FPS</td><td>{stats['effective_fps']:.1f} Hz</td></tr>
                <tr><td>Jitter (σ/μ)</td><td>{stats['jitter_pct']:.2f}%</td></tr>
                <tr><td>Min</td><td>{fmt_ns(stats['min_ns'])}</td></tr>
                <tr><td>Avg</td><td>{fmt_ns(stats['avg_ns'])}</td></tr>
                <tr><td>Max</td><td>{fmt_ns(stats['max_ns'])}</td></tr>
                <tr><td>P50</td><td>{fmt_ns(stats['p50_ns'])}</td></tr>
                <tr><td>P95</td><td>{fmt_ns(stats['p95_ns'])}</td></tr>
                <tr><td>P99</td><td>{fmt_ns(stats['p99_ns'])}</td></tr>
                <tr><td>P99.9</td><td>{fmt_ns(stats['p99_9_ns'])}</td></tr>
            </table>
        </section>""")

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <title>{title}</title>
    <style>
        body {{ font-family: 'Segoe UI', sans-serif; max-width: 900px;
               margin: 40px auto; padding: 20px; background: #f8f9fa; }}
        h1 {{ color: #2c3e50; border-bottom: 3px solid #3498db; padding-bottom: 10px; }}
        h2 {{ color: #2980b9; margin-top: 30px; }}
        table {{ border-collapse: collapse; width: 100%; margin: 15px 0; }}
        td, th {{ border: 1px solid #ddd; padding: 8px 15px; text-align: left; }}
        tr:nth-child(even) {{ background: #f2f2f2; }}
        td:first-child {{ font-weight: bold; width: 140px; }}
        section {{ background: white; padding: 20px; margin: 20px 0;
                   border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }}
    </style>
</head>
<body>
    <h1>{title}</h1>
    {''.join(sections)}
    <footer style="margin-top:40px; color:#888; font-size:12px;">
        Generated by analyze_results.py
    </footer>
</body>
</html>"""

    with open(output_path, 'w') as f:
        f.write(html)
    print(f"\n📄 HTML report: {output_path}")


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 analyze_results.py [--html] file1.csv [file2.csv ...]")
        sys.exit(1)

    html_mode = False
    paths = []

    for arg in sys.argv[1:]:
        if arg == '--html':
            html_mode = True
        elif os.path.isfile(arg):
            paths.append(arg)
        else:
            print(f"⚠️  Skipping (not a file): {arg}")

    if not paths:
        print("No valid CSV files provided.")
        sys.exit(1)

    for path in paths:
        data = load_csv(path)
        stats = analyze(data)
        print_report(path, stats)

    if html_mode:
        generate_html(paths)

    print(f"\n✅ Analyzed {len(paths)} file(s).")


if __name__ == '__main__':
    main()
