#!/bin/bash
# =============================================================================
# SPI 中断 + DMA 性能 profiling (使用 Linux perf)
#
# 用法:
#   sudo ./perf_measure.sh              # 10 秒综合采样
#   sudo ./perf_measure.sh -t 30        # 30 秒采样
#   sudo ./perf_measure.sh --flamegraph # 生成火焰图 (需要 FlameGraph 工具)
# =============================================================================

set -euo pipefail

DURATION=10
DO_FLAMEGRAPH=0
OUTPUT_DIR="./perf_results"
PERF_DATA="${OUTPUT_DIR}/perf.data"
PERF_REPORT="${OUTPUT_DIR}/perf_report.txt"

usage() {
    cat <<EOF
Usage: $0 [OPTIONS]

Options:
  -t, --time SECONDS   Sampling duration (default: 10)
  -f, --flamegraph     Generate flamegraph (requires FlameGraph scripts)
  -o, --output DIR     Output directory (default: ./perf_results)
  -h, --help           Show help
EOF
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        -t|--time)       DURATION="$2"; shift 2 ;;
        -f|--flamegraph) DO_FLAMEGRAPH=1; shift ;;
        -o|--output)     OUTPUT_DIR="$2"; shift 2 ;;
        -h|--help)       usage ;;
        *) echo "Unknown: $1"; usage ;;
    esac
done

mkdir -p "$OUTPUT_DIR"

# ---- 检查 perf 是否可用 ----
if ! command -v perf &>/dev/null; then
    echo "❌ 'perf' not found. Install: sudo apt install linux-tools-generic"
    exit 1
fi

# ---- 检查是否有 SPI 驱动加载 ----
SPI_LOADED=$(lsmod 2>/dev/null | grep -c "spi_drv\|h7_gateway" || true)

echo "╔══════════════════════════════════════════════════════════╗"
echo "║   SPI Interrupt & DMA Performance Profiling              ║"
echo "║   Duration: ${DURATION}s                                  ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""

if [[ "$SPI_LOADED" -eq 0 ]]; then
    echo "⚠️  spi_drv / h7_gateway module not loaded."
    echo "   Load with: sudo insmod spi_drv.ko"
    echo "   (Continuing anyway — will capture system-wide events)"
fi
echo ""

# =============================================================================
# 1. IRQ 中断频率统计
# =============================================================================
echo "┌── [1/3] IRQ frequency ──────────────────────────┐"
echo "│  Counting interrupts over ${DURATION}s...              │"

sudo perf stat \
    -e 'irq:irq_handler_entry' \
    -e 'irq:softirq_entry' \
    -e 'irq:softirq_raise' \
    -a \
    --timeout $((DURATION * 1000)) \
    2>&1 | tee "${OUTPUT_DIR}/irq_stats.txt"

echo "│  → Saved to ${OUTPUT_DIR}/irq_stats.txt             │"
echo "└──────────────────────────────────────────────────┘"
echo ""

# =============================================================================
# 2. Cache & DMA 相关事件
# =============================================================================
echo "┌── [2/3] Cache efficiency & DMA events ───────────┐"
echo "│  Sampling over ${DURATION}s...                          │"

sudo perf stat \
    -e 'cache-misses' \
    -e 'cache-references' \
    -e 'dma_fault*' \
    -a \
    --timeout $((DURATION * 1000)) \
    2>&1 | tee "${OUTPUT_DIR}/cache_stats.txt"

echo "│  → Saved to ${OUTPUT_DIR}/cache_stats.txt            │"
echo "└──────────────────────────────────────────────────┘"
echo ""

# =============================================================================
# 3. 核心: 记录采样数据供后续分析
# =============================================================================
echo "┌── [3/3] CPU cycle + context-switch profiling ─────┐"
echo "│  Recording ${DURATION}s with perf record...              │"

# 以 99Hz 频率采样 CPU cycles (避免与 100Hz timer 共振)
sudo perf record \
    -F 99 \
    -e 'cycles:pp' \
    -e 'cs' \
    -a \
    -g \
    -o "$PERF_DATA" \
    -- sleep "$DURATION" 2>&1 || {
    echo "⚠️  perf record failed (may need kernel symbols)."
    echo "   Continuing without recording data."
}

if [[ -f "$PERF_DATA" ]]; then
    echo "│  Data saved to: $PERF_DATA"
    echo "│  Generating summary report..."

    sudo perf report \
        -i "$PERF_DATA" \
        --stdio \
        --header \
        --percent-limit 1 \
        2>&1 | head -200 | tee "$PERF_REPORT"

    echo "│  → Full report: $PERF_REPORT"
fi
echo "└──────────────────────────────────────────────────┘"
echo ""

# =============================================================================
# 4. (可选) 火焰图
# =============================================================================
if [[ $DO_FLAMEGRAPH -eq 1 ]] && [[ -f "$PERF_DATA" ]]; then
    echo "┌── Generating Flamegraph ──────────────────────────┐"

    FG_DIR="${OUTPUT_DIR}/flamegraph"
    mkdir -p "$FG_DIR"

    # 需要 FlameGraph 脚本: https://github.com/brendangregg/FlameGraph
    if command -v flamegraph.pl &>/dev/null; then
        sudo perf script -i "$PERF_DATA" > "${FG_DIR}/perf_script.txt"
        cat "${FG_DIR}/perf_script.txt" | \
            stackcollapse-perf.pl > "${FG_DIR}/folded.txt"
        flamegraph.pl "${FG_DIR}/folded.txt" > "${FG_DIR}/flamegraph.svg"
        echo "│  → Flamegraph: ${FG_DIR}/flamegraph.svg"
    else
        echo "│  ⚠️  FlameGraph tools not found."
        echo "│  Install: git clone https://github.com/brendangregg/FlameGraph"
    fi
    echo "└──────────────────────────────────────────────────┘"
fi

# =============================================================================
# 5. 汇总
# =============================================================================
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║  Perf Profiling Complete                                 ║"
echo "╠══════════════════════════════════════════════════════════╣"
echo "║  Results in: $OUTPUT_DIR/                                ║"
echo "║                                                          ║"
echo "║  Key things to look for:                                 ║"
echo "║  1. IRQ count ≈ expected SPI frame rate (e.g. 100/s)     ║"
echo "║  2. cache-miss ratio: < 5% = healthy DMA                 ║"
echo "║  3. context-switch rate: high = scheduling overhead      ║"
echo "║                                                          ║"
echo "║  Quick analysis commands:                                ║"
echo "║    perf report -i $PERF_DATA --stdio | head -50          ║"
echo "║    perf script -i $PERF_DATA | head -50                  ║"
echo "╚══════════════════════════════════════════════════════════╝"
