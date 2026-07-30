#!/bin/bash
# =============================================================================
# V4L2 视频管线性能基准测试
#
# 测量内容:
#   1. 帧率稳定性 (frame interval min/max/avg/stddev)
#   2. 丢帧率 (frame drop count)
#   3. 各环节耗时分布
#
# 依赖: v4l2-ctl, media-ctl, bc
#
# 用法:
#   sudo ./v4l2_bench.sh                          # 自动检测 /dev/video11
#   sudo ./v4l2_bench.sh -d /dev/video11 -n 300   # 指定设备和帧数
#   sudo ./v4l2_bench.sh -d /dev/video11 --list   # 仅列出设备信息
# =============================================================================

set -euo pipefail

# ---- 默认参数 ----
DEVICE="/dev/video11"
FRAME_COUNT=300
PIXEL_FORMAT="NV12"
WIDTH=640
HEIGHT=480
OUTPUT_DIR="./v4l2_bench_results"
LIST_ONLY=0

# ---- 颜色 ----
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

usage() {
    cat <<EOF
Usage: $0 [OPTIONS]

Options:
  -d, --device PATH    Video device (default: /dev/video11)
  -n, --frames N       Frame count to capture (default: 300)
  -f, --format FMT     Pixel format (default: NV12)
  -W, --width W        Width (default: 640)
  -H, --height H       Height (default: 480)
  -o, --output DIR     Output directory (default: ./v4l2_bench_results)
  -l, --list           List device capabilities only, don't benchmark
  -h, --help           Show help

Examples:
  $0 -d /dev/video11 -n 300
  $0 -d /dev/video20 -n 100 -f YUYV -W 1280 -H 720
EOF
    exit 0
}

# ---- 参数解析 ----
while [[ $# -gt 0 ]]; do
    case $1 in
        -d|--device)  DEVICE="$2"; shift 2 ;;
        -n|--frames)  FRAME_COUNT="$2"; shift 2 ;;
        -f|--format)  PIXEL_FORMAT="$2"; shift 2 ;;
        -W|--width)   WIDTH="$2"; shift 2 ;;
        -H|--height)  HEIGHT="$2"; shift 2 ;;
        -o|--output)  OUTPUT_DIR="$2"; shift 2 ;;
        -l|--list)    LIST_ONLY=1; shift ;;
        -h|--help)    usage ;;
        *) echo "Unknown option: $1"; usage ;;
    esac
done

mkdir -p "$OUTPUT_DIR"

# =============================================================================
# 1. 设备信息
# =============================================================================
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║       V4L2 Pipeline Benchmark — Device Info              ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""

echo "▶ Device: $DEVICE"
echo ""

# 检查设备是否存在
if [[ ! -e "$DEVICE" ]]; then
    echo -e "${RED}❌ $DEVICE does not exist.${NC}"
    echo "   Available video devices:"
    ls -la /dev/video* 2>/dev/null || echo "   (none found)"
    exit 1
fi

# 设备能力
echo "▶ v4l2-ctl --all:"
v4l2-ctl -d "$DEVICE" --all 2>&1 | head -80 || true
echo ""

# Media topology (if available)
echo "▶ media-ctl -p (topology):"
if command -v media-ctl &>/dev/null; then
    media-ctl -p 2>&1 | head -40 || echo "  (media-ctl not available or no media device)"
else
    echo "  (media-ctl not installed)"
fi
echo ""

if [[ $LIST_ONLY -eq 1 ]]; then
    echo -e "${GREEN}✅ Device info listed. Use without --list to run benchmark.${NC}"
    exit 0
fi

# =============================================================================
# 2. 帧率稳定性基准测试
# =============================================================================
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║       Streaming Benchmark: $FRAME_COUNT frames            ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""

STREAM_LOG="${OUTPUT_DIR}/stream_output.log"
FRAME_LOG="${OUTPUT_DIR}/frame_timestamps.txt"

echo "▶ Capturing $FRAME_COUNT frames at ${WIDTH}x${HEIGHT} $PIXEL_FORMAT ..."
echo "  Log: $STREAM_LOG"

# 核心命令: v4l2-ctl --stream-mmap
# --stream-mmap 使用 V4L2 mmap 模式 (不是用户态指针模式)
# --stream-count 指定帧数
# --stream-to 输出到 /dev/null (不保存帧数据, 只统计)
v4l2-ctl -d "$DEVICE" \
    --set-fmt-video="width=$WIDTH,height=$HEIGHT,pixelformat=$PIXEL_FORMAT" \
    --stream-mmap=3 \
    --stream-count="$FRAME_COUNT" \
    --stream-to=/dev/null \
    --verbose \
    2>&1 | tee "$STREAM_LOG"

echo ""

# =============================================================================
# 3. 解析结果
# =============================================================================
echo "▶ Parsing results..."

# 提取 FPS 行
FPS_LINE=$(grep -i "fps\|frame rate\|frames captured" "$STREAM_LOG" 2>/dev/null || true)

if [[ -z "$FPS_LINE" ]]; then
    echo -e "${YELLOW}⚠️  Could not parse FPS from v4l2-ctl output.${NC}"
    echo "   Raw output last 10 lines:"
    tail -10 "$STREAM_LOG"
    echo ""
    echo "   Trying alternative: frame-by-frame timing..."

    # Alternative: stream with --stream-skip=0 and count frames manually
    # Use --stream-to to a temp file and measure with 'time'
    TEMP_FILE="${OUTPUT_DIR}/temp_frames.raw"
    echo "   Capturing to $TEMP_FILE with time measurement..."

    START_TS=$(date +%s.%N)
    v4l2-ctl -d "$DEVICE" \
        --set-fmt-video="width=$WIDTH,height=$HEIGHT,pixelformat=$PIXEL_FORMAT" \
        --stream-mmap=3 \
        --stream-count="$FRAME_COUNT" \
        --stream-to="$TEMP_FILE" \
        2>/dev/null
    END_TS=$(date +%s.%N)

    ELAPSED=$(echo "$END_TS - $START_TS" | bc -l)
    AVG_FPS=$(echo "$FRAME_COUNT / $ELAPSED" | bc -l)
    FILE_SIZE=$(stat -c%s "$TEMP_FILE" 2>/dev/null || echo "0")
    THROUGHPUT_MBPS=$(echo "$FILE_SIZE / $ELAPSED / 1048576" | bc -l 2>/dev/null || echo "0")

    rm -f "$TEMP_FILE"

    echo ""
    echo "╔══════════════════════════════════════════════╗"
    echo "║  V4L2 Benchmark Results (manual timing)      ║"
    echo "╠══════════════════════════════════════════════╣"
    printf "║  Frames captured:  %6d                    ║\n" "$FRAME_COUNT"
    printf "║  Total time:       %8.3f s               ║\n" "$ELAPSED"
    printf "║  Average FPS:      %8.2f                  ║\n" "$AVG_FPS"
    printf "║  Raw data size:    %8.1f MB               ║\n" "$(echo "$FILE_SIZE/1048576" | bc -l)"
    printf "║  Data throughput:  %8.2f MB/s             ║\n" "$THROUGHPUT_MBPS"
    echo "╚══════════════════════════════════════════════╝"
    echo ""
    echo "  💡 For detailed per-frame timing, consider using:"
    echo "     gst-launch-1.0 v4l2src device=$DEVICE ! fpsdisplaysink"
else
    echo -e "${GREEN}✅ Parsed v4l2-ctl FPS output:${NC}"
    echo "   $FPS_LINE"
fi

# =============================================================================
# 4. 丢帧检测
# =============================================================================
echo ""
echo "▶ Frame drop / sequence check..."

# v4l2-ctl --verbose 输出的帧序号可以检测丢帧
FRAME_SEQ=$(grep -oP 'seq\s+\K\d+' "$STREAM_LOG" 2>/dev/null || true)
if [[ -n "$FRAME_SEQ" ]]; then
    SEQ_COUNT=$(echo "$FRAME_SEQ" | wc -l)
    echo "  Sequence numbers captured: $SEQ_COUNT"

    # Check for gaps
    PREV=0
    GAPS=0
    FIRST=1
    while read -r SEQ; do
        if [[ $FIRST -eq 0 ]]; then
            if [[ $((SEQ - PREV)) -gt 1 ]]; then
                GAPS=$((GAPS + 1))
                echo "  ⚠️  Sequence gap detected: $PREV → $SEQ (dropped $((SEQ - PREV - 1)) frames)"
            fi
        fi
        FIRST=0
        PREV=$SEQ
    done <<< "$FRAME_SEQ"

    if [[ $GAPS -eq 0 ]]; then
        echo -e "  ${GREEN}✅ No frame drops detected.${NC}"
    else
        echo -e "  ${YELLOW}⚠️  $GAPS gaps found (possible frame drops).${NC}"
    fi
else
    echo "  (no sequence numbers in output, skipping drop check)"
fi

# =============================================================================
# 5. 总结
# =============================================================================
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║  Benchmark Complete                                      ║"
echo "╠══════════════════════════════════════════════════════════╣"
echo "║  Results saved to: $OUTPUT_DIR/                          ║"
echo "║                                                          ║"
echo "║  Tips for deeper analysis:                               ║"
echo "║  • Use GStreamer for per-frame latency:                  ║"
echo "║    gst-launch-1.0 v4l2src device=$DEVICE ! \\            ║"
echo "║      fpsdisplaysink text-overlay=true fps-update-        ║"
echo "║      interval=100                                        ║"
echo "║  • Check ISP status:                                     ║"
echo "║    cat /sys/class/video4linux/video11/name                ║"
echo "║  • Real-time FPS monitor:                                ║"
echo "║    watch -n1 'v4l2-ctl -d $DEVICE --get-parm'            ║"
echo "╚══════════════════════════════════════════════════════════╝"
