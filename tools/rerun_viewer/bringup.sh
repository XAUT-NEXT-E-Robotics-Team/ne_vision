#!/usr/bin/env bash
set -euo pipefail

# 本文件用于启动rerun

# 配置区

RBL_FILE_NAME="${RBL_FILE_NAME:-nv.rbl}" # 默认蓝图，相对当前脚本
RERUN_MEMORY_LIMIT="${RERUN_MEMORY_LIMIT:-512MB}"
RERUN_SERVER_MEMORY_LIMIT="${RERUN_SERVER_MEMORY_LIMIT:-128MB}"
RERUN_PORT="${RERUN_PORT:-9876}"
RERUN_BIN="${RERUN_BIN:-}"
RERUN_RENDERER="${RERUN_RENDERER:-}"
RERUN_AUTO_GPU="${RERUN_AUTO_GPU:-1}" # 0：使用标准启动方式，跳过自动探测

# 非配置区

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
RBL_FILE="$SCRIPT_DIR/$RBL_FILE_NAME"

if [[ ! -f "$RBL_FILE" ]]; then
  echo "找不到蓝图：$RBL_FILE。请先运行 generate_blueprint.py。" >&2
  exit 1
fi

# 仅对默认的 Linux Snap 启动入口探测宿主 GPU；原生安装和显式配置直接使用。
# 探测采用独立端口和临时离屏窗口，不占用业务端口，不连接视觉程序。
AUTO_RENDERER=""
if [[ -z "$RERUN_BIN" ]]; then
  RERUN_BIN="$(command -v rerun || true)"
  if [[ -z "$RERUN_BIN" ]]; then
    echo "未找到 Rerun，请先安装或通过 RERUN_BIN 指定可执行文件。" >&2
    exit 1
  fi
  if [[ "$RERUN_AUTO_GPU" == 1 && -z "$RERUN_RENDERER" &&
        -z "${WGPU_BACKEND:-}" && "$(uname -s)" == Linux ]]; then
    case "$RERUN_BIN" in
      /snap/bin/rerun|/var/lib/snapd/snap/bin/rerun)
        SNAP_BINARY="$(dirname -- "$(dirname -- "$RERUN_BIN")")/rerun/current/rerun"
        if [[ -x "$SNAP_BINARY" ]] && command -v timeout >/dev/null 2>&1; then
          PROBE_DIR="$(mktemp -d "${TMPDIR:-/tmp}/ne-rerun-gpu.XXXXXX")"
          trap 'rm -rf -- "$PROBE_DIR"' EXIT
          for backend in vulkan gl; do
            if RUST_LOG=re_renderer=debug timeout -k 2s 10s "$SNAP_BINARY" \
                --headless --bind 127.0.0.1 --port auto --renderer "$backend" \
                --window-size 64x64 --screenshot-to "$PROBE_DIR/probe.png" \
                >"$PROBE_DIR/probe.log" 2>&1 &&
               [[ -s "$PROBE_DIR/probe.png" ]] &&
               grep -E 'Picked adapter:.*device_type: (IntegratedGpu|DiscreteGpu)' \
                 "$PROBE_DIR/probe.log" >/dev/null; then
              RERUN_BIN="$SNAP_BINARY"
              AUTO_RENDERER="$backend"
              echo "Rerun: 宿主 GPU 渲染探测成功，使用 $backend ($RERUN_BIN)" >&2
              break
            fi
            rm -f -- "$PROBE_DIR/probe.png"
          done
          rm -rf -- "$PROBE_DIR"
          trap - EXIT
          if [[ -z "$AUTO_RENDERER" ]]; then
            echo "Rerun: 宿主 GPU 探测未通过，使用标准 Snap 启动方式。" >&2
          fi
        fi
        ;;
    esac
  fi
fi

RENDERER_ARGS=()
if [[ -n "$RERUN_RENDERER" ]]; then
  RENDERER_ARGS=(--renderer "$RERUN_RENDERER")
elif [[ -n "$AUTO_RENDERER" ]]; then
  RENDERER_ARGS=(--renderer "$AUTO_RENDERER")
fi

# 0.37 使用位置参数加载 .rbl；仅加载蓝图时仍启动 SDK 接收服务。
# 空数组用 ${arr[@]+...} 展开：macOS 自带 bash 3.2 在 set -u 下会把空数组视为未定义。
exec "$RERUN_BIN" --memory-limit "$RERUN_MEMORY_LIMIT" \
  --server-memory-limit "$RERUN_SERVER_MEMORY_LIMIT" \
  --port "$RERUN_PORT" ${RENDERER_ARGS[@]+"${RENDERER_ARGS[@]}"} "$RBL_FILE" "$@"
