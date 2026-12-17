#!/usr/bin/env bash
# 使用 ST Edge AI Core (X-CUBE-AI 10.2) 将 MC02-Infantry-RL 导出的 ONNX 策略网络
# 编译为 STM32H7 Cortex-M7 C 代码（不介入 MC02.ioc，避免 CubeMX 删除 syscalls.c 或弹窗改时钟树）。
#
# 用法：
#   ./bsp/mc02/tools/gen_cubeai.sh [--validate]
#
# 模型输入目录：bsp/mc02/X-CUBE-AI/Models/
#   - chassis_actor_best.onnx       -> c_name: chassis_actor (125D -> 6D)
#   - full_vehicle_actor_best.onnx  -> c_name: full_actor    (145D -> 6D)
set -euo pipefail

BSP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEFAULT_PACK_DIR="$HOME/STM32Cube/Repository/Packs/STMicroelectronics/X-CUBE-AI/10.2.1"
STEDGEAI="${STEDGEAI:-}"

if [[ -z "$STEDGEAI" ]]; then
  if command -v stedgeai >/dev/null 2>&1; then
    STEDGEAI="$(command -v stedgeai)"
  elif [[ -x "$HOME/.local/bin/stedgeai" ]]; then
    STEDGEAI="$HOME/.local/bin/stedgeai"
  elif [[ -x "$DEFAULT_PACK_DIR/Utilities/linux/stedgeai" ]]; then
    STEDGEAI="$DEFAULT_PACK_DIR/Utilities/linux/stedgeai"
  else
    echo "未找到 stedgeai，请确认已安装 X-CUBE-AI 10.2.1 / ST Edge AI Core" >&2
    exit 1
  fi
fi

DO_VALIDATE=0
if [[ "${1:-}" == "--validate" ]]; then
  DO_VALIDATE=1
fi

MODELS_DIR="$BSP_DIR/X-CUBE-AI/Models"
APP_DIR="$BSP_DIR/X-CUBE-AI/App"
mkdir -p "$APP_DIR"

WS_TMP="$(mktemp -d --tmpdir stedgeai_mc02.XXXXXX)"
trap 'rm -rf "$WS_TMP"' EXIT

echo "Using ST Edge AI CLI: $STEDGEAI"
"$STEDGEAI" --version

generate_one() {
  local onnx_file="$1"
  local c_name="$2"
  local comp="$3"

  if [[ ! -f "$onnx_file" ]]; then
    echo "缺少模型文件: $onnx_file" >&2
    exit 1
  fi

  echo "=== Generating $c_name (compression=$comp) from $(basename "$onnx_file") ==="
  "$STEDGEAI" generate \
    -m "$onnx_file" \
    --target stm32h7 \
    --name "$c_name" \
    -O time \
    --compression "$comp" \
    --c-api legacy \
    -o "$APP_DIR" \
    --workspace "$WS_TMP/gen_${c_name}"

  if [[ "$DO_VALIDATE" -eq 1 ]]; then
    echo "=== Host-validating $c_name (compression=$comp) against ONNX ==="
    "$STEDGEAI" validate \
      -m "$onnx_file" \
      --target stm32h7 \
      --mode host \
      --name "$c_name" \
      -O time \
      --compression "$comp" \
      --c-api legacy \
      -o "$WS_TMP/val_out_${c_name}" \
      --workspace "$WS_TMP/val_${c_name}"
  fi
}

generate_one "$MODELS_DIR/chassis_actor_best.onnx" "chassis_actor"

# full_actor_v4 使用纯 C++20 W8A16 量化推理（control/src/full_actor_v4_weights.cpp），
# 在不溢出 1024 KiB Flash 的前提下完整部署 271,432 参数的 v4-6dof 无气弹簧策略。
REPO_ROOT="$(cd "$BSP_DIR/../.." && pwd)"
V4_CKPT="${V4_CKPT:-$REPO_ROOT/rl/balance_full_vehicle_description/training_results_full_vehicle/best.pt}"
if [[ -f "$V4_CKPT" ]]; then
  echo "=== Exporting W8A16 C++ weight table from $V4_CKPT ==="
  python3 "$BSP_DIR/tools/export_full_actor_v4.py" \
    --ckpt "$V4_CKPT" \
    --onnx "$MODELS_DIR/full_vehicle_actor_best.onnx" \
    --out  "$REPO_ROOT/control/src/full_actor_v4_weights.cpp"
fi

# 若本机安装了 X-CUBE-AI Pack，则同步更新工程内的 Runtime 头文件和静态库
if [[ -d "$DEFAULT_PACK_DIR/Middlewares/ST/AI/Inc" ]]; then
  mkdir -p "$BSP_DIR/Middlewares/ST/AI/Inc" "$BSP_DIR/Middlewares/ST/AI/Lib"
  cp "$DEFAULT_PACK_DIR/Middlewares/ST/AI/Inc/"*.h "$BSP_DIR/Middlewares/ST/AI/Inc/"
  cp "$DEFAULT_PACK_DIR/Middlewares/ST/AI/Lib/GCC/ARMCortexM7/NetworkRuntime1020_CM7_GCC.a" \
     "$BSP_DIR/Middlewares/ST/AI/Lib/"
  chmod 644 "$BSP_DIR/Middlewares/ST/AI/Inc/"*.h "$BSP_DIR/Middlewares/ST/AI/Lib/"*.a
fi

echo "Cube.AI 模型代码生成完成：$APP_DIR"
