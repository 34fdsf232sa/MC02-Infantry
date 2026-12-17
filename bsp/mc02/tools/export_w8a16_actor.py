#!/usr/bin/env python3
"""将 MC02-Infantry-RL 训练导出的 145D->6D 策略权重 (best.pt)
量化为 Cortex-M7 友好的 W8A16（行对称 int8 权重 + 动态 int16 激活）纯 C++20 静态表。

特性：
  - 零外部深度学习依赖（仅需 Python 标准库 + numpy；可选 onnxruntime 做精度核验）。
  - 输入维度按 4 字节对齐零填充（145 -> 148，61 -> 64），配合 Cortex-M7 SMLAD/SXTB16 指令
    每模型仅约 277.5 KiB Flash 与 4.6 KiB 共享静态激活缓冲，无堆分配。

用法：
  python3 bsp/mc02/tools/export_w8a16_actor.py \
      --ckpt <path/to/best.pt> \
      --onnx <path/to/actor_best.onnx> \
      --symbol-name kW8A16StandFlatV6Headless \
      --out control/src/w8a16_weights_v6_headless.cpp
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
from pathlib import Path
import pickle
import zipfile

import numpy as np


class _FakeStorage:
    def __init__(self, key: str, dtype: np.dtype, numel: int) -> None:
        self.key = key
        self.dtype = dtype
        self.numel = numel


def _rebuild_tensor(storage, offset, size, stride, *args):
    return (storage, offset, size, stride)


class _TorchZipUnpickler(pickle.Unpickler):
    def persistent_load(self, pid):
        st_type, key, _, numel = pid[1], pid[2], pid[3], pid[4]
        if "Float" in st_type:
            dt = np.float32
        elif "Long" in st_type or "Int64" in st_type:
            dt = np.int64
        elif "Double" in st_type:
            dt = np.float64
        else:
            dt = np.float32
        return _FakeStorage(key, np.dtype(dt), int(numel))

    def find_class(self, module, name):
        if name == "_rebuild_tensor_v2":
            return _rebuild_tensor
        if name == "_rebuild_parameter":
            return lambda data, *a: data
        if name == "OrderedDict":
            from collections import OrderedDict

            return OrderedDict
        if "Storage" in name:
            return name
        return lambda *a, **kw: None


def load_pt_arrays(pt_path: Path) -> tuple[dict[str, np.ndarray], np.ndarray, np.ndarray, dict]:
    """Read tensors from a PyTorch zip checkpoint without importing torch."""
    with zipfile.ZipFile(pt_path, "r") as zf:
        pkl_names = [n for n in zf.namelist() if n.endswith("data.pkl")]
        if not pkl_names:
            raise ValueError(f"Unsupported checkpoint format (missing data.pkl): {pt_path}")
        prefix = pkl_names[0][: -len("data.pkl")]
        ckpt = _TorchZipUnpickler(io.BytesIO(zf.read(prefix + "data.pkl"))).load()

        def read_tensor(desc) -> np.ndarray:
            st, off, sz, _ = desc
            raw = zf.read(prefix + "data/" + st.key)
            arr = np.frombuffer(raw, dtype=st.dtype)
            cnt = int(np.prod(sz)) if sz else 1
            return arr[off : off + cnt].reshape(sz).astype(np.float32, copy=True)

        model = {
            k: read_tensor(v)
            for k, v in ckpt["model"].items()
            if isinstance(v, tuple) and len(v) == 4
        }
        rms_mean = read_tensor(ckpt["obs_rms"]["mean"]).reshape(-1)
        rms_var = read_tensor(ckpt["obs_rms"]["var"]).reshape(-1)
        rms_inv = (1.0 / np.sqrt(rms_var + 1e-5)).astype(np.float32)
        meta = {
            "step": int(ckpt.get("step", 0)),
            "iteration": int(ckpt.get("iteration", 0)),
            "patch": str((ckpt.get("config") or {}).get("patch", "unknown")),
        }
        return model, rms_mean, rms_inv, meta


def quantize_row_int8(weight: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
    """Per-row symmetric int8 quantization with zero-padding to multiple of 4 columns."""
    out_dim, in_dim = weight.shape
    in_padded = (in_dim + 3) & ~3
    row_max = np.maximum(np.max(np.abs(weight), axis=1), 1e-8)
    scale = (row_max / 127.0).astype(np.float32)
    q = np.clip(np.rint(weight / scale[:, None]), -127.0, 127.0).astype(np.int8)
    if in_padded != in_dim:
        pad = np.zeros((out_dim, in_padded - in_dim), dtype=np.int8)
        q = np.concatenate((q, pad), axis=1)
    return np.ascontiguousarray(q), np.ascontiguousarray(scale), in_padded


def format_f32_array(name: str, arr: np.ndarray, per_line: int = 8) -> str:
    flat = arr.reshape(-1)
    lines = [f"const float {name}[{flat.size}] = {{"]
    for i in range(0, flat.size, per_line):
        parts = []
        for v in flat[i : i + per_line]:
            s = f"{float(v):.9g}"
            if "." not in s and "e" not in s and "E" not in s:
                s += ".0"
            parts.append(s + "f")
        lines.append(f"  {', '.join(parts)},")
    lines.append("};")
    return "\n".join(lines)


def format_i8_array(name: str, arr: np.ndarray, per_line: int = 24) -> str:
    flat = arr.reshape(-1)
    lines = [f"alignas(4) const std::int8_t {name}[{flat.size}] = {{"]
    for i in range(0, flat.size, per_line):
        chunk = ", ".join(f"{int(v)}" for v in flat[i : i + per_line])
        lines.append(f"  {chunk},")
    lines.append("};")
    return "\n".join(lines)


def verify_onnx_parity(
    q_layers: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]],
    rms_mean: np.ndarray,
    rms_inv: np.ndarray,
    onnx_path: Path,
    max_tol: float,
) -> dict:
    import onnxruntime as ort

    def elu(x: np.ndarray) -> np.ndarray:
        return np.where(x > 0.0, x, np.exp(x) - 1.0).astype(np.float32)

    def gemm_w8a16(x: np.ndarray, layer_name: str) -> np.ndarray:
        q, sc, b = q_layers[layer_name]
        in_dim = x.shape[1]
        in_pad = q.shape[1]
        if in_pad != in_dim:
            x_p = np.concatenate((x, np.zeros((x.shape[0], in_pad - in_dim), dtype=np.float32)), axis=1)
        else:
            x_p = x
        x_max = np.maximum(np.max(np.abs(x_p), axis=1, keepdims=True), 1e-8)
        sx = (x_max / 16384.0).astype(np.float32)
        qx = np.clip(np.rint(x_p / sx), -16384.0, 16384.0).astype(np.int32)
        acc = qx @ q.astype(np.int32).T
        return (acc.astype(np.float32) * (sx * sc[None, :]) + b[None, :]).astype(np.float32)

    def run_w8a16(obs: np.ndarray) -> np.ndarray:
        x = np.clip((obs - rms_mean[None, :]) * rms_inv[None, :], -10.0, 10.0).astype(np.float32)
        h = elu(gemm_w8a16(x, "enc0"))
        h = elu(gemm_w8a16(h, "enc2"))
        lat = gemm_w8a16(h, "enc4")
        cat = np.concatenate((x[:, -29:], lat), axis=1)
        a = elu(gemm_w8a16(cat, "act0"))
        a = elu(gemm_w8a16(a, "act2"))
        a = elu(gemm_w8a16(a, "act4"))
        return np.tanh(gemm_w8a16(a, "act6")).astype(np.float32)

    def make_obs(vx: float = 0.0, wz: float = 0.0, dz: float = 0.0, pitch_s: float = 0.0) -> np.ndarray:
        f = np.zeros(29, dtype=np.float32)
        f[3] = pitch_s
        f[5] = np.sqrt(max(0.0, 1.0 - pitch_s * pitch_s))
        f[6] = vx
        f[7] = wz * 0.5
        f[8] = dz * 10.0
        f[20] = 1.0
        return np.tile(f, 5).astype(np.float32)

    rng = np.random.default_rng(1234)
    rand_obs = (rms_mean[None, :] + rng.normal(0.0, 1.5, size=(128, 145)) / rms_inv[None, :]).astype(np.float32)
    named = {
        "stand": make_obs(0.0, 0.0, 0.0, 0.0),
        "walk_fwd": make_obs(0.55, 0.0, 0.0, 0.02),
        "turn_crouch": make_obs(0.25, 0.6, -0.02, -0.04),
    }
    all_obs = np.concatenate(([v[None, :] for v in named.values()] + [rand_obs]), axis=0)

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    y_ort = np.concatenate([sess.run(None, {in_name: all_obs[i : i + 1]})[0] for i in range(len(all_obs))], axis=0)
    y_q = run_w8a16(all_obs)
    diff = np.abs(y_q - y_ort)
    mean_d = float(diff.mean())
    max_d = float(diff.max())
    print(
        f"ONNX W8A16 parity ({len(all_obs)} samples): "
        f"mean={mean_d:.5f} p99={np.percentile(diff, 99):.5f} max={max_d:.5f}"
    )
    if max_d > max_tol:
        raise RuntimeError(f"ONNX parity max_abs_diff {max_d:.5f} exceeded limit {max_tol:.5f}")

    golden = {}
    for idx, name in enumerate(named):
        golden[name] = {
            "obs": [float(x) for x in named[name]],
            "w8a16": [float(x) for x in y_q[idx]],
            "ort": [float(x) for x in y_ort[idx]],
        }
        print(f"  golden[{name:11s}] w8a16={np.round(y_q[idx], 5).tolist()} ort={np.round(y_ort[idx], 5).tolist()}")
    return {"mean_abs_diff": mean_d, "max_abs_diff": max_d, "golden": golden}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ckpt", type=Path, required=True)
    parser.add_argument("--onnx", type=Path, default=None)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--symbol-name", type=str, required=True)
    parser.add_argument("--label", type=str, default=None)
    parser.add_argument("--max-tol", type=float, default=0.025)
    parser.add_argument("--golden-json", type=Path, default=None)
    args = parser.parse_args()

    label = args.label or args.symbol_name
    ns_name = f"detail_{args.symbol_name.lower()}"

    model, rms_mean, rms_inv, meta = load_pt_arrays(args.ckpt)
    ckpt_sha = hashlib.sha256(args.ckpt.read_bytes()).hexdigest()[:16]
    onnx_sha = hashlib.sha256(args.onnx.read_bytes()).hexdigest()[:16] if (args.onnx and args.onnx.is_file()) else "none"

    layer_specs = [
        ("enc0", "encoder.0", 256, 145),
        ("enc2", "encoder.2", 128, 256),
        ("enc4", "encoder.4", 32, 128),
        ("act0", "actor.0", 512, 61),
        ("act2", "actor.2", 256, 512),
        ("act4", "actor.4", 128, 256),
        ("act6", "actor.6", 6, 128),
    ]

    q_layers: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
    rom_bytes = rms_mean.nbytes + rms_inv.nbytes
    sections = [
        "// 由 bsp/mc02/tools/export_w8a16_actor.py 自动生成，请勿手改。",
        f"// 来源检查点: {args.ckpt.name} (sha256={ckpt_sha}, patch={meta['patch']}, step={meta['step']}, iter={meta['iteration']})",
        f"// 参考 ONNX:  {args.onnx.name if args.onnx else 'none'} (sha256={onnx_sha})",
        '#include "control/w8a16_actor.hpp"',
        "",
        "namespace control {",
        "namespace {",
        f"namespace {ns_name} {{",
        "",
        format_f32_array("kObsMean", rms_mean),
        "",
        format_f32_array("kObsInvStd", rms_inv),
        "",
    ]

    layer_inits = []
    for cname, key_prefix, exp_out, exp_in in layer_specs:
        w = model[f"{key_prefix}.weight"]
        b = model[f"{key_prefix}.bias"].reshape(-1)
        assert w.shape == (exp_out, exp_in), f"{key_prefix} shape {w.shape} != {(exp_out, exp_in)}"
        assert b.shape == (exp_out,), f"{key_prefix}.bias shape {b.shape} != {(exp_out,)}"
        q, sc, in_pad = quantize_row_int8(w)
        q_layers[cname] = (q, sc, b)
        rom_bytes += q.nbytes + sc.nbytes + b.nbytes

        sections.append(f"// {key_prefix}: [{exp_out} x {exp_in}] (padded cols = {in_pad})")
        sections.append(format_i8_array(f"kWeight_{cname}", q))
        sections.append(format_f32_array(f"kScale_{cname}", sc))
        sections.append(format_f32_array(f"kBias_{cname}", b))
        sections.append("")
        layer_inits.append(
            f"    .{cname} = {{{exp_in}u, {in_pad}u, {exp_out}u, "
            f"{ns_name}::kWeight_{cname}, {ns_name}::kScale_{cname}, {ns_name}::kBias_{cname}}},"
        )

    sections.extend([
        f"}}  // namespace {ns_name}",
        "}  // namespace",
        "",
        f"const W8A16ActorWeights {args.symbol_name} = {{",
        f'    .name = "{label}",',
        f"    .obs_mean = {ns_name}::kObsMean,",
        f"    .obs_inv_std = {ns_name}::kObsInvStd,",
        *layer_inits,
        "};",
        "",
        "}  // namespace control",
        "",
    ])

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text("\n".join(sections), encoding="utf-8")
    print(f"Generated {args.out} ({rom_bytes} bytes = {rom_bytes / 1024.0:.2f} KiB Flash tables)")

    if args.onnx and args.onnx.is_file():
        parity = verify_onnx_parity(q_layers, rms_mean, rms_inv, args.onnx, args.max_tol)
        if args.golden_json:
            args.golden_json.parent.mkdir(parents=True, exist_ok=True)
            args.golden_json.write_text(json.dumps(parity, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
