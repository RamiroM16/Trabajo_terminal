"""Exporta modelos ANN puros en punto flotante FP32 (`A*_qat.pt` con `set_qat(False)`)
junto con su normalizador (`mu[35], r[35]`) y 1,000 vectores dorados de prueba al
formato binario ligero `fp32_model.bin` + `test_vectors_fp32.bin` para ejecución en
tiempo real (1 kHz) desde `nn_udp_server --mode fp32` y `energy_microbench` en C++17.

Esto cumple el Objetivo Específico 2 de TT2 (ANN no cuantizada en punto flotante sobre
la plataforma robótica física) usando exactamente los mismos pesos base que la QNN INT8.
"""

import argparse
from pathlib import Path
import struct
import sys
import numpy as np
import torch

FPGA_DIR = Path(__file__).resolve().parent
WS_DIR = FPGA_DIR.parent
sys.path.insert(0, str(WS_DIR / "ml_qat"))

from architectures import QATControllerNet
from data_utils import InputQuantizer


def export_fp32_arch(
    arch_id: str,
    artifacts_dir: Path,
    dataset_npz: Path,
    out_dir: Path,
    n_test_vectors: int = 1000,
) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    iq = InputQuantizer.load_npz(artifacts_dir / "input_quantizer.npz")

    net = QATControllerNet(arch_id)
    sd = torch.load(artifacts_dir / f"{arch_id}_qat.pt", map_location="cpu", weights_only=True)
    net.load_state_dict(sd)
    net.eval()
    net.set_qat(False)

    num_layers = len(net.layers)
    is_residual = 1 if net.spec.is_residual else 0

    model_path = out_dir / "fp32_model.bin"
    with open(model_path, "wb") as f:
        f.write(b"FP32")
        f.write(struct.pack("<III", 1, num_layers, is_residual))
        f.write(iq.mu.astype(np.float32).tobytes())
        f.write(iq.r.astype(np.float32).tobytes())
        for layer in net.layers:
            W = layer.weight.detach().cpu().numpy().astype(np.float32)
            b = layer.bias.detach().cpu().numpy().astype(np.float32)
            out_dim, in_dim = W.shape
            f.write(struct.pack("<II", in_dim, out_dim))
            f.write(np.ascontiguousarray(W).tobytes())
            f.write(np.ascontiguousarray(b).tobytes())

    # 1,000 vectores dorados reales desde Test para auto-verificación C++ vs PyTorch FP32
    d = np.load(dataset_npz)
    X_test = d["X"][d["split"] == 2].astype(np.float32)
    idx = np.linspace(0, len(X_test) - 1, min(n_test_vectors, len(X_test)), dtype=int)
    X_sel = np.ascontiguousarray(X_test[idx], dtype=np.float32)
    X_norm = iq.normalize_float32(X_sel)
    with torch.no_grad():
        Y_gold = np.ascontiguousarray(net(torch.from_numpy(X_norm)).numpy(), dtype=np.float32)

    tv_path = out_dir / "test_vectors_fp32.bin"
    with open(tv_path, "wb") as f:
        f.write(struct.pack("<I", len(X_sel)))
        f.write(X_sel.tobytes())
        f.write(Y_gold.tobytes())

    return {
        "arch_id": arch_id,
        "model_kb": round(model_path.stat().st_size / 1024.0, 2),
        "n_vectors": int(len(X_sel)),
        "model_path": str(model_path),
    }


def main():
    parser = argparse.ArgumentParser(description="Exporta modelos ANN FP32 puros para nn_udp_server C++17.")
    parser.add_argument("--archs", nargs="+", default=["A1", "A2", "A3", "A4", "A9", "A10"])
    parser.add_argument("--artifacts-dir", type=str, default="franka_fpga_ws/ml_qat/results_real_v2/artifacts")
    parser.add_argument("--dataset", type=str, default="franka_fpga_ws/data/panda_real_18min_v2.npz")
    parser.add_argument("--out-root", type=str, default="franka_fpga_ws/fpga/generated_real_v2")
    parser.add_argument("--n-vectors", type=int, default=1000)
    args = parser.parse_args()

    for aid in args.archs:
        info = export_fp32_arch(
            arch_id=aid,
            artifacts_dir=Path(args.artifacts_dir),
            dataset_npz=Path(args.dataset),
            out_dir=Path(args.out_root) / aid,
            n_test_vectors=args.n_vectors,
        )
        print(f"  [OK FP32] {aid:3s} -> {info['model_path']} ({info['model_kb']:6.2f} KB, {info['n_vectors']} vectores dorados)")


if __name__ == "__main__":
    main()
