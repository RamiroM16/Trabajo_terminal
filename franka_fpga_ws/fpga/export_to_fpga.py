"""Exportador automático PyTorch QAT (Integer-Only) -> Artefactos FPGA (DE25-Nano) y C++.

A partir de cualquier arquitectura entrenada (`A*_integer_only.npz`) y del
cuantizador compartido (`input_quantizer.npz`), genera en una carpeta dedicada:
  1. `fc{l}_w.mem`        : Matriz de pesos int8 empaquetada en palabras de P pesos
                            (P*8 bits en hex por línea, listo para BRAM M20K con $readmemh).
  2. `fc{l}_b.mem`        : Vector de sesgos int32 (8 dígitos hex por línea).
  3. `arch_params.svh`    : Parámetros exactos SystemVerilog (dimensiones, N_LAYERS,
                            HAS_SKIP, M0, SHIFT, rutas de archivos .mem).
  4. `input_scaler.txt`   : 70 flotantes (35 mu + 35 k) para `./panda_controller` (C++).
  5. `test_vectors_in.mem` y `test_vectors_gold.mem`:
                            N vectores reales de Test (35 int8 -> 7 int16 exactos de Python)
                            para verificación automática 0 LSB en simulación RTL.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np

FPGA_DIR = Path(__file__).resolve().parent
WS_DIR = FPGA_DIR.parent
sys.path.insert(0, str(WS_DIR / "ml_qat"))

from data_utils import InputQuantizer, load_split_dataset
from quant_ops import IntegerOnlyModel


def pack_weights_wide_hex(W_int8: np.ndarray, parallel_p: int) -> list:
    """Empaqueta W (out_dim, in_dim) en palabras de `parallel_p` bytes (little-endian por lane).

    En cada línea hex:
      lane 0 ocupa bits [7:0] (derecha de la palabra hex),
      lane p ocupa bits [8*p+7 : 8*p].
    Si in_dim no es múltiplo de parallel_p, rellena con 0x00 (peso nulo).
    Total de líneas = out_dim * ceil(in_dim / parallel_p).
    """
    out_dim, in_dim = W_int8.shape
    n_chunks = math.ceil(in_dim / parallel_p)
    lines = []
    for j in range(out_dim):
        for ch in range(n_chunks):
            word_bytes = []
            for p in range(parallel_p):
                idx = ch * parallel_p + p
                val = int(W_int8[j, idx]) if idx < in_dim else 0
                word_bytes.append(val & 0xFF)
            # Lane (P-1) es MSB (izquierda), lane 0 es LSB (derecha)
            hex_str = "".join(f"{b:02X}" for b in reversed(word_bytes))
            lines.append(hex_str)
    return lines


def format_int32_hex(vec_int32: np.ndarray) -> list:
    return [f"{(int(v) & 0xFFFFFFFF):08X}" for v in vec_int32]


def export_architecture(
    arch_id: str,
    artifacts_dir: Path,
    dataset_npz: Path,
    out_dir: Path,
    parallel_p: int = 16,
    n_test_vectors: int = 1000,
    seed: int = 42,
) -> dict:
    int_model = IntegerOnlyModel.load_npz(artifacts_dir / f"{arch_id}_integer_only.npz")
    in_quant = InputQuantizer.load_npz(artifacts_dir / "input_quantizer.npz")

    out_dir.mkdir(parents=True, exist_ok=True)
    n_layers = len(int_model.layers)
    assert 2 <= n_layers <= 5, f"Número de capas no soportado: {n_layers}"

    # 1. Exportar input_scaler.txt (35 mu + 35 k + q_in_max opcional) para C++ libfranka
    q_in_max = int_model.q_in_max
    act_max = int_model.act_max
    scaler_txt = out_dir / "input_scaler.txt"
    with open(scaler_txt, "w", encoding="utf-8") as f:
        f.write(" ".join(f"{v:.10e}" for v in in_quant.mu) + "\n")
        f.write(" ".join(f"{v:.10e}" for v in in_quant.k) + "\n")
        f.write(f"{q_in_max}\n")

    # 2. Exportar archivos .mem de pesos (empaquetados a P lanes) y sesgos por capa
    layer_meta = []
    for idx, layer in enumerate(int_model.layers):
        lnum = idx + 1
        out_d, in_d = layer.W_int8.shape
        n_chunks = math.ceil(in_d / parallel_p)
        w_lines = pack_weights_wide_hex(layer.W_int8, parallel_p)
        b_lines = format_int32_hex(layer.b_int32)

        w_file = out_dir / f"fc{lnum}_w.mem"
        b_file = out_dir / f"fc{lnum}_b.mem"
        w_file.write_text("\n".join(w_lines) + "\n", encoding="utf-8")
        b_file.write_text("\n".join(b_lines) + "\n", encoding="utf-8")

        layer_meta.append({
            "idx": lnum,
            "name": layer.name,
            "in_dim": int(in_d),
            "out_dim": int(out_d),
            "n_chunks": int(n_chunks),
            "w_depth": len(w_lines),
            "M0": int(layer.M0),
            "shift_n": int(layer.shift_n),
            "is_output": bool(layer.is_output),
            "has_skip": bool(layer.has_skip),
            "M0_skip": int(layer.M0_skip),
            "shift_skip": int(layer.shift_skip),
            "w_file": str(w_file.resolve()),
            "b_file": str(b_file.resolve()),
        })

    # 3. Generar cabecera SystemVerilog `arch_params.svh` parametrizando hasta 5 capas
    svh_lines = [
        f"// Generado automáticamente por export_to_fpga.py para arquitectura {arch_id}",
        f"// Aritmética 100% entera: entrada int{int_model.input_bits}, pesos int{int_model.weight_bits}, "
        f"post-ReLU uint{int_model.act_bits} [0..{act_max}], salida int16 (1 LSB = 1/256 Nm)",
        f"`ifndef ARCH_PARAMS_SVH",
        f"`define ARCH_PARAMS_SVH",
        f"",
        f"localparam int ARCH_PARALLEL_P = {parallel_p};",
        f"localparam int NUM_LAYERS = {n_layers};",
        f"localparam int INPUT_DIM  = 35;",
        f"localparam int OUTPUT_DIM = 7;",
        f"localparam int WEIGHT_BITS = {int_model.weight_bits};",
        f"localparam int ACT_BITS    = {int_model.act_bits};",
        f"localparam int INPUT_BITS  = {int_model.input_bits};",
        f"localparam int ACT_MAX     = {act_max};",
        f"localparam int Q_IN_MAX    = {q_in_max};",
        f"`define ARCH_ACT_MAX {act_max}",
        f"",
    ]

    # Rellenar hasta 5 slots (L1..L5) para que panda_mlp_core.sv use generate limpio
    for slot in range(1, 6):
        if slot <= n_layers:
            lm = layer_meta[slot - 1]
            svh_lines += [
                f"localparam int L{slot}_IN_DIM     = {lm['in_dim']};",
                f"localparam int L{slot}_OUT_DIM    = {lm['out_dim']};",
                f"localparam int L{slot}_M0         = {lm['M0']};",
                f"localparam int L{slot}_SHIFT      = {lm['shift_n']};",
                f"localparam bit L{slot}_IS_OUTPUT  = {1 if lm['is_output'] else 0};",
                f"localparam bit L{slot}_HAS_SKIP   = {1 if lm['has_skip'] else 0};",
                f"localparam int L{slot}_M0_SKIP    = {lm['M0_skip']};",
                f"localparam int L{slot}_SHIFT_SKIP = {lm['shift_skip']};",
                f'`define L{slot}_W_FILE "{lm["w_file"]}"',
                f'`define L{slot}_B_FILE "{lm["b_file"]}"',
                f"",
            ]
        else:
            svh_lines += [
                f"localparam int L{slot}_IN_DIM     = 1;",
                f"localparam int L{slot}_OUT_DIM    = 1;",
                f"localparam int L{slot}_M0         = 0;",
                f"localparam int L{slot}_SHIFT      = 1;",
                f"localparam bit L{slot}_IS_OUTPUT  = 0;",
                f"localparam bit L{slot}_HAS_SKIP   = 0;",
                f"localparam int L{slot}_M0_SKIP    = 0;",
                f"localparam int L{slot}_SHIFT_SKIP = 1;",
                f'`define L{slot}_W_FILE ""',
                f'`define L{slot}_B_FILE ""',
                f"",
            ]

    svh_lines.append("`endif // ARCH_PARAMS_SVH")
    svh_path = out_dir / "arch_params.svh"
    svh_path.write_text("\n".join(svh_lines) + "\n", encoding="utf-8")

    # 4. Generar vectores dorados reales desde Test (1000 muestras aleatorias + casos borde 0 y extremos)
    data = load_split_dataset(dataset_npz)
    test_mask = data["split"] == 2
    X_test = data["X"][test_mask]
    rng = np.random.default_rng(seed)
    chosen = rng.choice(len(X_test), size=min(n_test_vectors - 3, len(X_test)), replace=False)
    q_in_samples = in_quant.quantize_int8(X_test[chosen])

    # Añadir 3 casos de frontera explícitos: todo ceros, todo +q_in_max, todo -q_in_max
    edge_cases = np.vstack([
        np.zeros((1, 35), dtype=np.int8),
        np.full((1, 35), q_in_max, dtype=np.int8),
        np.full((1, 35), -q_in_max, dtype=np.int8),
    ])
    q_in_all = np.vstack([edge_cases, q_in_samples])  # (N, 35) int8
    q_gold_all = int_model.forward_int16(q_in_all)    # (N, 7) int16 exacto

    in_vec_file = out_dir / "test_vectors_in.mem"
    gold_vec_file = out_dir / "test_vectors_gold.mem"

    # Cada línea en test_vectors_in.mem tiene 35 bytes hex (elemento 34 MSB .. elemento 0 LSB)
    in_lines = []
    for row in q_in_all:
        in_lines.append("".join(f"{(int(v) & 0xFF):02X}" for v in reversed(row)))
    in_vec_file.write_text("\n".join(in_lines) + "\n", encoding="utf-8")

    # Cada línea en test_vectors_gold.mem tiene 7 valores int16 hex (elemento 6 MSB .. elemento 0 LSB)
    gold_lines = []
    for row in q_gold_all:
        gold_lines.append("".join(f"{(int(v) & 0xFFFF):04X}" for v in reversed(row)))
    gold_vec_file.write_text("\n".join(gold_lines) + "\n", encoding="utf-8")

    mem = int_model.memory_breakdown_bytes()
    meta = {
        "arch_id": arch_id,
        "weight_bits": int_model.weight_bits,
        "act_bits": int_model.act_bits,
        "input_bits": int_model.input_bits,
        "act_max": act_max,
        "q_in_max": q_in_max,
        "parallel_p": parallel_p,
        "num_layers": n_layers,
        "n_test_vectors": len(q_in_all),
        "memory_bytes": mem,
        "layers": layer_meta,
        "test_in_file": str(in_vec_file.resolve()),
        "test_gold_file": str(gold_vec_file.resolve()),
    }
    (out_dir / "export_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


def main():
    parser = argparse.ArgumentParser(description="Exporta redes QAT Integer-Only hacia SystemVerilog (DE25-Nano).")
    parser.add_argument("--archs", nargs="+", default=["A1", "A2", "A3", "A9", "A10"])
    parser.add_argument("--artifacts-dir", type=str, default="franka_fpga_ws/ml_qat/results_v2/artifacts")
    parser.add_argument("--dataset", type=str, default="franka_fpga_ws/data/panda_sim_30min_v2.npz")
    parser.add_argument("--out-root", type=str, default="franka_fpga_ws/fpga/generated")
    parser.add_argument("--parallel-p", type=int, default=16)
    parser.add_argument("--n-vectors", type=int, default=1000)
    args = parser.parse_args()

    for aid in args.archs:
        out_dir = Path(args.out_root) / aid
        meta = export_architecture(
            arch_id=aid,
            artifacts_dir=Path(args.artifacts_dir),
            dataset_npz=Path(args.dataset),
            out_dir=out_dir,
            parallel_p=args.parallel_p,
            n_test_vectors=args.n_vectors,
        )
        kb = meta["memory_bytes"]["total_bram_bytes"] / 1024.0
        print(
            f"[EXPORT OK] {aid:3s} -> {out_dir} | capas={meta['num_layers']} | "
            f"P={args.parallel_p} | BRAM={kb:.2f} KB | vectores={meta['n_test_vectors']}"
        )


if __name__ == "__main__":
    main()
