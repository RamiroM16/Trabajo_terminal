"""Orquestador automático de exportación y verificación RTL bit-exact (0 LSB)
para el Top 5 Pareto (A1, A2, A3, A9, A10) + A8 de contraste.

Para cada arquitectura:
  1. Exporta pesos int8 (.mem), sesgos int32 (.mem), arch_params.svh,
     input_scaler.txt y 1,000 vectores dorados reales desde Test.
  2. Compila y simula `panda_mlp_avalon_mm` + `panda_mlp_core` + `mlp_layer_mac`
     en Verilator 5.x (SystemVerilog nativo con reloj 100 MHz).
  3. Exige error máximo = 0 LSB en los 1,000 x 7 = 7,000 pares int16 y registra
     el conteo exacto de ciclos de reloj hardware y latencia real a 100 MHz.
  4. Guarda `rtl_verification_report.json` y `rtl_verification_report.csv`.
"""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import pandas as pd

FPGA_DIR = Path(__file__).resolve().parent
WS_DIR = FPGA_DIR.parent
TOOLS_BIN = WS_DIR / ".tools" / "oss-cad-suite" / "bin"

sys.path.insert(0, str(FPGA_DIR))
from export_to_fpga import export_architecture


def find_tool(name: str) -> str:
    local = TOOLS_BIN / name
    if local.exists():
        return str(local)
    found = shutil.which(name)
    if found:
        return found
    raise FileNotFoundError(f"No se encontró herramienta RTL '{name}' en {TOOLS_BIN} ni en PATH.")


def verify_one_architecture(
    arch_id: str,
    artifacts_dir: Path,
    dataset_npz: Path,
    gen_root: Path,
    parallel_p: int,
    n_vectors: int,
    verilator_bin: str,
) -> dict:
    t0 = time.perf_counter()
    arch_dir = gen_root / arch_id
    meta = export_architecture(
        arch_id=arch_id,
        artifacts_dir=artifacts_dir,
        dataset_npz=dataset_npz,
        out_dir=arch_dir,
        parallel_p=parallel_p,
        n_test_vectors=n_vectors,
    )

    rtl_dir = FPGA_DIR / "rtl"
    tb_file = FPGA_DIR / "tb" / "tb_panda_mlp.sv"
    obj_dir = arch_dir / "obj_dir"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)

    env = os.environ.copy()
    env["PATH"] = f"{TOOLS_BIN}:{env.get('PATH', '')}"

    # Compilar en Verilator (--binary compila y enlaza el ejecutable de simulación SystemVerilog)
    cmd_build = [
        verilator_bin,
        "--binary",
        "--timing",
        "-j", "4",
        "-Wno-WIDTHEXPAND",
        "-Wno-WIDTHTRUNC",
        "-Wno-UNUSEDSIGNAL",
        "-Wno-UNUSEDPARAM",
        "-Wno-BLKSEQ",
        f"-I{arch_dir}",
        f"-I{rtl_dir}",
        "--Mdir", str(obj_dir),
        "--top-module", "tb_panda_mlp",
        str(rtl_dir / "mlp_layer_mac.sv"),
        str(rtl_dir / "panda_mlp_core.sv"),
        str(rtl_dir / "panda_mlp_avalon_mm.sv"),
        str(tb_file),
    ]
    res_build = subprocess.run(cmd_build, env=env, capture_output=True, text=True)
    if res_build.returncode != 0:
        print(f"[ERROR COMPILACIÓN VERILATOR {arch_id}]\n{res_build.stdout}\n{res_build.stderr}")
        raise RuntimeError(f"Verilator build falló para {arch_id}")

    sim_bin = obj_dir / "Vtb_panda_mlp"
    cmd_run = [
        str(sim_bin),
        f"+IN_FILE={meta['test_in_file']}",
        f"+GOLD_FILE={meta['test_gold_file']}",
    ]
    res_run = subprocess.run(cmd_run, env=env, capture_output=True, text=True)
    output_text = res_run.stdout + "\n" + res_run.stderr
    if res_run.returncode != 0 or "PASS_BIT_EXACT_0_LSB" not in output_text:
        print(f"[ERROR SIMULACIÓN {arch_id}]\n{output_text}")
        raise RuntimeError(f"Verificación bit-exact falló para {arch_id}")

    m_cyc = re.search(r"Ciclos de reloj\s*:\s*(\d+)\s*ciclos", output_text)
    m_err = re.search(r"Max Abs Error\s*=\s*(\d+)\s*LSB", output_text)
    cycles = int(m_cyc.group(1)) if m_cyc else -1
    max_err_lsb = int(m_err.group(1)) if m_err else -1

    # Limpiar obj_dir para no dejar binarios temporales pesados
    shutil.rmtree(obj_dir, ignore_errors=True)

    elapsed = time.perf_counter() - t0
    return {
        "arch_id": arch_id,
        "parallel_p": parallel_p,
        "num_layers": meta["num_layers"],
        "bram_kb": round(meta["memory_bytes"]["total_bram_bytes"] / 1024.0, 2),
        "vectors_tested": meta["n_test_vectors"],
        "outputs_checked": meta["n_test_vectors"] * 7,
        "max_abs_err_lsb": max_err_lsb,
        "rtl_cycles": cycles,
        "latency_us_100mhz": round(cycles / 100.0, 2),
        "latency_us_200mhz": round(cycles / 200.0, 2),
        "status": "PASS_0_LSB" if max_err_lsb == 0 else "FAIL",
        "verify_time_s": round(elapsed, 2),
    }


def main():
    parser = argparse.ArgumentParser(description="Verificación automática RTL bit-exact (0 LSB) en Verilator.")
    parser.add_argument("--archs", nargs="+", default=["A1", "A2", "A3", "A8", "A9", "A10"])
    parser.add_argument("--artifacts-dir", type=str, default="franka_fpga_ws/ml_qat/results_v2/artifacts")
    parser.add_argument("--dataset", type=str, default="franka_fpga_ws/data/panda_sim_30min_v2.npz")
    parser.add_argument("--out-root", type=str, default="franka_fpga_ws/fpga/generated")
    parser.add_argument("--parallel-p", type=int, default=16)
    parser.add_argument("--n-vectors", type=int, default=1000)
    args = parser.parse_args()

    verilator_bin = find_tool("verilator")
    print(f"Usando Verilator: {verilator_bin}")
    print(f"Verificando arquitecturas: {args.archs} (P={args.parallel_p} MACs/ciclo, {args.n_vectors} vectores dorados c/u)\n")

    rows = []
    for aid in args.archs:
        row = verify_one_architecture(
            arch_id=aid,
            artifacts_dir=Path(args.artifacts_dir),
            dataset_npz=Path(args.dataset),
            gen_root=Path(args.out_root),
            parallel_p=args.parallel_p,
            n_vectors=args.n_vectors,
            verilator_bin=verilator_bin,
        )
        rows.append(row)
        print(
            f"  [PASS 0 LSB] {row['arch_id']:3s} | Capas={row['num_layers']} | BRAM={row['bram_kb']:6.2f} KB | "
            f"Ciclos RTL={row['rtl_cycles']:5,d} ({row['latency_us_100mhz']:5.2f} µs @ 100 MHz, "
            f"{row['latency_us_200mhz']:5.2f} µs @ 200 MHz) | "
            f"Verificados={row['outputs_checked']:,d} salidas int16 | MaxErr={row['max_abs_err_lsb']} LSB | {row['verify_time_s']:.1f}s"
        )

    out_root = Path(args.out_root)
    df = pd.DataFrame(rows)
    df.to_csv(out_root / "rtl_verification_report.csv", index=False)
    (out_root / "rtl_verification_report.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(f"\nReporte guardado en: {out_root / 'rtl_verification_report.csv'}")


if __name__ == "__main__":
    main()
