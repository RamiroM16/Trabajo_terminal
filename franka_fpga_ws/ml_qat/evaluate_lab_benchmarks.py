"""Evaluador comparativo de corridas físicas de laboratorio (OE1, OE2, OE3, OE4, OE5).

Lee uno o más archivos CSV grabados por `./panda_controller` sobre la misma trayectoria
estándar (ej. `--seed 999 --duration 120 --excitation 0.0`) y calcula:
  1. RMSE articular global y por articulación [mrad] y error máximo [mrad].
  2. RMSE y máximo de posición cartesiana 3D del efector final (brida) [mm]
     usando la cinemática directa exacta del Franka Emika Panda (MuJoCo FK).
  3. Diferencia de par neuronal vs. maestro (|tau_fpga - tau_m| [Nm]) cuando aplica.
  4. Latencia del lazo de control (media, P99, máx [us]), tasa CRC-OK y watchdog.
  5. Exporta tabla CSV, resumen Markdown y gráfica comparativa de barras (200 DPI).

Uso típico tras correr en laboratorio:
  python evaluate_lab_benchmarks.py \\
      --runs "Tradicional (OE1)=bench_classic.csv" \\
             "ANN FP32 CPU (OE2)=bench_fp32_A4.csv" \\
             "QNN INT8 CPU (0 LSB)=bench_int8_cpu_A4.csv" \\
             "QNN INT8 FPGA (OE3)=bench_int8_fpga_A4.csv" \\
      --out-dir franka_fpga_ws/ml_qat/lab_benchmarks
"""

import argparse
from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import pandas as pd

ML_DIR = Path(__file__).resolve().parent
WS_DIR = ML_DIR.parent
sys.path.insert(0, str(WS_DIR / "sim"))
from panda_config import PANDA_TORQUE_XML


class PandaFlangeFK:
    """Cinemática directa exacta del efector final (brida) usando el modelo oficial Panda."""

    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(PANDA_TORQUE_XML))
        self.data = mujoco.MjData(self.model)
        self.site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "flange_site")
        if self.site_id < 0:
            self.body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link7")
        else:
            self.body_id = -1

    def positions(self, Q: np.ndarray, stride: int = 1) -> np.ndarray:
        Q_sub = Q[::stride]
        pts = np.empty((len(Q_sub), 3), dtype=np.float64)
        for i in range(len(Q_sub)):
            self.data.qpos[:7] = Q_sub[i]
            mujoco.mj_kinematics(self.model, self.data)
            if self.site_id >= 0:
                pts[i] = self.data.site_xpos[self.site_id]
            else:
                pts[i] = self.data.xpos[self.body_id]
        return pts


def evaluate_csv(label: str, csv_path: Path, fk: PandaFlangeFK, fk_stride: int = 10) -> dict:
    df = pd.read_csv(csv_path)
    # Evaluar sobre trayectorias activas (poly7 + fourier), excluyendo homing y transiciones
    act = df[df["traj_type"].isin(["poly7", "fourier"])].copy()
    if len(act) == 0:
        act = df.copy()

    # Si hubo crossfade (alpha > 0 en algún punto), evaluar sobre el régimen autónomo (alpha >= 0.99)
    has_nn_ctrl = (act["alpha"].max() > 0.5) if "alpha" in act.columns else False
    if has_nn_ctrl:
        auto = act[act["alpha"] >= 0.99]
        if len(auto) > 1000:
            act = auto

    q_cols = [f"q_{j}" for j in range(1, 8)]
    qd_cols = [f"q_d_{j}" for j in range(1, 8)]
    e_cols = [f"e_{j}" for j in range(1, 8)]
    tm_cols = [f"tau_m_{j}" for j in range(1, 8)]
    tf_cols = [f"tau_fpga_{j}" for j in range(1, 8)]
    ts_cols = [f"tau_sent_{j}" for j in range(1, 8)]

    Q = act[q_cols].to_numpy(dtype=np.float64)
    Qd = act[qd_cols].to_numpy(dtype=np.float64)
    E = act[e_cols].to_numpy(dtype=np.float64)
    Tm = act[tm_cols].to_numpy(dtype=np.float64)
    Tf = act[tf_cols].to_numpy(dtype=np.float64)
    Ts = act[ts_cols].to_numpy(dtype=np.float64)

    joint_rmse_mrad = np.sqrt(np.mean(E ** 2, axis=0)) * 1e3
    global_rmse_mrad = float(np.sqrt(np.mean(E ** 2)) * 1e3)
    max_joint_err_mrad = float(np.max(np.abs(E)) * 1e3)

    # Error cartesiano 3D del efector final (muestreado cada fk_stride ms -> 100 Hz, exacto y rápido)
    p_real = fk.positions(Q, stride=fk_stride)
    p_des = fk.positions(Qd, stride=fk_stride)
    ee_dist_mm = np.linalg.norm(p_real - p_des, axis=1) * 1e3
    ee_rmse_mm = float(np.sqrt(np.mean(ee_dist_mm ** 2)))
    ee_max_mm = float(np.max(ee_dist_mm))

    nn_active = float(np.max(np.abs(Tf))) > 1e-6
    tau_nn_rmse = float(np.sqrt(np.mean((Tf - Tm) ** 2))) if nn_active else float("nan")

    lat = act["latency_us"].to_numpy(dtype=np.float64)
    crc_rate = float(np.mean(act["crc_ok"] == 1) * 100.0) if "crc_ok" in act.columns else 100.0
    wd_trips = int(np.sum(act["watchdog_tripped"] > 0)) if "watchdog_tripped" in act.columns else 0

    row = {
        "label": label,
        "csv": csv_path.name,
        "samples": int(len(act)),
        "duration_s": round(len(act) / 1000.0, 2),
        "joint_rmse_mrad": round(global_rmse_mrad, 3),
        "joint_max_mrad": round(max_joint_err_mrad, 2),
        "ee_rmse_mm": round(ee_rmse_mm, 3),
        "ee_max_mm": round(ee_max_mm, 2),
        "tau_nn_vs_master_rmse_nm": round(tau_nn_rmse, 4) if nn_active else None,
        "max_abs_tau_sent_nm": round(float(np.max(np.abs(Ts))), 3),
        "lat_mean_us": round(float(np.mean(lat)), 2),
        "lat_p99_us": round(float(np.percentile(lat, 99)), 2),
        "lat_max_us": round(float(np.max(lat)), 2),
        "crc_ok_pct": round(crc_rate, 3),
        "watchdog_steps": wd_trips,
    }
    for j in range(7):
        row[f"j{j+1}_rmse_mrad"] = round(float(joint_rmse_mrad[j]), 2)
    return row


def plot_benchmark_summary(df: pd.DataFrame, out_path: Path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(14.0, 4.6))
    fig.suptitle("Comparativa Experimental en Franka Emika Panda (1 kHz): Precisión Articular, Efector Final y Latencia",
                 fontweight="bold", fontsize=11.5)
    colors = ["#1D4ED8", "#0F766E", "#6D28D9", "#B45309", "#15803D", "#DC2626"]
    x = np.arange(len(df))
    bar_c = [colors[i % len(colors)] for i in range(len(df))]

    # 1. RMSE Articular Global [mrad]
    axes[0].bar(x, df["joint_rmse_mrad"], color=bar_c, edgecolor="#0F172A", width=0.58)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(df["label"], rotation=15, ha="right", fontsize=8.3)
    axes[0].set_ylabel("RMSE Articular Global [mrad]")
    axes[0].set_title("(a) Precisión Articular (7 GDL)")
    axes[0].grid(True, axis="y", alpha=0.3)
    for xi, v in zip(x, df["joint_rmse_mrad"]):
        axes[0].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.2, fontweight="bold")

    # 2. RMSE Cartesiano Efector Final [mm]
    axes[1].bar(x, df["ee_rmse_mm"], color=bar_c, edgecolor="#0F172A", width=0.58)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(df["label"], rotation=15, ha="right", fontsize=8.3)
    axes[1].set_ylabel("RMSE Posición Efector Final [mm]")
    axes[1].set_title("(b) Precisión Cartesiana 3D (Brida)")
    axes[1].grid(True, axis="y", alpha=0.3)
    for xi, v in zip(x, df["ee_rmse_mm"]):
        axes[1].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.2, fontweight="bold")

    # 3. Latencia Media y P99 [us]
    w = 0.34
    axes[2].bar(x - w / 2, df["lat_mean_us"], width=w, color="#2563EB", label="Media [µs]")
    axes[2].bar(x + w / 2, df["lat_p99_us"], width=w, color="#D97706", label="P99 [µs]")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(df["label"], rotation=15, ha="right", fontsize=8.3)
    axes[2].set_ylabel("Latencia del Callback 1 kHz [µs]")
    axes[2].set_title("(c) Latencia Medida en Tiempo Real")
    axes[2].grid(True, axis="y", alpha=0.3)
    axes[2].legend(fontsize=8.0)

    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Evalua y compara CSVs fisicos de benchmark (articular + cartesiano EE + latencia).")
    parser.add_argument("--runs", nargs="+", required=True, help="Lista de pares 'Etiqueta=ruta.csv'")
    parser.add_argument("--out-dir", type=str, default="franka_fpga_ws/ml_qat/lab_benchmarks")
    parser.add_argument("--fk-stride", type=int, default=10, help="Paso de submuestreo para FK cartesiana (10 = 100 Hz).")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    fk = PandaFlangeFK()

    rows = []
    for item in args.runs:
        if "=" not in item:
            raise ValueError(f"Formato invalido '{item}'. Usa 'Etiqueta=ruta.csv'.")
        label, path_str = item.split("=", 1)
        row = evaluate_csv(label.strip(), Path(path_str.strip()), fk, fk_stride=args.fk_stride)
        rows.append(row)
        print(
            f"  {row['label']:24s} | dur={row['duration_s']:6.1f}s | "
            f"Articular={row['joint_rmse_mrad']:6.2f} mrad (max {row['joint_max_mrad']:5.2f}) | "
            f"Efector Final={row['ee_rmse_mm']:5.2f} mm (max {row['ee_max_mm']:5.2f}) | "
            f"Lat={row['lat_mean_us']:5.1f}/{row['lat_p99_us']:5.1f}/{row['lat_max_us']:5.1f} us | "
            f"CRC={row['crc_ok_pct']:.2f}% | WD={row['watchdog_steps']}"
        )

    df = pd.DataFrame(rows)
    df.to_csv(out_dir / "benchmark_summary.csv", index=False)
    plot_benchmark_summary(df, out_dir / "benchmark_comparison.png")

    md_lines = [
        "# Resumen Comparativo de Benchmarks Físicos (Franka Emika Panda, 1 kHz)",
        "",
        "| Escenario | Duración [s] | RMSE Articular [mrad] | RMSE Efector Final [mm] | Máx. EE [mm] | Latencia media / P99 / máx [µs] | CRC OK [%] | Watchdog |",
        "| :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: |",
    ]
    for _, r in df.iterrows():
        md_lines.append(
            f"| **{r['label']}** | {r['duration_s']:.1f} | {r['joint_rmse_mrad']:.2f} | "
            f"**{r['ee_rmse_mm']:.2f}** | {r['ee_max_mm']:.2f} | "
            f"{r['lat_mean_us']:.1f} / {r['lat_p99_us']:.1f} / {r['lat_max_us']:.1f} | "
            f"{r['crc_ok_pct']:.2f} | {r['watchdog_steps']} |"
        )
    (out_dir / "benchmark_summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(f"\nGuardado en: {out_dir / 'benchmark_summary.csv'} y {out_dir / 'benchmark_comparison.png'}")


if __name__ == "__main__":
    main()
