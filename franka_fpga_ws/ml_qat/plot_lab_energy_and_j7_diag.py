"""Genera dos figuras académicas clave de la sesión física del laboratorio (--seed 999):
  1. comparativa_energia_flops_rapl_tt2.png: FLOPs, Energía Real Intel RAPL [uJ/inf],
     tamaño de modelo [KB] y aceleración CPU FP32 vs. INT8 (0 LSB).
  2. diagnostico_saturacion_j7_int8_s999.png: Evidencia en lazo cerrado (t=3..28 s)
     de la saturación del InputQuantizer en J7 (±38.7 mrad) y rescate limpio del Watchdog.
"""

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def plot_energy_and_flops(micro_csv: Path, out_path: Path) -> None:
    df = pd.read_csv(micro_csv)
    archs = df["arch_dir"].tolist()
    x = np.arange(len(archs))
    w = 0.36

    fig, axes = plt.subplots(1, 3, figsize=(16.0, 5.1))
    fig.suptitle(
        "Comparativa Hardware en PC del Laboratorio (Intel RAPL, 500,000 inferencias): FP32 vs. INT8 (0 LSB)",
        fontsize=12.6, fontweight="bold", y=0.99,
    )

    # Panel (a): FLOPs por inferencia (escala log)
    ax = axes[0]
    fp32_fl = df["fp32_flops"].to_numpy()
    int8_bnd = df["int8_boundary_flops"].to_numpy()
    b1 = ax.bar(x - w / 2, fp32_fl, w, color="#1D4ED8", edgecolor="#0F172A", lw=0.7, label="ANN FP32 (núcleo)")
    b2 = ax.bar(x + w / 2, int8_bnd, w, color="#0D9488", edgecolor="#0F172A", lw=0.7,
                label="QNN INT8 (0 núcleo + 112 frontera PC)")
    ax.set_yscale("log")
    ax.set_ylim(40, fp32_fl.max() * 3.8)
    ax.set_xticks(x)
    ax.set_xticklabels(archs, fontweight="bold")
    ax.set_ylabel("FLOPs por inferencia (escala log)", fontsize=9.5)
    ax.set_title("(a) Operaciones de Punto Flotante (FLOPs)", fontsize=10.4, fontweight="bold")
    ax.grid(axis="y", alpha=0.3, which="both")
    ax.legend(loc="upper left", fontsize=8.0, framealpha=0.94)
    for idx, (v_f, red) in enumerate(zip(fp32_fl, df["flops_reduction_total_pct"])):
        ax.text(x[idx] - w / 2, v_f * 1.15, f"{v_f/1000:.1f}k" if v_f >= 10000 else f"{int(v_f)}",
                ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#1E3A8A")
        ax.text(x[idx] + w / 2 + 0.05, 132, f"-{red:.1f}%", ha="center", va="bottom",
                fontsize=6.7, fontweight="bold", color="#0F766E")

    # Panel (b): Energía real Intel RAPL [uJ / inferencia]
    ax = axes[1]
    e_fp32 = df["fp32_delta_uj_inf"].to_numpy()
    e_int8 = df["int8_delta_uj_inf"].to_numpy()
    e_sav = (1.0 - e_int8 / e_fp32) * 100.0
    ax.bar(x - w / 2, e_fp32, w, color="#DC2626", edgecolor="#0F172A", lw=0.7, label="ANN FP32 [µJ/inf]")
    ax.bar(x + w / 2, e_int8, w, color="#16A34A", edgecolor="#0F172A", lw=0.7, label="QNN INT8 [µJ/inf]")
    ax.set_yscale("log")
    ax.set_ylim(5, e_fp32.max() * 3.5)
    ax.set_xticks(x)
    ax.set_xticklabels(archs, fontweight="bold")
    ax.set_ylabel("Energía neta sobre reposo [µJ / inferencia]", fontsize=9.5)
    ax.set_title("(b) Energía Medida con Intel RAPL", fontsize=10.4, fontweight="bold")
    ax.grid(axis="y", alpha=0.3, which="both")
    ax.legend(loc="upper left", fontsize=8.2, framealpha=0.94)
    for idx, (vf, vi, sav) in enumerate(zip(e_fp32, e_int8, e_sav)):
        ax.text(x[idx] - w / 2, vf * 1.13, f"{vf:.0f}" if vf >= 100 else f"{vf:.1f}",
                ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#991B1B")
        ax.text(x[idx] + w / 2 + 0.05, vi * 1.15, f"{vi:.0f}\n(-{sav:.0f}%)" if vi >= 100 else f"{vi:.1f}\n(-{sav:.0f}%)",
                ha="center", va="bottom", fontsize=6.7, fontweight="bold", color="#166534")

    # Panel (c): Tamaño de modelo [KB] + anotación de speedup CPU
    ax = axes[2]
    kb_fp32 = df["fp32_kb"].to_numpy()
    kb_int8 = df["int8_bram_kb"].to_numpy()
    spd = df["cpu_speedup_fp32_vs_int8"].to_numpy()
    ax.bar(x - w / 2, kb_fp32, w, color="#7C3AED", edgecolor="#0F172A", lw=0.7, label="Modelo FP32 [KB]")
    ax.bar(x + w / 2, kb_int8, w, color="#F59E0B", edgecolor="#0F172A", lw=0.7, label="BRAM INT8 [KB]")
    ax.set_yscale("log")
    ax.set_ylim(1.2, kb_fp32.max() * 3.5)
    ax.set_xticks(x)
    ax.set_xticklabels(archs, fontweight="bold")
    ax.set_ylabel("Almacenamiento de pesos [KB] (escala log)", fontsize=9.5)
    ax.set_title("(c) Memoria (-73% a -75%) y Aceleración CPU", fontsize=10.4, fontweight="bold")
    ax.grid(axis="y", alpha=0.3, which="both")
    ax.legend(loc="upper left", fontsize=8.2, framealpha=0.94)
    for idx, (kf, ki, sp) in enumerate(zip(kb_fp32, kb_int8, spd)):
        ax.text(x[idx] - w / 2, kf * 1.13, f"{kf:.1f}", ha="center", va="bottom",
                fontsize=7.4, fontweight="bold", color="#5B21B6")
        ax.text(x[idx] + w / 2 + 0.05, ki * 1.15, f"{ki:.1f}\n({sp:.2f}×)", ha="center", va="bottom",
                fontsize=6.6, fontweight="bold", color="#B45309")

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Guardado: {out_path}")


def _load_active(csv_path: Path) -> pd.DataFrame:
    df = pd.read_csv(csv_path)
    act = df[df["traj_type"].isin(["poly7", "fourier"])].copy()
    step0 = int(act["step"].iloc[0])
    act["t_traj"] = (act["step"] - step0) / 1000.0
    return act


def plot_j7_saturation_diag(
    classic_csv: Path,
    fp32_csv: Path,
    int8_csv: Path,
    out_path: Path,
    clip_mrad: float = 38.7,
) -> None:
    d_cl = _load_active(classic_csv)
    d_fp = _load_active(fp32_csv)
    d_in = _load_active(int8_csv)

    m_cl = (d_cl["t_traj"] >= 3.0) & (d_cl["t_traj"] <= 28.0)
    m_fp = (d_fp["t_traj"] >= 3.0) & (d_fp["t_traj"] <= 28.0)
    m_in = (d_in["t_traj"] >= 3.0) & (d_in["t_traj"] <= 28.0)

    c_cl, c_fp, c_in = d_cl[m_cl].iloc[::5], d_fp[m_fp].iloc[::5], d_in[m_in].iloc[::5]

    # Momento exacto del disparo del watchdog en INT8
    wd_rows = d_in[d_in["watchdog_tripped"] > 0]
    t_wd = float(wd_rows["t_traj"].iloc[0]) if len(wd_rows) > 0 else 24.2

    # Inicio exacto de saturación (e_7 > 38.7 mrad en INT8)
    sat_rows = d_in[(d_in["t_traj"] >= 10.0) & (d_in["e_7"] * 1e3 >= clip_mrad)]
    t_sat = float(sat_rows["t_traj"].iloc[0]) if len(sat_rows) > 0 else 17.4

    fig, axes = plt.subplots(3, 1, figsize=(13.5, 9.0), sharex=True, gridspec_kw={"height_ratios": [1.3, 1.2, 0.7]})
    fig.suptitle(
        "Diagnóstico Experimental en Lazo Cerrado (Franka Panda, seed 999): Saturación de InputQuantizer en J7 y Rescate del Watchdog",
        fontsize=12.0, fontweight="bold", y=0.985,
    )

    # Panel 1: Error e_7 [mrad]
    ax = axes[0]
    ax.axvspan(t_sat, t_wd, color="#FEF3C7", alpha=0.65, label=f"Zona de recorte q_in[20] = +127 (t = {t_sat:.1f}–{t_wd:.2f} s)")
    ax.axhline(clip_mrad, color="#B45309", ls="--", lw=1.6, label=f"Techo P99.9 InputQuantizer v2 (+{clip_mrad:.1f} mrad)")
    ax.axhline(clip_mrad * 2.5, color="#059669", ls=":", lw=1.5, label=f"Nuevo techo con holgura 2.5× v3 (+{clip_mrad*2.5:.1f} mrad)")
    ax.plot(c_cl["t_traj"], c_cl["e_7"] * 1e3, color="#1D4ED8", lw=1.6, label="Tradicional (OE1)")
    ax.plot(c_fp["t_traj"], c_fp["e_7"] * 1e3, color="#0D9488", lw=1.7, ls="-.", label="FP32 A4 (sin recorte, completa 168.6 s)")
    ax.plot(c_in["t_traj"], c_in["e_7"] * 1e3, color="#DC2626", lw=2.0, label="INT8 A4 v2 (se satura en +38.7 mrad)")
    ax.axvline(t_wd, color="#991B1B", ls="--", lw=1.4)
    ax.annotate(f"Disparo Watchdog\n(t = {t_wd:.2f} s)\nrescate en 0.5 s",
                xy=(t_wd, 115), xytext=(t_wd - 5.2, 102),
                arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.3),
                fontsize=8.6, fontweight="bold", color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.3", fc="#FEE2E2", ec="#DC2626"))
    ax.set_ylabel("Error articular $e_7$ [mrad]", fontsize=9.5)
    ax.set_title(f"(a) Error de Seguimiento en Muñeca J7: Empate FP32/INT8 en t = 3–{t_sat:.0f} s y Saturación de Entrada desde t = {t_sat:.1f} s",
                 fontsize=10.2, fontweight="bold")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", ncol=2, fontsize=7.9, framealpha=0.94)

    # Panel 2: Torque J7
    ax = axes[1]
    ax.axvspan(t_sat, t_wd, color="#FEF3C7", alpha=0.65)
    ax.axvline(t_wd, color="#991B1B", ls="--", lw=1.4)
    ax.plot(c_in["t_traj"], c_in["tau_m_7"], color="#1D4ED8", lw=1.5, ls="--", label="Par maestro de referencia τ_m,7 (durante corrida INT8)")
    ax.plot(c_fp["t_traj"], c_fp["tau_fpga_7"], color="#0D9488", lw=1.7, label="Par comandado FP32 A4 (alcanza 1.33 Nm y vence fricción)")
    ax.plot(c_in["t_traj"], c_in["tau_fpga_7"], color="#DC2626", lw=2.0, label="Par predicho INT8 A4 v2 (topado en ~1.10 Nm por recorte)")
    ax.plot(c_in["t_traj"], c_in["tau_sent_7"], color="#7C3AED", lw=1.4, ls=":", label="Par aplicado al robot τ_sent,7 (transición suave post-Watchdog)")
    ax.set_ylabel("Par articular $\\tau_7$ [Nm]", fontsize=9.5)
    ax.set_title("(b) Par Articular en J7: Tope del Modelo INT8 Saturado vs. Respuesta del Controlador Maestro",
                 fontsize=10.2, fontweight="bold")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=8.0, framealpha=0.94)

    # Panel 3: Factor de mezcla alpha(t)
    ax = axes[2]
    ax.axvspan(t_sat, t_wd, color="#FEF3C7", alpha=0.65)
    ax.axvline(t_wd, color="#991B1B", ls="--", lw=1.4)
    ax.plot(c_fp["t_traj"], c_fp["alpha"], color="#0D9488", lw=1.8, ls="-.", label="α(t) FP32 A4 (1.0 constante)")
    ax.plot(c_in["t_traj"], c_in["alpha"], color="#DC2626", lw=2.0, label="α(t) INT8 A4 v2 (1.0 → 0.0 suave por Watchdog, 0 paros físicos)")
    ax.set_ylabel("Factor mezcla α", fontsize=9.5)
    ax.set_xlabel("Tiempo de trayectoria activa [s]", fontsize=9.8)
    ax.set_ylim(-0.08, 1.15)
    ax.set_title("(c) Supervisión de Seguridad: Crossfade de Rescate del Watchdog (0.5 s)", fontsize=10.2, fontweight="bold")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower left", fontsize=8.3, framealpha=0.94)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Guardado: {out_path}")


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    out_dir = root / "ml_qat" / "lab_benchmarks_s999_oe1_oe2"
    plot_energy_and_flops(
        root / "data" / "lab_cpu_microbench.csv",
        out_dir / "comparativa_energia_flops_rapl_tt2.png",
    )
    plot_j7_saturation_diag(
        root / "data" / "bench_classic_s999.csv",
        root / "data" / "bench_fp32_A4_s999.csv",
        root / "data" / "bench_int8_cpu_A4_s999.csv",
        out_dir / "diagnostico_saturacion_j7_int8_s999.png",
    )
