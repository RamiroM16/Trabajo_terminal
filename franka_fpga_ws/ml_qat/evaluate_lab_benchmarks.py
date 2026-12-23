"""Evaluador comparativo y graficador de seguimiento para corridas físicas de laboratorio
(OE1, OE2, OE3, OE4, OE5 — Franka Emika Panda a 1 kHz).

Lee uno o más archivos CSV grabados por `./panda_controller` (idealmente sobre la misma
semilla estándar, ej. `--seed 999 --duration 120 --excitation 0.0`, o comparando v1 vs v2)
y genera automáticamente:
  1. `benchmark_summary.csv` y `benchmark_summary.md` (métricas articulares, cartesianas EE,
     par neuronal vs. maestro, latencia media/P99/máx, CRC y Watchdog).
  2. `benchmark_comparison.png`: barras comparativas (RMSE articular, EE 3D [mm] y latencia).
  3. `overlay_tracking_error_7joints.png`: error de seguimiento e_j(t) [mrad] de las 7 juntas
     superpuesto corrida contra corrida en el tiempo.
  4. `overlay_q_vs_qd_7joints.png`: referencia q_d(t) vs. posición real q(t) [rad] en J1–J7
     superpuesta para cada controlador.
  5. `overlay_ee_error_and_distribution.png`: error cartesiano 3D del efector final ||p_d - p||
     [mm] en el tiempo + función de distribución acumulada (ECDF, percentiles P50/P95/P99).
  6. `overlay_cartesian_pos_3d.png`: posición cartesiana deseada vs. actual del efector final
     en X(t), Y(t), Z(t) [m] + trayectoria espacial 3D (X, Y, Z).
  7. `overlay_torques_7joints.png`: pares comandados tau_sent(t) [Nm] superpuestos en J1–J7.

Uso típico:
  python evaluate_lab_benchmarks.py \\
      --runs "Tradicional (OE1)=bench_classic_s999.csv" \\
             "ANN FP32 CPU (OE2)=bench_fp32_A4_s999.csv" \\
             "QNN INT8 CPU (0 LSB)=bench_int8_cpu_A4_s999.csv" \\
             "QNN INT8 FPGA (OE3)=bench_int8_fpga_A4_s999.csv" \\
      --out-dir franka_fpga_ws/ml_qat/lab_benchmarks
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import sys
from typing import List, Optional, Tuple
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

PALETTE = ["#1D4ED8", "#0F766E", "#6D28D9", "#D97706", "#DC2626", "#15803D"]
LINESTYLES = ["-", "--", "-.", ":", "-", "--"]


class PandaFlangeFK:
    """Cinemática directa exacta del efector final (brida) usando el modelo oficial Panda."""

    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(PANDA_TORQUE_XML))
        self.data = mujoco.MjData(self.model)
        self.site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "flange_site")
        self.body_id = -1 if self.site_id >= 0 else mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link7")

    def positions(self, Q: np.ndarray, stride: int = 1) -> np.ndarray:
        Q_sub = Q[::stride]
        pts = np.empty((len(Q_sub), 3), dtype=np.float64)
        for i in range(len(Q_sub)):
            self.data.qpos[:7] = Q_sub[i]
            mujoco.mj_kinematics(self.model, self.data)
            pts[i] = self.data.site_xpos[self.site_id] if self.site_id >= 0 else self.data.xpos[self.body_id]
        return pts


@dataclass
class RunTrace:
    label: str
    metrics: dict
    t_s: np.ndarray            # (M,) tiempo submuestreado para curvas [s]
    Q: np.ndarray              # (M, 7) [rad]
    Qd: np.ndarray             # (M, 7) [rad]
    E_mrad: np.ndarray         # (M, 7) [mrad]
    Tau_sent: np.ndarray       # (M, 7) [Nm]
    t_ee_s: np.ndarray         # (K,) tiempo de FK [s]
    p_real_m: np.ndarray       # (K, 3) posición real del efector final [m]
    p_des_m: np.ndarray        # (K, 3) posición deseada del efector final [m]
    ee_dist_mm: np.ndarray     # (K,) error 3D del efector final [mm]


def evaluate_csv(
    label: str,
    csv_path: Path,
    fk: PandaFlangeFK,
    fk_stride: int = 10,
    plot_stride: int = 10,
) -> RunTrace:
    df = pd.read_csv(csv_path)
    act_all = df[df["traj_type"].isin(["poly7", "fourier"])].copy()
    if len(act_all) == 0:
        act_all = df.copy()
    first_act_step = int(act_all["step"].iloc[0]) if "step" in act_all.columns else 0
    act = act_all

    # Si hubo crossfade (alpha > 0 en algún punto), evaluar métricas sobre régimen autónomo (alpha >= 0.99)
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

    p_real = fk.positions(Q, stride=fk_stride)
    p_des = fk.positions(Qd, stride=fk_stride)
    ee_dist_mm = np.linalg.norm(p_real - p_des, axis=1) * 1e3
    ee_rmse_mm = float(np.sqrt(np.mean(ee_dist_mm ** 2)))
    ee_p95_mm = float(np.percentile(ee_dist_mm, 95))
    ee_max_mm = float(np.max(ee_dist_mm))

    nn_active = float(np.max(np.abs(Tf))) > 1e-6
    tau_nn_rmse = float(np.sqrt(np.mean((Tf - Tm) ** 2))) if nn_active else float("nan")

    lat = act["latency_us"].to_numpy(dtype=np.float64)
    crc_rate = float(np.mean(act["crc_ok"] == 1) * 100.0) if "crc_ok" in act.columns else 100.0
    wd_trips = int(np.sum(act["watchdog_tripped"] > 0)) if "watchdog_tripped" in act.columns else 0

    metrics = {
        "label": label,
        "csv": csv_path.name,
        "samples": int(len(act)),
        "duration_s": round(len(act) / 1000.0, 2),
        "joint_rmse_mrad": round(global_rmse_mrad, 3),
        "joint_max_mrad": round(max_joint_err_mrad, 2),
        "ee_rmse_mm": round(ee_rmse_mm, 3),
        "ee_p95_mm": round(ee_p95_mm, 2),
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
        metrics[f"j{j+1}_rmse_mrad"] = round(float(joint_rmse_mrad[j]), 2)

    if "step" in act.columns:
        t_full = (act["step"].to_numpy(dtype=np.float64) - float(first_act_step)) / 1000.0
    else:
        t_full = np.arange(len(Q), dtype=np.float64) / 1000.0
    t_ee = t_full[::fk_stride]
    return RunTrace(
        label=label,
        metrics=metrics,
        t_s=t_full[::plot_stride],
        Q=Q[::plot_stride],
        Qd=Qd[::plot_stride],
        E_mrad=(E[::plot_stride] * 1e3),
        Tau_sent=Ts[::plot_stride],
        t_ee_s=t_ee,
        p_real_m=p_real,
        p_des_m=p_des,
        ee_dist_mm=ee_dist_mm,
    )


def _window_mask(t: np.ndarray, t_window: Optional[Tuple[float, float]]) -> np.ndarray:
    if t_window is None:
        return np.ones(len(t), dtype=bool)
    return (t >= t_window[0]) & (t <= t_window[1])


def plot_benchmark_summary(df: pd.DataFrame, out_path: Path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(14.2, 4.7))
    fig.suptitle("Comparativa Experimental en Franka Emika Panda (1 kHz): Precisión Articular, Efector Final y Latencia",
                 fontweight="bold", fontsize=11.8)
    x = np.arange(len(df))
    bar_c = [PALETTE[i % len(PALETTE)] for i in range(len(df))]

    axes[0].bar(x, df["joint_rmse_mrad"], color=bar_c, edgecolor="#0F172A", width=0.56)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(df["label"], rotation=14, ha="right", fontsize=8.4)
    axes[0].set_ylabel("RMSE Articular Global [mrad]")
    axes[0].set_title("(a) Precisión Articular (7 GDL)")
    axes[0].grid(True, axis="y", alpha=0.3)
    for xi, v in zip(x, df["joint_rmse_mrad"]):
        axes[0].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.3, fontweight="bold")

    axes[1].bar(x, df["ee_rmse_mm"], color=bar_c, edgecolor="#0F172A", width=0.56)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(df["label"], rotation=14, ha="right", fontsize=8.4)
    axes[1].set_ylabel("RMSE Posición Efector Final [mm]")
    axes[1].set_title("(b) Precisión Cartesiana 3D (Brida)")
    axes[1].grid(True, axis="y", alpha=0.3)
    for xi, v in zip(x, df["ee_rmse_mm"]):
        axes[1].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.3, fontweight="bold")

    w = 0.34
    axes[2].bar(x - w / 2, df["lat_mean_us"], width=w, color="#2563EB", label="Media [µs]")
    axes[2].bar(x + w / 2, df["lat_p99_us"], width=w, color="#D97706", label="P99 [µs]")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(df["label"], rotation=14, ha="right", fontsize=8.4)
    axes[2].set_ylabel("Latencia del Callback 1 kHz [µs]")
    axes[2].set_title("(c) Latencia Medida en Tiempo Real")
    axes[2].grid(True, axis="y", alpha=0.3)
    axes[2].legend(fontsize=8.2)

    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_tracking_error_7joints(
    traces: List[RunTrace],
    out_path: Path,
    t_window: Optional[Tuple[float, float]] = None,
) -> None:
    """Superpone el error de seguimiento articular e_j(t) = q_d(t) - q(t) [mrad] en J1–J7."""
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.2), sharex=False)
    win_lbl = f" (ventana {t_window[0]:.0f}–{t_window[1]:.0f} s)" if t_window else ""
    fig.suptitle(
        f"Error de Seguimiento Articular Superpuesto $e_j(t) = q_{{d,j}}(t) - q_j(t)$ en las 7 Articulaciones{win_lbl}",
        fontweight="bold", fontsize=12.6, y=0.985
    )
    flat_ax = axes.flatten()

    for j in range(7):
        ax = flat_ax[j]
        ax.axhline(0.0, color="#94A3B8", lw=0.9, ls="--", zorder=1)
        for idx, tr in enumerate(traces):
            m = _window_mask(tr.t_s, t_window)
            c = PALETTE[idx % len(PALETTE)]
            ls = LINESTYLES[idx % len(LINESTYLES)]
            rms_j = tr.metrics[f"j{j+1}_rmse_mrad"]
            ax.plot(tr.t_s[m], tr.E_mrad[m, j], color=c, ls=ls, lw=1.25, alpha=0.88,
                    label=f"{tr.label} (RMS={rms_j:.2f} mrad)")
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold", color="#0F172A")
        ax.set_ylabel("Error $e$ [mrad]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        ax.legend(loc="upper right", fontsize=7.2, framealpha=0.92)

    # Panel 8: Norma RMS instantánea global de error ||e(t)||_RMS [mrad]
    ax_g = flat_ax[7]
    for idx, tr in enumerate(traces):
        m = _window_mask(tr.t_s, t_window)
        c = PALETTE[idx % len(PALETTE)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        rms_inst = np.sqrt(np.mean(tr.E_mrad[m] ** 2, axis=1))
        ax_g.plot(tr.t_s[m], rms_inst, color=c, ls=ls, lw=1.35, alpha=0.90,
                  label=f"{tr.label} (Global={tr.metrics['joint_rmse_mrad']:.2f} mrad)")
    ax_g.set_title("Error RMS Instantáneo Global (7 GDL)", fontsize=9.8, fontweight="bold", color="#0F172A")
    ax_g.set_ylabel("RMS$(e_1..e_7)$ [mrad]", fontsize=8.4)
    ax_g.set_xlabel("Tiempo activo [s]", fontsize=8.2)
    ax_g.grid(True, alpha=0.28)
    ax_g.legend(loc="upper right", fontsize=7.4, framealpha=0.92)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def _same_reference(traces: List[RunTrace]) -> bool:
    if len(traces) <= 1:
        return True
    ref = traces[0]
    for tr in traces[1:]:
        t_lo = max(float(ref.t_s[0]), float(tr.t_s[0]))
        t_hi = min(float(ref.t_s[-1]), float(tr.t_s[-1]))
        if t_hi <= t_lo + 1.0:
            return False
        t_grid = np.linspace(t_lo, t_hi, 300)
        for j in range(7):
            qd_ref = np.interp(t_grid, ref.t_s, ref.Qd[:, j])
            qd_tr = np.interp(t_grid, tr.t_s, tr.Qd[:, j])
            if float(np.max(np.abs(qd_ref - qd_tr))) > 2e-2:
                return False
    return True


def plot_overlay_q_vs_qd_7joints(
    traces: List[RunTrace],
    out_path: Path,
    t_window: Optional[Tuple[float, float]] = None,
) -> None:
    """Superpone la referencia q_d(t) contra la trayectoria ejecutada q(t) [rad] en J1–J7."""
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.2))
    win_lbl = f" (ventana {t_window[0]:.0f}–{t_window[1]:.0f} s)" if t_window else ""
    fig.suptitle(
        f"Seguimiento de Trayectoria Articular: Posición Deseada $q_d(t)$ vs. Actual $q(t)${win_lbl}",
        fontweight="bold", fontsize=12.6, y=0.985
    )
    flat_ax = axes.flatten()
    shared_ref = _same_reference(traces)

    for j in range(7):
        ax = flat_ax[j]
        if shared_ref:
            m_ref = _window_mask(traces[0].t_s, t_window)
            ax.plot(traces[0].t_s[m_ref], traces[0].Qd[m_ref, j], color="#0F172A", lw=2.0, ls="--",
                    label="Deseada $q_d(t)$", zorder=2)
        for idx, tr in enumerate(traces):
            m = _window_mask(tr.t_s, t_window)
            c = PALETTE[idx % len(PALETTE)]
            if not shared_ref:
                ax.plot(tr.t_s[m], tr.Qd[m, j], color=c, lw=1.15, ls="--", alpha=0.55,
                        label=f"Deseada ({tr.label})", zorder=2)
            ax.plot(tr.t_s[m], tr.Q[m, j], color=c, lw=1.45, alpha=0.92,
                    label=f"Actual ({tr.label})", zorder=3 + idx)
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold", color="#0F172A")
        ax.set_ylabel("Posición $q$ [rad]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        if j == 0:
            ax.legend(loc="best", fontsize=7.0, framealpha=0.92)

    ax_leg = flat_ax[7]
    ax_leg.axis("off")
    handles, labels = flat_ax[0].get_legend_handles_labels()
    ncol = 2 if len(handles) > 5 else 1
    ax_leg.legend(handles, labels, loc="upper center", ncol=ncol, fontsize=7.6 if ncol == 2 else 8.6,
                  frameon=True, title="Curvas Superpuestas", title_fontsize=9.2,
                  bbox_to_anchor=(0.5, 1.0))
    lines = ["Resumen RMSE por corrida (ventana completa):"]
    for tr in traces:
        m = tr.metrics
        lines.append(
            f"• {tr.label}: Articular = {m['joint_rmse_mrad']:.2f} mrad | "
            f"EE = {m['ee_rmse_mm']:.2f} mm (P95 = {m['ee_p95_mm']:.2f} mm)"
        )
    ax_leg.text(0.5, 0.48 if ncol == 2 else 0.34, "\n".join(lines), ha="center", va="top",
                fontsize=7.6 if len(traces) > 5 else 8.4,
                color="#334155", linespacing=1.28,
                bbox=dict(boxstyle="round,pad=0.40", fc="#F8FAFC", ec="#CBD5E1"))

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_cartesian_pos_3d(
    traces: List[RunTrace],
    out_path: Path,
    t_window: Optional[Tuple[float, float]] = None,
) -> None:
    """Posición cartesiana deseada vs. actual del efector final: X(t), Y(t), Z(t) y curva 3D."""
    fig = plt.figure(figsize=(15.0, 8.2))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.15, 1.05], wspace=0.22, hspace=0.34)
    win_lbl = f" (ventana {t_window[0]:.0f}–{t_window[1]:.0f} s)" if t_window else ""
    fig.suptitle(
        f"Seguimiento Cartesiano del Efector Final (Brida): Posición Deseada vs. Actual en X, Y, Z y 3D{win_lbl}",
        fontweight="bold", fontsize=12.4, y=0.975
    )

    shared_ref = _same_reference(traces)
    coord_names = ["X [m]", "Y [m]", "Z [m]"]
    ax_xyz = [fig.add_subplot(gs[i, 0]) for i in range(3)]
    ax_3d = fig.add_subplot(gs[:, 1], projection="3d")

    for c_idx in range(3):
        ax = ax_xyz[c_idx]
        if shared_ref:
            m0 = _window_mask(traces[0].t_ee_s, t_window)
            ax.plot(traces[0].t_ee_s[m0], traces[0].p_des_m[m0, c_idx], color="#0F172A", lw=2.0, ls="--",
                    label="Deseada $\\mathbf{p}_d(t)$", zorder=2)
        for idx, tr in enumerate(traces):
            m = _window_mask(tr.t_ee_s, t_window)
            col = PALETTE[idx % len(PALETTE)]
            if not shared_ref:
                ax.plot(tr.t_ee_s[m], tr.p_des_m[m, c_idx], color=col, lw=1.15, ls="--", alpha=0.55,
                        label=f"Deseada ({tr.label})", zorder=2)
            ax.plot(tr.t_ee_s[m], tr.p_real_m[m, c_idx], color=col, lw=1.45, alpha=0.92,
                    label=f"Actual ({tr.label})", zorder=3 + idx)
        ax.set_ylabel(coord_names[c_idx], fontsize=9.0, fontweight="bold")
        ax.grid(True, alpha=0.28)
        if c_idx == 0:
            ax.set_title("(a) Evolución Temporal de Coordenadas Cartesianas (Brida)", fontsize=10.2, fontweight="bold")
            ax.legend(loc="best", fontsize=7.5, framealpha=0.92, ncol=2)
        if c_idx == 2:
            ax.set_xlabel("Tiempo activo [s]", fontsize=9.0)

    # Panel derecho: Trayectoria 3D espacial (X, Y, Z)
    if shared_ref:
        m0 = _window_mask(traces[0].t_ee_s, t_window)
        pd0 = traces[0].p_des_m[m0]
        ax_3d.plot(pd0[:, 0], pd0[:, 1], pd0[:, 2], color="#0F172A", lw=2.1, ls="--",
                   label="Trayectoria deseada $\\mathbf{p}_d$", zorder=2)
    for idx, tr in enumerate(traces):
        m = _window_mask(tr.t_ee_s, t_window)
        col = PALETTE[idx % len(PALETTE)]
        pr = tr.p_real_m[m]
        pd_tr = tr.p_des_m[m]
        if not shared_ref:
            ax_3d.plot(pd_tr[:, 0], pd_tr[:, 1], pd_tr[:, 2], color=col, lw=1.1, ls="--", alpha=0.45,
                       label=f"Deseada ({tr.label})")
        ax_3d.plot(pr[:, 0], pr[:, 1], pr[:, 2], color=col, lw=1.55, alpha=0.90,
                   label=f"Actual ({tr.label}, RMSE={tr.metrics['ee_rmse_mm']:.2f} mm)")

    ax_3d.set_title("(b) Trayectoria Espacial 3D del Efector Final", fontsize=10.2, fontweight="bold", pad=10)
    ax_3d.set_xlabel("X [m]", fontsize=8.8, labelpad=6)
    ax_3d.set_ylabel("Y [m]", fontsize=8.8, labelpad=6)
    ax_3d.set_zlabel("Z [m]", fontsize=8.8, labelpad=6)
    ax_3d.view_init(elev=24, azim=38)
    ax_3d.legend(loc="upper left", fontsize=7.6, framealpha=0.92)

    fig.subplots_adjust(left=0.06, right=0.97, top=0.91, bottom=0.07)
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_ee_and_ecdf(
    traces: List[RunTrace],
    out_path: Path,
    t_window: Optional[Tuple[float, float]] = None,
) -> None:
    """Error cartesiano 3D del efector final ||p_d(t) - p(t)|| [mm] en el tiempo + ECDF."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 4.9), gridspec_kw={"width_ratios": [1.35, 1.0]})
    win_lbl = f" (ventana {t_window[0]:.0f}–{t_window[1]:.0f} s)" if t_window else ""
    fig.suptitle(
        f"Error Cartesiano 3D del Efector Final (Brida): Evolución Temporal y Distribución Acumulada{win_lbl}",
        fontweight="bold", fontsize=12.0, y=0.98
    )

    for idx, tr in enumerate(traces):
        c = PALETTE[idx % len(PALETTE)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        m = _window_mask(tr.t_ee_s, t_window)
        ax1.plot(tr.t_ee_s[m], tr.ee_dist_mm[m], color=c, ls=ls, lw=1.35, alpha=0.90,
                 label=f"{tr.label} (RMSE={tr.metrics['ee_rmse_mm']:.2f} mm, máx={tr.metrics['ee_max_mm']:.2f} mm)")

        # ECDF sobre toda la corrida activa (percentiles exactos)
        sorted_e = np.sort(tr.ee_dist_mm)
        cdf = np.linspace(0.0, 100.0, len(sorted_e))
        ax2.plot(sorted_e, cdf, color=c, ls=ls, lw=1.9,
                 label=f"{tr.label} (P95={tr.metrics['ee_p95_mm']:.2f} mm)")

    ax1.set_title("(a) Error Euclidiano 3D $\\|\\mathbf{p}_d(t) - \\mathbf{p}(t)\\|_2$ en el Tiempo", fontweight="bold", fontsize=10.0)
    ax1.set_xlabel("Tiempo activo [s]", fontsize=9.0)
    ax1.set_ylabel("Error del Efector Final [mm]", fontsize=9.0)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8.0, framealpha=0.95)

    ax2.axhline(95.0, color="#DC2626", ls="--", lw=1.1, alpha=0.75, label="Percentil 95 %")
    ax2.set_title("(b) Distribución Acumulada Empírica (ECDF)", fontweight="bold", fontsize=10.0)
    ax2.set_xlabel("Error del Efector Final [mm]", fontsize=9.0)
    ax2.set_ylabel("Porcentaje de muestras ≤ umbral [%]", fontsize=9.0)
    ax2.set_ylim(0, 102)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right", fontsize=8.0, framealpha=0.95)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_torques_7joints(
    traces: List[RunTrace],
    out_path: Path,
    t_window: Optional[Tuple[float, float]] = None,
) -> None:
    """Superpone los pares aplicados tau_sent(t) [Nm] en J1–J7 para verificar suavidad y saturación."""
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.0))
    win_lbl = f" (ventana {t_window[0]:.0f}–{t_window[1]:.0f} s)" if t_window else ""
    fig.suptitle(
        f"Comparativa de Pares Articulares Comandados $\\tau_{{\\mathrm{{sent}}}}(t)$ sin Gravedad en J1–J7{win_lbl}",
        fontweight="bold", fontsize=12.4, y=0.985
    )
    flat_ax = axes.flatten()

    for j in range(7):
        ax = flat_ax[j]
        ax.axhline(0.0, color="#94A3B8", lw=0.8, ls="--")
        for idx, tr in enumerate(traces):
            m = _window_mask(tr.t_s, t_window)
            c = PALETTE[idx % len(PALETTE)]
            ls = LINESTYLES[idx % len(LINESTYLES)]
            ax.plot(tr.t_s[m], tr.Tau_sent[m, j], color=c, ls=ls, lw=1.2, alpha=0.86, label=tr.label)
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold")
        ax.set_ylabel("Par $\\tau$ [Nm]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        if j == 0:
            ax.legend(loc="best", fontsize=7.6, framealpha=0.92)

    ax_p = flat_ax[7]
    ax_p.axis("off")
    handles, labels = flat_ax[0].get_legend_handles_labels()
    ax_p.legend(handles, labels, loc="center", fontsize=9.5, frameon=True, title="Controladores Comparados",
                title_fontsize=10.2)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description="Evalúa y grafica superpuestas corridas físicas de benchmark (articular, efector final 3D, pares y latencia)."
    )
    parser.add_argument("--runs", nargs="+", required=True, help="Lista de pares 'Etiqueta=ruta.csv'")
    parser.add_argument("--out-dir", type=str, default="franka_fpga_ws/ml_qat/lab_benchmarks")
    parser.add_argument("--fk-stride", type=int, default=10, help="Submuestreo para FK cartesiana (10 = 100 Hz).")
    parser.add_argument("--plot-stride", type=int, default=10, help="Submuestreo para curvas temporales (10 = 100 Hz).")
    parser.add_argument("--t-window", nargs=2, type=float, default=None,
                        help="Ventana temporal opcional [t_ini t_fin] en segundos para las curvas superpuestas.")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    fk = PandaFlangeFK()
    t_win = (args.t_window[0], args.t_window[1]) if args.t_window is not None else None

    traces: List[RunTrace] = []
    for item in args.runs:
        if "=" not in item:
            raise ValueError(f"Formato inválido '{item}'. Usa 'Etiqueta=ruta.csv'.")
        label, path_str = item.split("=", 1)
        tr = evaluate_csv(label.strip(), Path(path_str.strip()), fk, fk_stride=args.fk_stride, plot_stride=args.plot_stride)
        traces.append(tr)
        r = tr.metrics
        print(
            f"  {r['label']:24s} | dur={r['duration_s']:6.1f}s | "
            f"Articular={r['joint_rmse_mrad']:6.2f} mrad (max {r['joint_max_mrad']:6.2f}) | "
            f"EE 3D={r['ee_rmse_mm']:5.2f} mm (P95 {r['ee_p95_mm']:5.2f}, max {r['ee_max_mm']:6.2f}) | "
            f"Lat={r['lat_mean_us']:5.1f}/{r['lat_p99_us']:5.1f}/{r['lat_max_us']:5.1f} us | "
            f"CRC={r['crc_ok_pct']:.2f}% | WD={r['watchdog_steps']}"
        )

    df = pd.DataFrame([t.metrics for t in traces])
    df.to_csv(out_dir / "benchmark_summary.csv", index=False)

    # Generar las 6 figuras comparativas superpuestas de alta resolución (200 DPI)
    plot_benchmark_summary(df, out_dir / "benchmark_comparison.png")
    plot_overlay_tracking_error_7joints(traces, out_dir / "overlay_tracking_error_7joints.png", t_window=t_win)
    plot_overlay_q_vs_qd_7joints(traces, out_dir / "overlay_q_vs_qd_7joints.png", t_window=t_win)
    plot_overlay_ee_and_ecdf(traces, out_dir / "overlay_ee_error_and_distribution.png", t_window=t_win)
    plot_overlay_cartesian_pos_3d(traces, out_dir / "overlay_cartesian_pos_3d.png", t_window=t_win)
    plot_overlay_torques_7joints(traces, out_dir / "overlay_torques_7joints.png", t_window=t_win)

    # Generar también gráficas independientes limpias (con su propia escala Y) por cada corrida
    ind_root = out_dir / "individual"
    for tr in traces:
        slug = re.sub(r"[^A-Za-z0-9_-]+", "_", tr.label).strip("_").lower()
        sub_dir = ind_root / slug
        sub_dir.mkdir(parents=True, exist_ok=True)
        plot_overlay_tracking_error_7joints([tr], sub_dir / "tracking_error_7joints.png", t_window=t_win)
        plot_overlay_q_vs_qd_7joints([tr], sub_dir / "q_vs_qd_7joints.png", t_window=t_win)
        plot_overlay_ee_and_ecdf([tr], sub_dir / "ee_error_and_distribution.png", t_window=t_win)
        plot_overlay_cartesian_pos_3d([tr], sub_dir / "cartesian_pos_3d.png", t_window=t_win)
        plot_overlay_torques_7joints([tr], sub_dir / "torques_7joints.png", t_window=t_win)

    md_lines = [
        "# Resumen Comparativo de Benchmarks Físicos (Franka Emika Panda, 1 kHz)",
        "",
        "| Escenario | Duración [s] | RMSE Articular [mrad] | RMSE Efector Final [mm] | P95 EE [mm] | Máx. EE [mm] | Latencia media / P99 / máx [µs] | CRC OK [%] | Watchdog |",
        "| :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |",
    ]
    for _, r in df.iterrows():
        md_lines.append(
            f"| **{r['label']}** | {r['duration_s']:.1f} | {r['joint_rmse_mrad']:.2f} | "
            f"**{r['ee_rmse_mm']:.2f}** | {r['ee_p95_mm']:.2f} | {r['ee_max_mm']:.2f} | "
            f"{r['lat_mean_us']:.1f} / {r['lat_p99_us']:.1f} / {r['lat_max_us']:.1f} | "
            f"{r['crc_ok_pct']:.2f} | {r['watchdog_steps']} |"
        )
    (out_dir / "benchmark_summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")

    print(f"\nGenerados en {out_dir}/:")
    for fn in [
        "benchmark_summary.csv",
        "benchmark_summary.md",
        "benchmark_comparison.png",
        "overlay_tracking_error_7joints.png",
        "overlay_q_vs_qd_7joints.png",
        "overlay_ee_error_and_distribution.png",
        "overlay_cartesian_pos_3d.png",
        "overlay_torques_7joints.png",
    ]:
        print(f"  - {fn}")


if __name__ == "__main__":
    main()
