"""Evaluador y generador integral de tablas y gráficas para la Etapa 6f
(Cierre de Benchmarks Físicos INT8 v3 en Franka Emika Panda + Comparativa Maestra
Tradicional OE1 vs. ANN FP32 OE2 vs. QNN INT8 v3 0-LSB + RTL DE25-Nano).

Usa únicamente Python estándar + numpy + matplotlib (cinemática directa exacta
Modified DH del Panda idéntica a `flange_site` en `panda_torque_scene.xml`).
"""

import csv
import json
import math
from pathlib import Path
import re
import shutil
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ML_DIR = Path(__file__).resolve().parent
WS_DIR = ML_DIR.parent
DATA_DIR = WS_DIR / "data" / "Data_completa"
OE12_DIR = ML_DIR / "lab_benchmarks_s999_oe1_oe2"
V3_QAT_CSV = ML_DIR / "results_real_v3_headroom" / "pareto_10_architectures.csv"
V3_RTL_CSV = WS_DIR / "fpga" / "generated_real_v3" / "rtl_verification_report.csv"
SCALER_TXT = WS_DIR / "fpga" / "generated_real_v3" / "A1" / "input_scaler.txt"
OUT_DIR = ML_DIR / "lab_benchmarks_s999_int8_v3"

ARCHS = [
    ("A1", "INT8 v3 A1 (2.6KB)", "32->32"),
    ("A2", "INT8 v3 A2 (4.8KB)", "64->32"),
    ("A3", "INT8 v3 A3 (5.8KB)", "128"),
    ("A4", "INT8 v3 A4 (11.5KB)", "256"),
    ("A9", "INT8 v3 A9 (22.3KB)", "128->128 skip"),
    ("A10", "INT8 v3 A10 (108KB)", "256->256->128"),
]

PALETTE = ["#1D4ED8", "#0F766E", "#6D28D9", "#D97706", "#DC2626", "#15803D"]
LINESTYLES = ["-", "--", "-.", ":", "-", "--"]

# Parámetros Modified DH exactos del Franka Emika Panda (idénticos a kFlange / flange_site)
PANDA_DH = [
    (0.0,     0.333,  0.0),
    (0.0,     0.0,   -math.pi / 2.0),
    (0.0,     0.316,  math.pi / 2.0),
    (0.0825,  0.0,    math.pi / 2.0),
    (-0.0825, 0.384, -math.pi / 2.0),
    (0.0,     0.0,    math.pi / 2.0),
    (0.088,   0.0,    math.pi / 2.0),
    (0.0,     0.107,  0.0),
]

IN_COLS = (
    [f"q_{j}" for j in range(1, 8)]
    + [f"dq_{j}" for j in range(1, 8)]
    + [f"e_{j}" for j in range(1, 8)]
    + [f"de_{j}" for j in range(1, 8)]
    + [f"ddq_d_{j}" for j in range(1, 8)]
)


def fk_flange_batch(Q: np.ndarray) -> np.ndarray:
    """Cinemática directa vectorizada del marco kFlange (N, 7) -> (N, 3) [m]."""
    n = Q.shape[0]
    T = np.broadcast_to(np.eye(4, dtype=np.float64), (n, 4, 4)).copy()
    for i, (a, d, al) in enumerate(PANDA_DH):
        th = Q[:, i] if i < 7 else np.zeros(n, dtype=np.float64)
        ct = np.cos(th)
        st = np.sin(th)
        ca = math.cos(al)
        sa = math.sin(al)
        M = np.zeros((n, 4, 4), dtype=np.float64)
        M[:, 0, 0] = ct
        M[:, 0, 1] = -st
        M[:, 0, 3] = a
        M[:, 1, 0] = st * ca
        M[:, 1, 1] = ct * ca
        M[:, 1, 2] = -sa
        M[:, 1, 3] = -sa * d
        M[:, 2, 0] = st * sa
        M[:, 2, 1] = ct * sa
        M[:, 2, 2] = ca
        M[:, 2, 3] = ca * d
        M[:, 3, 3] = 1.0
        T = T @ M
    return T[:, :3, 3]


def load_scaler() -> Tuple[np.ndarray, np.ndarray]:
    with open(SCALER_TXT, "r", encoding="utf-8") as f:
        mu = np.array([float(x) for x in f.readline().split()], dtype=np.float64)
        k = np.array([float(x) for x in f.readline().split()], dtype=np.float64)
    return mu, k


def evaluate_run(arch: str, label: str, csv_path: Path, mu: np.ndarray, kk: np.ndarray,
                 fk_stride: int = 10, plot_stride: int = 10) -> dict:
    with open(csv_path, "r", encoding="utf-8") as f:
        rd = csv.reader(f)
        hdr = next(rd)
        idx = {c: i for i, c in enumerate(hdr)}
        i_step = idx["step"]
        i_tt = idx["traj_type"]
        i_al = idx["alpha"]
        i_crc = idx["crc_ok"]
        i_wd = idx["watchdog_tripped"]
        i_lat = idx["latency_us"]
        iq = [idx[f"q_{j}"] for j in range(1, 8)]
        iqd = [idx[f"q_d_{j}"] for j in range(1, 8)]
        ie = [idx[f"e_{j}"] for j in range(1, 8)]
        itm = [idx[f"tau_m_{j}"] for j in range(1, 8)]
        itf = [idx[f"tau_fpga_{j}"] for j in range(1, 8)]
        its = [idx[f"tau_sent_{j}"] for j in range(1, 8)]
        iin = [idx[c] for c in IN_COLS]

        first_act_step = None
        steps_plot, Q_plot, Qd_plot, E_plot, Ts_plot = [], [], [], [], []
        steps_fk, Q_fk, Qd_fk = [], [], []
        E_all, Tm_all, Tf_all, Ts_all, lat_all = [], [], [], [], []
        crc_ok = 0
        wd_steps = 0
        sat_steps = 0
        n_act = 0

        for r in rd:
            tt = r[i_tt]
            if tt not in ("poly7", "fourier"):
                continue
            st = int(r[i_step])
            if first_act_step is None:
                first_act_step = st
            al = float(r[i_al])
            if al < 0.99:
                continue

            if n_act % fk_stride == 0:
                steps_fk.append(st)
                Q_fk.append([float(r[k]) for k in iq])
                Qd_fk.append([float(r[k]) for k in iqd])
            if n_act % plot_stride == 0:
                steps_plot.append(st)
                Q_plot.append([float(r[k]) for k in iq])
                Qd_plot.append([float(r[k]) for k in iqd])
                E_plot.append([float(r[k]) * 1e3 for k in ie])
                Ts_plot.append([float(r[k]) for k in its])

            E_all.append([float(r[k]) for k in ie])
            Tm_all.append([float(r[k]) for k in itm])
            Tf_all.append([float(r[k]) for k in itf])
            Ts_all.append([float(r[k]) for k in its])
            lat_all.append(float(r[i_lat]))

            if int(r[i_crc]) == 1:
                crc_ok += 1
            if int(r[i_wd]) > 0:
                wd_steps += 1

            # Verificar saturación exacta en los 35 canales
            x = np.fromiter((float(r[k]) for k in iin), dtype=np.float64, count=35)
            qi = np.round((x - mu) * kk)
            if np.any(np.abs(qi) >= 127.0):
                sat_steps += 1
            n_act += 1

    E = np.asarray(E_all, dtype=np.float64)
    Tm = np.asarray(Tm_all, dtype=np.float64)
    Tf = np.asarray(Tf_all, dtype=np.float64)
    Ts = np.asarray(Ts_all, dtype=np.float64)
    lat = np.asarray(lat_all, dtype=np.float64)

    Q_fka = np.asarray(Q_fk, dtype=np.float64)
    Qd_fka = np.asarray(Qd_fk, dtype=np.float64)
    p_real = fk_flange_batch(Q_fka)
    p_des = fk_flange_batch(Qd_fka)
    ee_mm = np.linalg.norm(p_real - p_des, axis=1) * 1e3

    j_rms = np.sqrt(np.mean(E ** 2, axis=0)) * 1e3
    j_max = np.max(np.abs(E), axis=0) * 1e3
    tdiff = Tf - Tm
    td_rms = np.sqrt(np.mean(tdiff ** 2, axis=0))
    td_max = np.max(np.abs(tdiff), axis=0)

    # Leer JSONs de cliente y servidor
    st_json_path = DATA_DIR / f"bench_int8_cpu_{arch}_s999_v3.csv.stats.json"
    srv_candidates = sorted(DATA_DIR.glob(f"nn_server_int8_{arch}_*.stats.json"))
    cli_st = json.loads(st_json_path.read_text(encoding="utf-8")) if st_json_path.exists() else {}
    srv_st = json.loads(srv_candidates[-1].read_text(encoding="utf-8")) if srv_candidates else {}

    metrics = {
        "arch": arch,
        "label": label,
        "csv": csv_path.name,
        "samples": int(n_act),
        "duration_s": round(n_act / 1000.0, 2),
        "joint_rmse_mrad": round(float(np.sqrt(np.mean(E ** 2)) * 1e3), 3),
        "joint_max_mrad": round(float(np.max(np.abs(E)) * 1e3), 2),
        "ee_rmse_mm": round(float(np.sqrt(np.mean(ee_mm ** 2))), 3),
        "ee_p95_mm": round(float(np.percentile(ee_mm, 95)), 2),
        "ee_max_mm": round(float(np.max(ee_mm)), 2),
        "tau_nn_vs_master_rmse_nm": round(float(np.sqrt(np.mean(tdiff ** 2))), 4),
        "max_abs_tau_sent_nm": round(float(np.max(np.abs(Ts))), 3),
        "lat_mean_us": round(float(np.mean(lat)), 2),
        "lat_p99_us": round(float(np.percentile(lat, 99)), 2),
        "lat_max_us": round(float(np.max(lat)), 2),
        "crc_ok_pct": round(100.0 * crc_ok / n_act, 3),
        "watchdog_steps": int(wd_steps),
        "saturated_steps": int(sat_steps),
        "srv_avg_inf_us": round(float(srv_st.get("avg_inf_us", 0.0)), 2),
        "srv_max_inf_us": round(float(srv_st.get("max_inf_us", 0.0)), 2),
        "srv_cpu_pct": round(float(srv_st.get("cpu_usage_pct", 0.0)), 2),
        "srv_max_rss_kb": int(srv_st.get("max_rss_kb", 0)),
        "client_cpu_pct": round(float(cli_st.get("cpu_usage_pct", 0.0)), 2),
        "client_max_rss_kb": int(cli_st.get("max_rss_kb", 0)),
        "rapl_avg_w": round(float(cli_st.get("rapl_avg_w", 0.0)), 2),
    }
    for j in range(7):
        metrics[f"j{j+1}_rmse_mrad"] = round(float(j_rms[j]), 2)
        metrics[f"j{j+1}_max_mrad"] = round(float(j_max[j]), 2)
        metrics[f"j{j+1}_tau_diff_rmse_nm"] = round(float(td_rms[j]), 4)
        metrics[f"j{j+1}_tau_diff_max_nm"] = round(float(td_max[j]), 3)

    t_s = (np.asarray(steps_plot, dtype=np.float64) - float(first_act_step)) / 1000.0
    t_ee_s = (np.asarray(steps_fk, dtype=np.float64) - float(first_act_step)) / 1000.0
    return {
        "arch": arch,
        "label": label,
        "metrics": metrics,
        "t_s": t_s,
        "Q": np.asarray(Q_plot, dtype=np.float64),
        "Qd": np.asarray(Qd_plot, dtype=np.float64),
        "E_mrad": np.asarray(E_plot, dtype=np.float64),
        "Tau_sent": np.asarray(Ts_plot, dtype=np.float64),
        "t_ee_s": t_ee_s,
        "p_real_m": p_real,
        "p_des_m": p_des,
        "ee_dist_mm": ee_mm,
    }


def plot_benchmark_summary(traces: List[dict], out_path: Path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(14.2, 4.7))
    fig.suptitle(
        "Benchmarks Físicos INT8 v3 (0 LSB, Franka Emika Panda a 1 kHz, --seed 999): Precisión y Latencia",
        fontweight="bold", fontsize=11.6
    )
    x = np.arange(len(traces))
    labels = [t["label"] for t in traces]
    bar_c = [PALETTE[i % len(PALETTE)] for i in range(len(traces))]

    j_vals = [t["metrics"]["joint_rmse_mrad"] for t in traces]
    axes[0].bar(x, j_vals, color=bar_c, edgecolor="#0F172A", width=0.56)
    axes[0].axhline(12.414, color="#0F172A", ls="--", lw=1.3, label="Tradicional OE1 (12.41)")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, rotation=16, ha="right", fontsize=8.3)
    axes[0].set_ylabel("RMSE Articular Global [mrad]")
    axes[0].set_title("(a) Precisión Articular (7 GDL)")
    axes[0].set_ylim(0, max(j_vals) * 1.18)
    axes[0].grid(True, axis="y", alpha=0.3)
    axes[0].legend(fontsize=7.8, loc="lower right")
    for xi, v in zip(x, j_vals):
        axes[0].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.3, fontweight="bold")

    ee_vals = [t["metrics"]["ee_rmse_mm"] for t in traces]
    axes[1].bar(x, ee_vals, color=bar_c, edgecolor="#0F172A", width=0.56)
    axes[1].axhline(7.133, color="#0F172A", ls="--", lw=1.3, label="Tradicional OE1 (7.13 mm)")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, rotation=16, ha="right", fontsize=8.3)
    axes[1].set_ylabel("RMSE Efector Final 3D [mm]")
    axes[1].set_title("(b) Precisión Cartesiana 3D (Brida)")
    axes[1].set_ylim(0, max(ee_vals) * 1.18)
    axes[1].grid(True, axis="y", alpha=0.3)
    axes[1].legend(fontsize=7.8, loc="lower right")
    for xi, v in zip(x, ee_vals):
        axes[1].text(xi, v * 1.02, f"{v:.2f}", ha="center", va="bottom", fontsize=8.3, fontweight="bold")

    w = 0.34
    lm = [t["metrics"]["lat_mean_us"] for t in traces]
    lp = [t["metrics"]["lat_p99_us"] for t in traces]
    axes[2].bar(x - w / 2, lm, width=w, color="#2563EB", label="Media [µs]")
    axes[2].bar(x + w / 2, lp, width=w, color="#D97706", label="P99 [µs]")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(labels, rotation=16, ha="right", fontsize=8.3)
    axes[2].set_ylabel("Latencia del Callback 1 kHz [µs]")
    axes[2].set_title("(c) Latencia Medida (Cliente + UDP + INT8)")
    axes[2].grid(True, axis="y", alpha=0.3)
    axes[2].legend(fontsize=8.2)

    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_tracking_error_7joints(traces: List[dict], out_path: Path) -> None:
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.2))
    fig.suptitle(
        "Error de Seguimiento Articular $e_j(t) = q_{d,j}(t) - q_j(t)$ en las 7 Articulaciones (INT8 v3, 0 LSB)",
        fontweight="bold", fontsize=12.4, y=0.985
    )
    flat_ax = axes.flatten()
    for j in range(7):
        ax = flat_ax[j]
        ax.axhline(0.0, color="#94A3B8", lw=0.9, ls="--", zorder=1)
        for idx, tr in enumerate(traces):
            c = PALETTE[idx % len(PALETTE)]
            ls = LINESTYLES[idx % len(LINESTYLES)]
            rms_j = tr["metrics"][f"j{j+1}_rmse_mrad"]
            ax.plot(tr["t_s"], tr["E_mrad"][:, j], color=c, ls=ls, lw=1.2, alpha=0.88,
                    label=f"{tr['label']} (RMS={rms_j:.2f} mrad)")
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold", color="#0F172A")
        ax.set_ylabel("Error $e$ [mrad]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        ax.legend(loc="upper right", fontsize=7.0, framealpha=0.92)

    ax_g = flat_ax[7]
    for idx, tr in enumerate(traces):
        c = PALETTE[idx % len(PALETTE)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        rms_inst = np.sqrt(np.mean(tr["E_mrad"] ** 2, axis=1))
        ax_g.plot(tr["t_s"], rms_inst, color=c, ls=ls, lw=1.3, alpha=0.90,
                  label=f"{tr['label']} (Global={tr['metrics']['joint_rmse_mrad']:.2f} mrad)")
    ax_g.set_title("Error RMS Instantáneo Global (7 GDL)", fontsize=9.8, fontweight="bold", color="#0F172A")
    ax_g.set_ylabel("RMS$(e_1..e_7)$ [mrad]", fontsize=8.4)
    ax_g.set_xlabel("Tiempo activo [s]", fontsize=8.2)
    ax_g.grid(True, alpha=0.28)
    ax_g.legend(loc="upper right", fontsize=7.2, framealpha=0.92)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_q_vs_qd_7joints(traces: List[dict], out_path: Path) -> None:
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.2))
    fig.suptitle(
        "Seguimiento de Trayectoria Articular: Posición Deseada $q_d(t)$ vs. Actual $q(t)$ (INT8 v3, 0 LSB)",
        fontweight="bold", fontsize=12.4, y=0.985
    )
    flat_ax = axes.flatten()
    for j in range(7):
        ax = flat_ax[j]
        ax.plot(traces[0]["t_s"], traces[0]["Qd"][:, j], color="#0F172A", lw=2.0, ls="--",
                label="Deseada $q_d(t)$", zorder=2)
        for idx, tr in enumerate(traces):
            c = PALETTE[idx % len(PALETTE)]
            ax.plot(tr["t_s"], tr["Q"][:, j], color=c, lw=1.4, alpha=0.90,
                    label=f"Actual ({tr['label']})", zorder=3 + idx)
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
                  frameon=True, title="Curvas Superpuestas", title_fontsize=9.2, bbox_to_anchor=(0.5, 1.0))
    lines = ["Resumen RMSE por corrida (ventana completa):"]
    for tr in traces:
        m = tr["metrics"]
        lines.append(
            f"• {tr['label']}: Articular = {m['joint_rmse_mrad']:.2f} mrad | "
            f"EE = {m['ee_rmse_mm']:.2f} mm (P95 = {m['ee_p95_mm']:.2f} mm)"
        )
    ax_leg.text(0.5, 0.48 if ncol == 2 else 0.34, "\n".join(lines), ha="center", va="top",
                fontsize=7.6 if len(traces) > 5 else 8.4, color="#334155", linespacing=1.28,
                bbox=dict(boxstyle="round,pad=0.40", fc="#F8FAFC", ec="#CBD5E1"))

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_cartesian_pos_3d(traces: List[dict], out_path: Path) -> None:
    fig = plt.figure(figsize=(15.0, 8.2))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.15, 1.05], wspace=0.22, hspace=0.34)
    fig.suptitle(
        "Seguimiento Cartesiano del Efector Final (Brida): Deseada vs. Actual en X, Y, Z y 3D (INT8 v3)",
        fontweight="bold", fontsize=12.2, y=0.975
    )
    coord_names = ["X [m]", "Y [m]", "Z [m]"]
    ax_xyz = [fig.add_subplot(gs[i, 0]) for i in range(3)]
    ax_3d = fig.add_subplot(gs[:, 1], projection="3d")

    for c_idx in range(3):
        ax = ax_xyz[c_idx]
        ax.plot(traces[0]["t_ee_s"], traces[0]["p_des_m"][:, c_idx], color="#0F172A", lw=2.0, ls="--",
                label="Deseada $\\mathbf{p}_d(t)$", zorder=2)
        for idx, tr in enumerate(traces):
            col = PALETTE[idx % len(PALETTE)]
            ax.plot(tr["t_ee_s"], tr["p_real_m"][:, c_idx], color=col, lw=1.4, alpha=0.90,
                    label=f"Actual ({tr['label']})", zorder=3 + idx)
        ax.set_ylabel(coord_names[c_idx], fontsize=9.0, fontweight="bold")
        ax.grid(True, alpha=0.28)
        if c_idx == 0:
            ax.set_title("(a) Evolución Temporal de Coordenadas Cartesianas (Brida)", fontsize=10.2, fontweight="bold")
            ax.legend(loc="best", fontsize=7.3, framealpha=0.92, ncol=2)
        if c_idx == 2:
            ax.set_xlabel("Tiempo activo [s]", fontsize=9.0)

    pd0 = traces[0]["p_des_m"]
    ax_3d.plot(pd0[:, 0], pd0[:, 1], pd0[:, 2], color="#0F172A", lw=2.1, ls="--",
               label="Trayectoria deseada $\\mathbf{p}_d$", zorder=2)
    for idx, tr in enumerate(traces):
        col = PALETTE[idx % len(PALETTE)]
        pr = tr["p_real_m"]
        ax_3d.plot(pr[:, 0], pr[:, 1], pr[:, 2], color=col, lw=1.5, alpha=0.90,
                   label=f"Actual ({tr['label']}, RMSE={tr['metrics']['ee_rmse_mm']:.2f} mm)")

    ax_3d.set_title("(b) Trayectoria Espacial 3D del Efector Final", fontsize=10.2, fontweight="bold", pad=10)
    ax_3d.set_xlabel("X [m]", fontsize=8.8, labelpad=6)
    ax_3d.set_ylabel("Y [m]", fontsize=8.8, labelpad=6)
    ax_3d.set_zlabel("Z [m]", fontsize=8.8, labelpad=6)
    ax_3d.view_init(elev=24, azim=38)
    ax_3d.legend(loc="upper left", fontsize=7.5, framealpha=0.92)

    fig.subplots_adjust(left=0.06, right=0.97, top=0.91, bottom=0.07)
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_ee_and_ecdf(traces: List[dict], out_path: Path) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 4.9), gridspec_kw={"width_ratios": [1.35, 1.0]})
    fig.suptitle(
        "Error Cartesiano 3D del Efector Final (Brida): Evolución Temporal y ECDF (INT8 v3, 0 LSB)",
        fontweight="bold", fontsize=12.0, y=0.98
    )
    for idx, tr in enumerate(traces):
        c = PALETTE[idx % len(PALETTE)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        ax1.plot(tr["t_ee_s"], tr["ee_dist_mm"], color=c, ls=ls, lw=1.3, alpha=0.90,
                 label=f"{tr['label']} (RMSE={tr['metrics']['ee_rmse_mm']:.2f} mm, máx={tr['metrics']['ee_max_mm']:.2f} mm)")
        sorted_e = np.sort(tr["ee_dist_mm"])
        cdf = np.linspace(0.0, 100.0, len(sorted_e))
        ax2.plot(sorted_e, cdf, color=c, ls=ls, lw=1.85,
                 label=f"{tr['label']} (P95={tr['metrics']['ee_p95_mm']:.2f} mm)")

    ax1.set_title("(a) Error Euclidiano 3D $\\|\\mathbf{p}_d(t) - \\mathbf{p}(t)\\|_2$ en el Tiempo", fontweight="bold", fontsize=10.0)
    ax1.set_xlabel("Tiempo activo [s]", fontsize=9.0)
    ax1.set_ylabel("Error del Efector Final [mm]", fontsize=9.0)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", fontsize=7.8, framealpha=0.95)

    ax2.axhline(95.0, color="#DC2626", ls="--", lw=1.1, alpha=0.75, label="Percentil 95 %")
    ax2.set_title("(b) Distribución Acumulada Empírica (ECDF)", fontweight="bold", fontsize=10.0)
    ax2.set_xlabel("Error del Efector Final [mm]", fontsize=9.0)
    ax2.set_ylabel("Porcentaje de muestras ≤ umbral [%]", fontsize=9.0)
    ax2.set_ylim(0, 102)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower right", fontsize=7.8, framealpha=0.95)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_torques_7joints(traces: List[dict], out_path: Path) -> None:
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.0))
    fig.suptitle(
        "Comparativa de Pares Articulares Comandados $\\tau_{\\mathrm{sent}}(t)$ sin Gravedad en J1–J7 (INT8 v3)",
        fontweight="bold", fontsize=12.4, y=0.985
    )
    flat_ax = axes.flatten()
    for j in range(7):
        ax = flat_ax[j]
        ax.axhline(0.0, color="#94A3B8", lw=0.8, ls="--")
        for idx, tr in enumerate(traces):
            c = PALETTE[idx % len(PALETTE)]
            ls = LINESTYLES[idx % len(LINESTYLES)]
            ax.plot(tr["t_s"], tr["Tau_sent"][:, j], color=c, ls=ls, lw=1.2, alpha=0.86, label=tr["label"])
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold")
        ax.set_ylabel("Par $\\tau$ [Nm]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        if j == 0:
            ax.legend(loc="best", fontsize=7.4, framealpha=0.92)

    ax_p = flat_ax[7]
    ax_p.axis("off")
    handles, labels = flat_ax[0].get_legend_handles_labels()
    ax_p.legend(handles, labels, loc="center", fontsize=9.2, frameon=True,
                title="Controladores INT8 v3 (0 LSB)", title_fontsize=10.0)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_master_3way(master_rows: List[dict], trad: dict, out_path: Path) -> None:
    """Figura maestra 2x2: Tradicional (OE1) vs ANN FP32 (OE2) vs QNN INT8 v3 (0 LSB) + RTL."""
    fig, axes = plt.subplots(2, 2, figsize=(14.8, 9.6))
    fig.suptitle(
        "Evaluación Experimental Consolidada en Franka Emika Panda (1 kHz, --seed 999): Tradicional vs. FP32 vs. INT8 v3 (0 LSB)",
        fontweight="bold", fontsize=12.6, y=0.98
    )

    arch_ids = [r["arch_id"] for r in master_rows]
    x = np.arange(len(arch_ids))
    w = 0.36

    # (a) RMSE Articular Global [mrad]
    ax = axes[0, 0]
    fp32_j = [r["fp32_joint_rmse_mrad"] for r in master_rows]
    int8_j = [r["int8v3_joint_rmse_mrad"] for r in master_rows]
    ax.bar(x - w / 2, fp32_j, width=w, color="#64748B", edgecolor="#0F172A", label="ANN FP32 (OE2)")
    ax.bar(x + w / 2, int8_j, width=w, color="#1D4ED8", edgecolor="#0F172A", label="QNN INT8 v3 (0 LSB)")
    ax.axhline(trad["joint_rmse_mrad"], color="#DC2626", ls="--", lw=1.6,
               label=f"Tradicional OE1 ({trad['joint_rmse_mrad']:.2f} mrad)")
    for xi, vf, vi in zip(x, fp32_j, int8_j):
        ax.text(xi - w / 2, vf + 0.12, f"{vf:.2f}", ha="center", va="bottom", fontsize=7.6, color="#334155")
        ax.text(xi + w / 2, vi + 0.12, f"{vi:.2f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#1E3A8A")
    ax.set_xticks(x)
    ax.set_xticklabels(arch_ids, fontsize=9.2, fontweight="bold")
    ax.set_ylabel("RMSE Articular Global [mrad]")
    ax.set_ylim(10.5, 15.0)
    ax.set_title("(a) Precisión Articular Física (INT8 v3 supera a FP32 en 5/6 redes)", fontweight="bold", fontsize=10.2)
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend(fontsize=8.0, loc="upper left")

    # (b) RMSE Efector Final 3D [mm]
    ax = axes[0, 1]
    fp32_ee = [r["fp32_ee_rmse_mm"] for r in master_rows]
    int8_ee = [r["int8v3_ee_rmse_mm"] for r in master_rows]
    ax.bar(x - w / 2, fp32_ee, width=w, color="#64748B", edgecolor="#0F172A", label="ANN FP32 (OE2)")
    ax.bar(x + w / 2, int8_ee, width=w, color="#0F766E", edgecolor="#0F172A", label="QNN INT8 v3 (0 LSB)")
    ax.axhline(trad["ee_rmse_mm"], color="#DC2626", ls="--", lw=1.6,
               label=f"Tradicional OE1 ({trad['ee_rmse_mm']:.2f} mm)")
    for xi, vf, vi in zip(x, fp32_ee, int8_ee):
        ax.text(xi - w / 2, vf + 0.05, f"{vf:.2f}", ha="center", va="bottom", fontsize=7.6, color="#334155")
        ax.text(xi + w / 2, vi + 0.05, f"{vi:.2f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#115E59")
    ax.set_xticks(x)
    ax.set_xticklabels(arch_ids, fontsize=9.2, fontweight="bold")
    ax.set_ylabel("RMSE Cartesiano 3D Brida [mm]")
    ax.set_ylim(6.4, 8.1)
    ax.set_title("(b) Precisión Cartesiana 3D del Efector Final (A9 = 7.26 mm, +0.13 mm vs OE1)", fontweight="bold", fontsize=10.2)
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend(fontsize=8.0, loc="upper left")

    # (c) Error en Muñeca J7 [mrad] — Impacto directo de la holgura 2.5x v3
    ax = axes[1, 0]
    fp32_j7 = [r["fp32_j7_rmse_mrad"] for r in master_rows]
    int8_j7 = [r["int8v3_j7_rmse_mrad"] for r in master_rows]
    ax.bar(x - w / 2, fp32_j7, width=w, color="#94A3B8", edgecolor="#0F172A", label="ANN FP32 (OE2)")
    ax.bar(x + w / 2, int8_j7, width=w, color="#6D28D9", edgecolor="#0F172A", label="QNN INT8 v3 (holgura 2.5×, 0% sat.)")
    ax.axhline(trad["j7_rmse_mrad"], color="#DC2626", ls="--", lw=1.6,
               label=f"Tradicional OE1 ({trad['j7_rmse_mrad']:.2f} mrad)")
    for xi, vf, vi in zip(x, fp32_j7, int8_j7):
        ax.text(xi - w / 2, vf + 0.25, f"{vf:.1f}", ha="center", va="bottom", fontsize=7.6, color="#334155")
        ax.text(xi + w / 2, vi + 0.25, f"{vi:.1f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#4C1D95")
    ax.set_xticks(x)
    ax.set_xticklabels(arch_ids, fontsize=9.2, fontweight="bold")
    ax.set_ylabel("RMSE Articulación J7 [mrad]")
    ax.set_ylim(20.0, 31.0)
    ax.set_title("(c) Seguimiento en Muñeca Crítica J7 (Resolución Total del Problema v2)", fontweight="bold", fontsize=10.2)
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend(fontsize=8.0, loc="upper left")

    # (d) Frontera de Pareto Física: Memoria BRAM [KB] vs RMSE Articular [mrad] (tamaño ~ Latencia RTL)
    ax = axes[1, 1]
    bram = [r["int8_bram_kb"] for r in master_rows]
    rtl_us = [r["rtl_us_100mhz"] for r in master_rows]
    sizes = [120 + u * 6.5 for u in rtl_us]
    sc = ax.scatter(bram, int8_j, s=sizes, c=rtl_us, cmap="viridis_r", edgecolors="#0F172A", lw=1.4, zorder=4)
    # Trazar frontera de Pareto física (A1 -> A2 -> A4)
    pareto_pts = sorted([(r["int8_bram_kb"], r["int8v3_joint_rmse_mrad"], r["arch_id"])
                         for r in master_rows if r["arch_id"] in ("A1", "A2", "A4")])
    ax.plot([p[0] for p in pareto_pts], [p[1] for p in pareto_pts], color="#DC2626", ls="--", lw=1.6,
            label="Frontera Pareto Física (A1 → A2 → A4)", zorder=3)
    ax.axhline(trad["joint_rmse_mrad"], color="#0F172A", ls=":", lw=1.3, label="Tradicional OE1 (12.41 mrad)")
    offsets = {"A1": (0.80, 0.08), "A2": (0.56, -0.16), "A3": (1.16, 0.06),
               "A4": (1.16, -0.14), "A9": (1.18, -0.02), "A10": (0.46, -0.15)}
    for r in master_rows:
        aid = r["arch_id"]
        fx, dy = offsets[aid]
        ax.annotate(
            f"{aid} ({r['int8_bram_kb']:.1f} KB, {r['rtl_us_100mhz']:.1f} µs)",
            xy=(r["int8_bram_kb"], r["int8v3_joint_rmse_mrad"]),
            xytext=(r["int8_bram_kb"] * fx, r["int8v3_joint_rmse_mrad"] + dy),
            fontsize=7.6, fontweight="bold", color="#0F172A",
            arrowprops=dict(arrowstyle="-", color="#64748B", lw=0.7) if aid in ("A2", "A10") else None
        )
    ax.set_xscale("log")
    ax.set_xlim(1.8, 210)
    ax.set_ylim(12.25, 13.55)
    ax.set_xlabel("Memoria BRAM INT8 en FPGA [KB] (escala log)")
    ax.set_ylabel("RMSE Articular Físico INT8 v3 [mrad]")
    ax.set_title("(d) Frontera de Pareto Física (BRAM vs. Precisión Real y Latencia RTL)", fontweight="bold", fontsize=10.2)
    ax.grid(True, which="both", alpha=0.28)
    ax.legend(fontsize=7.9, loc="lower right")
    cbar = fig.colorbar(sc, ax=ax, pad=0.02)
    cbar.set_label("Latencia RTL @ 100 MHz [µs]", fontsize=8.4)

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_joints_and_efficiency(master_rows: List[dict], trad: dict, out_path: Path) -> None:
    """Figura complementaria 1x3: (a) Perfil J1-J7, (b) Energía RAPL & FLOPs, (c) Determinismo CPU vs RTL."""
    fig, axes = plt.subplots(1, 3, figsize=(15.6, 5.0))
    fig.suptitle(
        "Análisis Detallado por Articulación, Eficiencia Computacional (FLOPs/RAPL) y Determinismo Temporal (CPU vs. FPGA)",
        fontweight="bold", fontsize=12.0, y=0.98
    )

    # (a) Perfil J1..J7 comparando Tradicional vs FP32 A4 vs INT8 v3 A1/A4/A9
    ax = axes[0]
    joints = [f"J{j}" for j in range(1, 8)]
    xj = np.arange(7)
    by_id = {r["arch_id"]: r for r in master_rows}
    series = [
        ("Tradicional OE1", [trad[f"j{j}_rmse_mrad"] for j in range(1, 8)], "#0F172A", "--", "o"),
        ("FP32 A4 (43.3 KB)", [by_id["A4"][f"fp32_j{j}_rmse_mrad"] for j in range(1, 8)], "#94A3B8", ":", "s"),
        ("INT8 v3 A1 (2.6 KB)", [by_id["A1"][f"int8v3_j{j}_rmse_mrad"] for j in range(1, 8)], "#2563EB", "-", "^"),
        ("INT8 v3 A4 (11.5 KB)", [by_id["A4"][f"int8v3_j{j}_rmse_mrad"] for j in range(1, 8)], "#0F766E", "-", "D"),
        ("INT8 v3 A9 (22.3 KB)", [by_id["A9"][f"int8v3_j{j}_rmse_mrad"] for j in range(1, 8)], "#6D28D9", "-", "v"),
    ]
    for name, vals, col, ls, mk in series:
        ax.plot(xj, vals, color=col, ls=ls, marker=mk, lw=1.7, ms=5.5, label=name)
    ax.set_xticks(xj)
    ax.set_xticklabels(joints, fontweight="bold")
    ax.set_ylabel("RMSE Articular [mrad]")
    ax.set_title("(a) Perfil de Error por Articulación (J1–J7)", fontweight="bold", fontsize=10.0)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=7.6, loc="upper left")

    # (b) Reducción de Energía RAPL [µJ/inf] FP32 vs INT8 + % reducción de FLOPs
    ax = axes[1]
    arch_ids = [r["arch_id"] for r in master_rows]
    x = np.arange(len(arch_ids))
    w = 0.36
    e_fp32 = [r["rapl_fp32_uj_inf"] for r in master_rows]
    e_int8 = [r["rapl_int8_uj_inf"] for r in master_rows]
    ax.bar(x - w / 2, e_fp32, width=w, color="#DC2626", alpha=0.82, edgecolor="#0F172A", label="ANN FP32 [µJ/inf]")
    ax.bar(x + w / 2, e_int8, width=w, color="#15803D", alpha=0.88, edgecolor="#0F172A", label="QNN INT8 [µJ/inf]")
    ax.set_yscale("log")
    ax.set_ylim(5, 4500)
    for xi, ef, ei, r in zip(x, e_fp32, e_int8, master_rows):
        red = (1.0 - ei / ef) * 100.0
        ax.text(xi, max(ef, ei) * 1.18, f"-{red:.1f}% E\n-{r['flops_red_total_pct']:.2f}% FLOPs",
                ha="center", va="bottom", fontsize=6.7, fontweight="bold", color="#0F172A")
    ax.set_xticks(x)
    ax.set_xticklabels(arch_ids, fontweight="bold")
    ax.set_ylabel("Energía Dinámica RAPL por Inferencia [µJ] (log)")
    ax.set_title("(b) Ahorro Energético Real (RAPL) y Reducción FLOPs", fontweight="bold", fontsize=10.0)
    ax.grid(True, which="both", axis="y", alpha=0.28)
    ax.legend(fontsize=7.8, loc="upper left")

    # (c) Latencia y Determinismo: CPU FP32 máx vs CPU INT8 máx vs FPGA RTL 100 MHz (determinista 0 jitter)
    ax = axes[2]
    lat_fp32_p99 = [r["fp32_lat_p99_us"] for r in master_rows]
    lat_int8_m = [r["int8v3_lat_mean_us"] for r in master_rows]
    lat_rtl_100 = [r["rtl_us_100mhz"] for r in master_rows]
    w3 = 0.26
    ax.bar(x - w3, lat_fp32_p99, width=w3, color="#64748B", edgecolor="#0F172A", label="PC CPU FP32 (P99 UDP)")
    ax.bar(x,      lat_int8_m,   width=w3, color="#2563EB", edgecolor="#0F172A", label="PC CPU INT8 v3 (Media UDP)")
    ax.bar(x + w3, lat_rtl_100,  width=w3, color="#D97706", edgecolor="#0F172A", label="FPGA RTL DE25 @ 100 MHz (Exacto)")
    ax.axhline(1000.0, color="#DC2626", ls="--", lw=1.2, label="Presupuesto RT 1 kHz (1,000 µs)")
    ax.set_yscale("log")
    ax.set_ylim(1, 2000)
    ax.set_xticks(x)
    ax.set_xticklabels(arch_ids, fontweight="bold")
    ax.set_ylabel("Latencia [µs] (escala log)")
    ax.set_title("(c) Latencia Medida en CPU vs. RTL Determinista (0 Jitter)", fontweight="bold", fontsize=10.0)
    ax.grid(True, which="both", axis="y", alpha=0.28)
    ax.legend(fontsize=7.4, loc="upper left")

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stats_out = OUT_DIR / "lab_stats"
    stats_out.mkdir(parents=True, exist_ok=True)

    # 1. Archivar todos los JSONs ligeros y nn_server_runs.csv de Data_completa
    for p in sorted(DATA_DIR.glob("*.stats.json")):
        shutil.copy2(p, stats_out / p.name)
    if (DATA_DIR / "nn_server_runs.csv").exists():
        shutil.copy2(DATA_DIR / "nn_server_runs.csv", stats_out / "nn_server_runs.csv")

    mu, kk = load_scaler()
    traces = []
    print("=== EVALUANDO 6 CORRIDAS FÍSICAS LIMPIAS INT8 v3 (--seed 999) ===")
    for arch, label, _ in ARCHS:
        csv_p = DATA_DIR / f"bench_int8_cpu_{arch}_s999_v3.csv"
        tr = evaluate_run(arch, label, csv_p, mu, kk)
        traces.append(tr)
        m = tr["metrics"]
        print(
            f"  {label:20s} | dur={m['duration_s']:6.2f}s | Art={m['joint_rmse_mrad']:5.2f} mrad "
            f"(max {m['joint_max_mrad']:5.2f}) | EE={m['ee_rmse_mm']:4.2f} mm (P95 {m['ee_p95_mm']:5.2f}) | "
            f"Lat={m['lat_mean_us']:4.1f}/{m['lat_p99_us']:5.1f}/{m['lat_max_us']:5.1f} us | "
            f"CRC={m['crc_ok_pct']:.3f}% | WD={m['watchdog_steps']} | Sat={m['saturated_steps']}"
        )

    # 2. Guardar benchmark_summary.csv y benchmark_summary.md (mismo esquema + extras)
    fieldnames = list(traces[0]["metrics"].keys())
    with open(OUT_DIR / "benchmark_summary.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=fieldnames)
        wr.writeheader()
        for tr in traces:
            wr.writerow(tr["metrics"])

    md_lines = [
        "# Resumen Comparativo de Benchmarks Físicos INT8 v3 (0 LSB, Franka Emika Panda a 1 kHz)",
        "",
        "| Escenario | Duración [s] | RMSE Articular [mrad] | Máx. Articular [mrad] | RMSE EE 3D [mm] | P95 EE [mm] | Máx. EE [mm] | `τ_nn vs τ_m` [Nm] | Latencia m / P99 / máx [µs] | CRC OK [%] | WD | Sat. 35 ch |",
        "| :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |",
    ]
    for tr in traces:
        m = tr["metrics"]
        md_lines.append(
            f"| **{m['label']}** | {m['duration_s']:.2f} | **{m['joint_rmse_mrad']:.2f}** | {m['joint_max_mrad']:.2f} | "
            f"**{m['ee_rmse_mm']:.2f}** | {m['ee_p95_mm']:.2f} | {m['ee_max_mm']:.2f} | {m['tau_nn_vs_master_rmse_nm']:.4f} | "
            f"{m['lat_mean_us']:.1f} / {m['lat_p99_us']:.1f} / {m['lat_max_us']:.1f} | "
            f"{m['crc_ok_pct']:.3f} | {m['watchdog_steps']} | {m['saturated_steps']} |"
        )
    (OUT_DIR / "benchmark_summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")

    # 3. Generar las 6 figuras superpuestas INT8 v3
    plot_benchmark_summary(traces, OUT_DIR / "benchmark_comparison.png")
    plot_overlay_tracking_error_7joints(traces, OUT_DIR / "overlay_tracking_error_7joints.png")
    plot_overlay_q_vs_qd_7joints(traces, OUT_DIR / "overlay_q_vs_qd_7joints.png")
    plot_overlay_ee_and_ecdf(traces, OUT_DIR / "overlay_ee_error_and_distribution.png")
    plot_overlay_cartesian_pos_3d(traces, OUT_DIR / "overlay_cartesian_pos_3d.png")
    plot_overlay_torques_7joints(traces, OUT_DIR / "overlay_torques_7joints.png")

    # 4. Generar carpetas individuales con sus 5 figuras + métricas JSON propias
    ind_root = OUT_DIR / "individual"
    for tr in traces:
        slug = re.sub(r"[^A-Za-z0-9_-]+", "_", tr["label"]).strip("_").lower()
        sub = ind_root / slug
        sub.mkdir(parents=True, exist_ok=True)
        (sub / "metrics.json").write_text(json.dumps(tr["metrics"], indent=2), encoding="utf-8")
        plot_overlay_tracking_error_7joints([tr], sub / "tracking_error_7joints.png")
        plot_overlay_q_vs_qd_7joints([tr], sub / "q_vs_qd_7joints.png")
        plot_overlay_ee_and_ecdf([tr], sub / "ee_error_and_distribution.png")
        plot_overlay_cartesian_pos_3d([tr], sub / "cartesian_pos_3d.png")
        plot_overlay_torques_7joints([tr], sub / "torques_7joints.png")

    # 5. Construir tabla maestra consolidada OE1 vs OE2 (FP32) vs INT8 v3 (0 LSB) vs RTL DE25-Nano
    oe12_by_arch: Dict[str, dict] = {}
    trad: dict = {}
    with open(OE12_DIR / "benchmark_summary.csv", "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["label"].startswith("Tradicional"):
                trad = {k: (float(v) if k not in ("label", "csv") and v != "" else v) for k, v in r.items()}
            else:
                m_a = re.search(r"FP32\s+(A\d+)", r["label"])
                if m_a:
                    oe12_by_arch[m_a.group(1)] = {
                        k: (float(v) if k not in ("label", "csv") and v != "" else v) for k, v in r.items()
                    }

    micro_by_arch: Dict[str, dict] = {}
    with open(OE12_DIR / "lab_stats" / "lab_cpu_microbench.csv", "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            micro_by_arch[r["arch_dir"]] = {k: (float(v) if k != "arch_dir" else v) for k, v in r.items()}

    qat_v3: Dict[str, dict] = {}
    with open(V3_QAT_CSV, "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            qat_v3[r["arch_id"]] = r

    rtl_v3: Dict[str, dict] = {}
    with open(V3_RTL_CSV, "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rtl_v3[r["arch_id"]] = r

    int8_by_arch = {tr["arch"]: tr["metrics"] for tr in traces}
    master_rows = []
    for arch, _, hidden in ARCHS:
        fp = oe12_by_arch[arch]
        i8 = int8_by_arch[arch]
        mb = micro_by_arch[arch]
        qv = qat_v3[arch]
        rv = rtl_v3[arch]
        row = {
            "arch_id": arch,
            "hidden": hidden,
            "params": int(qv["params"]),
            "fp32_kb": round(mb["fp32_kb"], 2),
            "int8_bram_kb": round(mb["int8_bram_kb"], 2),
            "size_red_pct": round(mb["size_reduction_pct"], 2),
            "fp32_flops": int(mb["fp32_flops"]),
            "int8_core_flops": int(mb["int8_core_flops"]),
            "int8_total_flops": int(mb["int8_boundary_flops"]),
            "flops_red_total_pct": round(mb["flops_reduction_total_pct"], 2),
            "int8_intops": int(mb["int8_intops"]),
            "cpu_speedup_x": round(mb["cpu_speedup_fp32_vs_int8"], 2),
            "rapl_fp32_uj_inf": round(mb["fp32_delta_uj_inf"], 2),
            "rapl_int8_uj_inf": round(mb["int8_delta_uj_inf"], 2),
            "rapl_energy_red_pct": round((1.0 - mb["int8_delta_uj_inf"] / mb["fp32_delta_uj_inf"]) * 100.0, 2),
            "offline_v3_fp32_rmse_nm": round(float(qv["fp32_test_rmse_nm"]), 4),
            "offline_v3_int8_rmse_nm": round(float(qv["int_test_rmse_nm"]), 4),
            "offline_v3_parity_nm": round(float(qv["parity_rmse_nm"]), 5),
            "fp32_joint_rmse_mrad": round(fp["joint_rmse_mrad"], 3),
            "int8v3_joint_rmse_mrad": i8["joint_rmse_mrad"],
            "delta_joint_mrad_int8_minus_fp32": round(i8["joint_rmse_mrad"] - fp["joint_rmse_mrad"], 3),
            "fp32_ee_rmse_mm": round(fp["ee_rmse_mm"], 3),
            "int8v3_ee_rmse_mm": i8["ee_rmse_mm"],
            "delta_ee_mm_int8_minus_fp32": round(i8["ee_rmse_mm"] - fp["ee_rmse_mm"], 3),
            "fp32_ee_p95_mm": round(fp["ee_p95_mm"], 2),
            "int8v3_ee_p95_mm": i8["ee_p95_mm"],
            "fp32_tau_rmse_nm": round(fp["tau_nn_vs_master_rmse_nm"], 4),
            "int8v3_tau_rmse_nm": i8["tau_nn_vs_master_rmse_nm"],
            "fp32_lat_mean_us": round(fp["lat_mean_us"], 2),
            "fp32_lat_p99_us": round(fp["lat_p99_us"], 2),
            "int8v3_lat_mean_us": i8["lat_mean_us"],
            "int8v3_lat_p99_us": i8["lat_p99_us"],
            "int8v3_lat_max_us": i8["lat_max_us"],
            "int8v3_srv_inf_us": i8["srv_avg_inf_us"],
            "int8v3_crc_pct": i8["crc_ok_pct"],
            "int8v3_wd_steps": i8["watchdog_steps"],
            "int8v3_sat_steps": i8["saturated_steps"],
            "rtl_cycles_p16": int(rv["rtl_cycles"]),
            "rtl_us_100mhz": float(rv["latency_us_100mhz"]),
            "rtl_us_200mhz": float(rv["latency_us_200mhz"]),
            "rtl_max_err_lsb": int(rv["max_abs_err_lsb"]),
        }
        for j in range(1, 8):
            row[f"fp32_j{j}_rmse_mrad"] = round(fp[f"j{j}_rmse_mrad"], 2)
            row[f"int8v3_j{j}_rmse_mrad"] = i8[f"j{j}_rmse_mrad"]
        master_rows.append(row)

    with open(OUT_DIR / "master_comparison_oe1_oe2_int8v3.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(master_rows[0].keys()))
        wr.writeheader()
        wr.writerows(master_rows)

    # 6. Figuras maestras consolidadas para TT2.tex
    plot_master_3way(master_rows, trad, OUT_DIR / "comparativa_maestra_oe1_fp32_int8v3.png")
    plot_joints_and_efficiency(master_rows, trad, OUT_DIR / "comparativa_juntas_y_determinismo_v3.png")

    print(f"\n[OK] Todos los artefactos generados en: {OUT_DIR}/")


if __name__ == "__main__":
    main()
