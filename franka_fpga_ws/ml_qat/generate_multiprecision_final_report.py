"""Generador maestro de cierre experimental multiprecisión para TT2 (Etapa 6h).

Consolida y grafica en un único paquete reproducible:
  - Control Tradicional (OE1: libfranka::Model real)
  - ANN FP32 (OE2)
  - QNN INT8 v3 (Etapa 6f + re-corridas deterministas performance A2/A4)
  - QNN INT6 v3 (Paso 6: 6/6 estables sin Watchdog)
  - QNN INT4 v3 (Paso 6: 4/6 estables A3/A4/A9/A10 + frontera de estabilidad en A1/A2)
  - Diagnóstico Shadow (lazo abierto) vs. Lazo Cerrado para INT6 e INT4
  - Comparativa energética Nivel 1 (Intel RAPL real contra libfranka::Model)

Usa únicamente librería estándar + numpy + matplotlib (cinemática directa Modified DH
exacta del Franka Emika Panda idéntica a `kFlange` / `flange_site`).
"""

import csv
import json
import math
from pathlib import Path
import shutil
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np

ML_DIR = Path(__file__).resolve().parent
WS_DIR = ML_DIR.parent
PASO6_DIR = WS_DIR / "data" / "Paso_6"
INT8V3_DIR = ML_DIR / "lab_benchmarks_s999_int8_v3"
OE12_DIR = ML_DIR / "lab_benchmarks_s999_oe1_oe2"
OUT_DIR = ML_DIR / "lab_benchmarks_s999_final_multiprecision"

ARCH_LIST = ["A1", "A2", "A3", "A4", "A9", "A10"]
ARCH_META = {
    "A1":  {"hidden": "32->32",         "params": 2439},
    "A2":  {"hidden": "64->32",         "params": 4615},
    "A3":  {"hidden": "128",            "params": 5511},
    "A4":  {"hidden": "256",            "params": 11015},
    "A9":  {"hidden": "128->128 skip",  "params": 22023},
    "A10": {"hidden": "256->256->128",  "params": 108807},
}

PREC_COLORS = {
    "Tradicional": "#0F172A",
    "FP32": "#2563EB",
    "INT8": "#059669",
    "INT6": "#7C3AED",
    "INT4": "#DC2626",
}

ARCH_COLORS = ["#1D4ED8", "#0F766E", "#6D28D9", "#D97706", "#DC2626", "#15803D"]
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

WD_LIMITS = np.array([5.0, 5.0, 5.0, 5.0, 2.5, 2.5, 2.5], dtype=np.float64)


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


def evaluate_closed_loop_csv(
    csv_path: Path,
    prec: str,
    arch: str,
    fk_stride: int = 10,
    plot_stride: int = 10,
) -> dict:
    """Evalúa un CSV físico de lazo cerrado (poly7/fourier, alpha>=0.99) y captura evento Watchdog."""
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
        idq = [idx[f"dq_{j}"] for j in range(1, 8)]
        iqd = [idx[f"q_d_{j}"] for j in range(1, 8)]
        ie = [idx[f"e_{j}"] for j in range(1, 8)]
        itm = [idx[f"tau_m_{j}"] for j in range(1, 8)]
        itf = [idx[f"tau_fpga_{j}"] for j in range(1, 8)]
        its = [idx[f"tau_sent_{j}"] for j in range(1, 8)]

        first_act_step = None
        wd_first_event = None
        wd_total_active_steps = 0

        # Trazas completas de los primeros 10 s activos para diagnóstico Watchdog
        early_t, early_al, early_diff, early_wd = [], [], [], []

        steps_plot, Q_plot, Qd_plot, E_plot, Ts_plot, Lat_plot = [], [], [], [], [], []
        steps_fk, Q_fk, Qd_fk = [], [], []
        E_all, Tm_all, Tf_all, Ts_all, lat_all = [], [], [], [], []
        w_mec_j = 0.0
        crc_ok = 0
        n_alpha1 = 0

        for r in rd:
            tt = r[i_tt]
            if tt not in ("poly7", "fourier"):
                continue
            st = int(r[i_step])
            if first_act_step is None:
                first_act_step = st
            t_rel = (st - first_act_step) / 1000.0
            al = float(r[i_al])
            wd = int(r[i_wd])
            if wd > 0:
                wd_total_active_steps += 1

            if t_rel <= 10.0:
                tm_v = [float(r[k]) for k in itm]
                tf_v = [float(r[k]) for k in itf]
                diff_v = [tf_v[j] - tm_v[j] for j in range(7)]
                early_t.append(t_rel)
                early_al.append(al)
                early_diff.append(diff_v)
                early_wd.append(wd)
                if wd > 0 and wd_first_event is None:
                    ratios = [abs(diff_v[j]) / WD_LIMITS[j] for j in range(7)]
                    j_trig = int(np.argmax(ratios)) + 1
                    wd_first_event = {
                        "step": st,
                        "t_act_s": round(t_rel, 3),
                        "alpha": round(al, 4),
                        "crc_ok": int(r[i_crc]),
                        "trigger_joint": f"J{j_trig}",
                        "trigger_diff_nm": round(diff_v[j_trig - 1], 3),
                        "trigger_limit_nm": float(WD_LIMITS[j_trig - 1]),
                        "all_diffs_nm": [round(x, 3) for x in diff_v],
                    }

            if al < 0.99:
                continue

            if n_alpha1 % fk_stride == 0:
                steps_fk.append(st)
                Q_fk.append([float(r[k]) for k in iq])
                Qd_fk.append([float(r[k]) for k in iqd])
            if n_alpha1 % plot_stride == 0:
                steps_plot.append(st)
                Q_plot.append([float(r[k]) for k in iq])
                Qd_plot.append([float(r[k]) for k in iqd])
                E_plot.append([float(r[k]) * 1e3 for k in ie])
                Ts_plot.append([float(r[k]) for k in its])
                Lat_plot.append(float(r[i_lat]))

            e_v = [float(r[k]) for k in ie]
            tm_v = [float(r[k]) for k in itm]
            tf_v = [float(r[k]) for k in itf]
            ts_v = [float(r[k]) for k in its]
            dq_v = [float(r[k]) for k in idq]
            w_mec_j += sum(abs(ts_v[j] * dq_v[j]) for j in range(7)) * 0.001

            E_all.append(e_v)
            Tm_all.append(tm_v)
            Tf_all.append(tf_v)
            Ts_all.append(ts_v)
            lat_all.append(float(r[i_lat]))

            if int(r[i_crc]) == 1:
                crc_ok += 1
            n_alpha1 += 1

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

    # Leer JSON de cliente
    cli_json = csv_path.with_name(csv_path.name + ".stats.json")
    cli_st = json.loads(cli_json.read_text(encoding="utf-8")) if cli_json.exists() else {}

    metrics = {
        "precision": prec,
        "arch": arch,
        "csv": csv_path.name,
        "samples_alpha1": int(n_alpha1),
        "duration_s": round(n_alpha1 / 1000.0, 2),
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
        "crc_ok_pct": round(100.0 * crc_ok / max(n_alpha1, 1), 3),
        "watchdog_tripped": bool(wd_total_active_steps > 0),
        "watchdog_steps": int(wd_total_active_steps),
        "wd_event": wd_first_event,
        "w_mec_j": round(float(w_mec_j), 2),
        "client_cpu_pct": round(float(cli_st.get("cpu_usage_pct", 0.0)), 2),
        "client_max_rss_kb": int(cli_st.get("max_rss_kb", 0)),
        "rapl_avg_w": round(float(cli_st.get("rapl_avg_w", 0.0)), 2),
    }
    for j in range(7):
        metrics[f"j{j+1}_rmse_mrad"] = round(float(j_rms[j]), 2)
        metrics[f"j{j+1}_max_mrad"] = round(float(j_max[j]), 2)

    t_s = (np.asarray(steps_plot, dtype=np.float64) - float(first_act_step)) / 1000.0
    t_ee_s = (np.asarray(steps_fk, dtype=np.float64) - float(first_act_step)) / 1000.0
    return {
        "precision": prec,
        "arch": arch,
        "metrics": metrics,
        "t_s": t_s,
        "Q": np.asarray(Q_plot, dtype=np.float64),
        "Qd": np.asarray(Qd_plot, dtype=np.float64),
        "E_mrad": np.asarray(E_plot, dtype=np.float64),
        "Tau_sent": np.asarray(Ts_plot, dtype=np.float64),
        "Lat_plot": np.asarray(Lat_plot, dtype=np.float64),
        "t_ee_s": t_ee_s,
        "ee_dist_mm": ee_mm,
        "early_t": np.asarray(early_t, dtype=np.float64),
        "early_al": np.asarray(early_al, dtype=np.float64),
        "early_diff": np.asarray(early_diff, dtype=np.float64),
        "early_wd": np.asarray(early_wd, dtype=np.int32),
    }


def evaluate_shadow_csv(csv_path: Path, prec: str, arch: str) -> dict:
    """Evalúa un CSV de modo Shadow (lazo abierto, controlador analítico mandando)."""
    with open(csv_path, "r", encoding="utf-8") as f:
        rd = csv.reader(f)
        hdr = next(rd)
        idx = {c: i for i, c in enumerate(hdr)}
        i_step = idx["step"]
        i_tt = idx["traj_type"]
        itm = [idx[f"tau_m_{j}"] for j in range(1, 8)]
        itf = [idx[f"tau_fpga_{j}"] for j in range(1, 8)]

        diffs = []
        early_t, early_diff = [], []
        first_act = None
        for r in rd:
            tm_v = [float(r[k]) for k in itm]
            tf_v = [float(r[k]) for k in itf]
            dv = [tf_v[j] - tm_v[j] for j in range(7)]
            diffs.append(dv)
            if r[i_tt] in ("poly7", "fourier"):
                st = int(r[i_step])
                if first_act is None:
                    first_act = st
                tr = (st - first_act) / 1000.0
                if tr <= 10.0:
                    early_t.append(tr)
                    early_diff.append(dv)

    arr = np.asarray(diffs, dtype=np.float64)
    max_per_j = np.max(np.abs(arr), axis=0)
    exceed = int(np.sum(np.any(np.abs(arr) > WD_LIMITS, axis=1)))
    return {
        "precision": prec,
        "arch": arch,
        "samples": int(arr.shape[0]),
        "shadow_rmse_nm": round(float(np.sqrt(np.mean(arr ** 2))), 4),
        "shadow_max_j1_4_nm": round(float(np.max(max_per_j[:4])), 3),
        "shadow_max_j5_7_nm": round(float(np.max(max_per_j[4:])), 3),
        "shadow_max_per_j": [round(float(x), 3) for x in max_per_j],
        "shadow_wd_exceed": exceed,
        "early_t": np.asarray(early_t, dtype=np.float64),
        "early_diff": np.asarray(early_diff, dtype=np.float64),
    }


def load_reference_tables() -> Tuple[dict, dict, dict, dict, dict]:
    """Carga Tradicional OE1, FP32 OE2, INT8 v3 (Etapa 6f), energía Nivel 1 y QAT/RTL INT6/INT4."""
    oe12_rows = {}
    with open(OE12_DIR / "benchmark_summary.csv", "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            oe12_rows[row["label"]] = row

    int8v3_rows = {}
    with open(INT8V3_DIR / "master_comparison_oe1_oe2_int8v3.csv", "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            int8v3_rows[row["arch_id"]] = row

    energy_rows: Dict[Tuple[str, str], dict] = {}
    with open(PASO6_DIR / "lab_energy_nivel1_completo.csv", "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            energy_rows[(row["arch"], row["method"])] = row

    qat_offline = {"INT6": {}, "INT4": {}}
    for prec, sub in [("INT6", "results_real_v3_int6"), ("INT4", "results_real_v3_int4")]:
        with open(ML_DIR / sub / "pareto_10_architectures.csv", "r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                qat_offline[prec][row["arch_id"]] = row

    srv_last: Dict[Tuple[str, str], dict] = {}
    with open(PASO6_DIR / "nn_server_runs.csv", "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            srv_last[(row["mode"].upper(), row["arch_name"])] = row

    return oe12_rows, int8v3_rows, energy_rows, qat_offline, srv_last


def plot_individual_run(tr: dict, out_dir: Path) -> None:
    """Genera 2 gráficas individuales nítidas por corrida física de Paso 6."""
    out_dir.mkdir(parents=True, exist_ok=True)
    m = tr["metrics"]
    title_tag = f"{tr['precision']} {tr['arch']} ({ARCH_META[tr['arch']]['hidden']})"
    wd_tag = " [WATCHDOG]" if m["watchdog_tripped"] else " [ESTABLE, WD=0]"

    # 1. Error articular RMS y error cartesiano EE 3D
    fig, axes = plt.subplots(2, 1, figsize=(11.5, 6.4), sharex=False)
    fig.suptitle(f"Desempeño en Lazo Cerrado (1 kHz): {title_tag}{wd_tag}", fontweight="bold", fontsize=11.5)

    rms_inst = np.sqrt(np.mean(tr["E_mrad"] ** 2, axis=1))
    axes[0].plot(tr["t_s"], rms_inst, color="#1D4ED8", lw=1.3, label=f"RMS Articular 7 GDL (Global={m['joint_rmse_mrad']:.2f} mrad)")
    axes[0].plot(tr["t_s"], np.abs(tr["E_mrad"][:, 6]), color="#DC2626", lw=0.95, alpha=0.75, label=f"|e_J7| (RMS={m['j7_rmse_mrad']:.2f} mrad)")
    axes[0].axhline(12.414, color="#0F172A", ls="--", lw=1.0, label="Referencia Tradicional OE1 (12.41 mrad)")
    axes[0].set_ylabel("Error Articular [mrad]")
    axes[0].set_xlabel("Tiempo activo [s]")
    axes[0].grid(True, alpha=0.28)
    axes[0].legend(loc="upper right", fontsize=8.3)

    axes[1].plot(tr["t_ee_s"], tr["ee_dist_mm"], color="#0F766E", lw=1.3,
                 label=f"Error EE 3D (RMSE={m['ee_rmse_mm']:.2f} mm, P95={m['ee_p95_mm']:.2f} mm)")
    axes[1].axhline(7.133, color="#0F172A", ls="--", lw=1.0, label="Referencia Tradicional OE1 (7.13 mm)")
    axes[1].set_ylabel("Error Efector Final 3D [mm]")
    axes[1].set_xlabel("Tiempo activo [s]")
    axes[1].grid(True, alpha=0.28)
    axes[1].legend(loc="upper right", fontsize=8.3)

    fig.tight_layout()
    fig.savefig(out_dir / "seguimiento_articular_y_ee.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    # 2. Pares enviados y latencia del ciclo
    fig, axes = plt.subplots(2, 1, figsize=(11.5, 6.4))
    fig.suptitle(f"Pares Comandados y Latencia Real (1 kHz): {title_tag}{wd_tag}", fontweight="bold", fontsize=11.5)
    for j in range(7):
        axes[0].plot(tr["t_s"], tr["Tau_sent"][:, j], lw=1.0, alpha=0.85, label=f"J{j+1}")
    axes[0].set_ylabel("Par enviado [Nm]")
    axes[0].set_xlabel("Tiempo activo [s]")
    axes[0].grid(True, alpha=0.28)
    axes[0].legend(ncol=7, fontsize=7.8, loc="upper right")

    axes[1].plot(tr["t_s"], tr["Lat_plot"], color="#D97706", lw=0.95, alpha=0.88,
                 label=f"RTT Callback (Med={m['lat_mean_us']:.1f} µs, P99={m['lat_p99_us']:.1f} µs, Max={m['lat_max_us']:.1f} µs)")
    axes[1].axhline(1000.0, color="#DC2626", ls="--", lw=1.0, label="Límite ciclo 1 kHz (1000 µs)")
    axes[1].set_ylabel("Latencia RTT [µs]")
    axes[1].set_xlabel("Tiempo activo [s]")
    axes[1].set_ylim(0, max(250.0, min(1050.0, m["lat_max_us"] * 1.15)))
    axes[1].grid(True, alpha=0.28)
    axes[1].legend(loc="upper right", fontsize=8.3)

    fig.tight_layout()
    fig.savefig(out_dir / "pares_y_latencia.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def plot_fig1_master_multiprecision(master_rows: List[dict], out_path: Path) -> None:
    """Figura 1: Comparativa Maestra Multiprecisión (FP32 vs INT8 vs INT6 vs INT4 + Pareto)."""
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 10.0))
    fig.suptitle(
        "Comparativa Maestra Multiprecisión en Franka Emika Panda (1 kHz, --seed 999): Precisión, Par y Frente de Pareto",
        fontweight="bold", fontsize=12.6, y=0.985
    )

    by_key = {(r["precision"], r["arch"]): r for r in master_rows if r["arch"] != "Tradicional"}
    x = np.arange(len(ARCH_LIST))
    precs = ["FP32", "INT8", "INT6", "INT4"]
    w = 0.19

    # (a) RMSE Articular Global
    ax = axes[0, 0]
    for i, pr in enumerate(precs):
        vals = [by_key[(pr, a)]["joint_rmse_mrad"] for a in ARCH_LIST]
        bars = ax.bar(x + (i - 1.5) * w, vals, width=w, color=PREC_COLORS[pr], edgecolor="#0F172A", lw=0.6, label=pr)
        for j_idx, (b, a) in enumerate(zip(bars, ARCH_LIST)):
            row = by_key[(pr, a)]
            if row["watchdog_tripped"]:
                b.set_hatch("//")
                ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.35, "WD",
                        ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#991B1B")
    ax.axhline(12.414, color="#0F172A", ls="--", lw=1.4, label="Tradicional OE1 (12.41)")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("RMSE Articular Global [mrad]")
    ax.set_title("(a) Precisión Articular (7 GDL) — WD = Disparo Watchdog")
    ax.set_ylim(0, 25.5)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(ncol=3, fontsize=8.0, loc="upper right")

    # (b) RMSE Efector Final 3D
    ax = axes[0, 1]
    for i, pr in enumerate(precs):
        vals = [by_key[(pr, a)]["ee_rmse_mm"] for a in ARCH_LIST]
        bars = ax.bar(x + (i - 1.5) * w, vals, width=w, color=PREC_COLORS[pr], edgecolor="#0F172A", lw=0.6, label=pr)
        for b, a in zip(bars, ARCH_LIST):
            if by_key[(pr, a)]["watchdog_tripped"]:
                b.set_hatch("//")
                ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.18, "WD",
                        ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#991B1B")
    ax.axhline(7.133, color="#0F172A", ls="--", lw=1.4, label="Tradicional OE1 (7.13 mm)")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("RMSE Efector Final 3D [mm]")
    ax.set_title("(b) Precisión Cartesiana 3D en Brida (kFlange)")
    ax.set_ylim(0, 12.2)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(ncol=3, fontsize=8.0, loc="upper right")

    # (c) Error de Par en Lazo Cerrado
    ax = axes[1, 0]
    for i, pr in enumerate(precs):
        vals = [by_key[(pr, a)]["tau_nn_vs_master_rmse_nm"] for a in ARCH_LIST]
        bars = ax.bar(x + (i - 1.5) * w, vals, width=w, color=PREC_COLORS[pr], edgecolor="#0F172A", lw=0.6, label=pr)
        for b, a in zip(bars, ARCH_LIST):
            if by_key[(pr, a)]["watchdog_tripped"]:
                b.set_hatch("//")
                ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.015, "WD",
                        ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#991B1B")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel(r"RMSE $|\hat{\tau} - \tau_{\mathrm{master}}|$ [Nm]")
    ax.set_title("(c) Error de Par en Lazo Cerrado (Salto de Cuantización 6b → 4b)")
    ax.set_ylim(0, 0.96)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(ncol=4, fontsize=8.2, loc="upper right")

    # (d) Frente de Pareto Memoria vs Precisión EE 3D
    ax = axes[1, 1]
    markers = {"FP32": "o", "INT8": "s", "INT6": "D", "INT4": "^"}
    for pr in precs:
        stable_x, stable_y = [], []
        unst_x, unst_y = [], []
        for a in ARCH_LIST:
            r = by_key[(pr, a)]
            if r["watchdog_tripped"]:
                unst_x.append(r["model_kb"])
                unst_y.append(r["ee_rmse_mm"])
            else:
                stable_x.append(r["model_kb"])
                stable_y.append(r["ee_rmse_mm"])
        ax.scatter(stable_x, stable_y, s=75, c=PREC_COLORS[pr], marker=markers[pr],
                   edgecolors="#0F172A", lw=0.8, label=f"{pr} (Estable)", zorder=4)
        if unst_x:
            ax.scatter(unst_x, unst_y, s=95, c="none", marker="X",
                       edgecolors="#DC2626", lw=1.8, label="INT4 Watchdog (A1, A2)", zorder=5)

    # Anotar puntos clave sin traslape
    annots = [
        ("INT6", "A4", "A4 INT6\n(8.9 KB, 7.18 mm)", (8, -28)),
        ("INT6", "A1", "A1 INT6\n(2.0 KB)", (6, 12)),
        ("INT8", "A1", "A1 INT8\n(2.6 KB)", (-18, -32)),
        ("INT4", "A3", "A3 INT4\n(3.2 KB, estable)", (8, 8)),
        ("INT4", "A4", "A4 INT4\n(6.3 KB, 8.04 mm)", (8, 6)),
        ("INT4", "A2", "A2 INT4 (WD)", (8, -4)),
        ("FP32", "A10", "A10 FP32\n(425 KB)", (-62, -22)),
    ]
    for pr, a, txt, offs in annots:
        r = by_key[(pr, a)]
        ax.annotate(txt, (r["model_kb"], r["ee_rmse_mm"]),
                    xytext=offs, textcoords="offset points", fontsize=7.6,
                    fontweight="bold" if (pr == "INT6" and a == "A4") else "normal",
                    arrowprops=dict(arrowstyle="->", color="#475569", lw=0.75))

    ax.axhline(7.133, color="#0F172A", ls="--", lw=1.2, label="Tradicional OE1 (7.13 mm)")
    ax.set_xscale("log")
    ax.set_xlabel("Memoria de Parámetros Empaquetados [KB] (escala log)")
    ax.set_ylabel("RMSE Efector Final 3D [mm]")
    ax.set_title("(d) Frente de Pareto Físico: Memoria vs. Precisión 3D")
    ax.set_ylim(6.7, 11.2)
    ax.grid(True, which="both", alpha=0.25)
    ax.legend(fontsize=7.6, loc="upper right")

    fig.tight_layout(rect=[0, 0, 1, 0.962])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_fig2_energy_rapl_level1(energy_rows: Dict[Tuple[str, str], dict], out_path: Path) -> None:
    """Figura 2: Comparativa Energética Nivel 1 (RAPL real vs libfranka::Model)."""
    fig, axes = plt.subplots(1, 3, figsize=(15.6, 5.1))
    fig.suptitle(
        "Comparativa Energética Nivel 1 (Intel RAPL, 500,000 ciclos, CPU performance): Control Tradicional Real vs. ANN/QNN",
        fontweight="bold", fontsize=11.8, y=0.99
    )

    x = np.arange(len(ARCH_LIST))
    w = 0.19
    methods = [("fp32", "FP32"), ("int8", "INT8"), ("int6", "INT6"), ("int4", "INT4")]
    classic_uj = [float(energy_rows[(a, "classic_libfranka")]["delta_uj_per_inf"]) for a in ARCH_LIST]
    classic_us = [float(energy_rows[(a, "classic_libfranka")]["us_per_inf"]) for a in ARCH_LIST]
    avg_c_uj = float(np.mean(classic_uj))
    avg_c_us = float(np.mean(classic_us))

    # (a) Energía por inferencia [µJ]
    ax = axes[0]
    for i, (mkey, lbl) in enumerate(methods):
        vals = [float(energy_rows[(a, mkey)]["delta_uj_per_inf"]) for a in ARCH_LIST]
        ax.bar(x + (i - 1.5) * w, vals, width=w, color=PREC_COLORS[lbl], edgecolor="#0F172A", lw=0.6, label=lbl)
    ax.axhline(avg_c_uj, color="#0F172A", ls="--", lw=1.6, label=f"Tradicional libfranka ({avg_c_uj:.1f} µJ)")
    ax.annotate("A1 INT8: 20.7 µJ\n(-40.4% vs Trad.)",
                xy=(0 - 0.5 * w, 20.74), xytext=(-0.38, 125.0),
                fontsize=7.8, fontweight="bold", color="#065F46",
                bbox=dict(boxstyle="round,pad=0.25", fc="#ECFDF5", ec="#059669", lw=0.8),
                arrowprops=dict(arrowstyle="->", color="#065F46", lw=1.1))
    ax.set_yscale("log")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("Energía Dinámica RAPL [µJ / ciclo] (log)")
    ax.set_title("(a) Energía por Ciclo (Intel RAPL)")
    ax.set_ylim(6.0, 3200.0)
    ax.grid(True, which="both", axis="y", alpha=0.25)
    ax.legend(fontsize=7.6, loc="upper left")

    # (b) Latencia pura CPU [µs]
    ax = axes[1]
    for i, (mkey, lbl) in enumerate(methods):
        vals = [float(energy_rows[(a, mkey)]["us_per_inf"]) for a in ARCH_LIST]
        ax.bar(x + (i - 1.5) * w, vals, width=w, color=PREC_COLORS[lbl], edgecolor="#0F172A", lw=0.6, label=lbl)
    ax.axhline(avg_c_us, color="#0F172A", ls="--", lw=1.6, label=f"Tradicional libfranka ({avg_c_us:.2f} µs)")
    ax.annotate("A1 INT8/6: 0.86 µs\n(1.33× más rápido)",
                xy=(0 - 0.5 * w, 0.863), xytext=(-0.38, 5.2),
                fontsize=7.8, fontweight="bold", color="#065F46",
                bbox=dict(boxstyle="round,pad=0.25", fc="#ECFDF5", ec="#059669", lw=0.8),
                arrowprops=dict(arrowstyle="->", color="#065F46", lw=1.1))
    ax.set_yscale("log")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("Latencia Pura CPU [µs / ciclo] (log)")
    ax.set_title("(b) Latencia Pura x86-64 (INT8 ≈ INT6 ≈ INT4)")
    ax.set_ylim(0.35, 130.0)
    ax.grid(True, which="both", axis="y", alpha=0.25)
    ax.legend(fontsize=7.6, loc="upper left")

    # (c) Compresión de memoria empaquetada vs Ahorro energético FP32->INT8
    ax = axes[2]
    red_i8 = [100.0 * (1.0 - float(energy_rows[(a, "int8")]["model_kb"]) / float(energy_rows[(a, "fp32")]["model_kb"])) for a in ARCH_LIST]
    red_i6 = [100.0 * (1.0 - float(energy_rows[(a, "int6")]["model_kb"]) / float(energy_rows[(a, "fp32")]["model_kb"])) for a in ARCH_LIST]
    red_i4 = [100.0 * (1.0 - float(energy_rows[(a, "int4")]["model_kb"]) / float(energy_rows[(a, "fp32")]["model_kb"])) for a in ARCH_LIST]
    en_sav = [-float(energy_rows[(a, "int8")]["vs_fp32_energy_diff_pct"]) for a in ARCH_LIST]

    ax.plot(x, red_i8, "s-", color=PREC_COLORS["INT8"], lw=1.8, ms=6.5, label="Reducción Memoria INT8 [%]")
    ax.plot(x, red_i6, "D-", color=PREC_COLORS["INT6"], lw=1.8, ms=6.5, label="Reducción Memoria INT6 [%]")
    ax.plot(x, red_i4, "^-", color=PREC_COLORS["INT4"], lw=1.8, ms=6.5, label="Reducción Memoria INT4 [%]")
    ax.bar(x, en_sav, width=0.42, color="#93C5FD", edgecolor="#1D4ED8", alpha=0.72, label="Ahorro Energía RAPL INT8 vs FP32 [%]")
    ax.axhline(0.0, color="#475569", lw=1.0)
    for xi, v in zip(x, en_sav):
        if v > 65.0:
            ax.text(xi, v - 8.5, f"{v:+.1f}%", ha="center", va="center", fontsize=7.6, fontweight="bold", color="#1E3A8A")
        else:
            va = "bottom" if v >= 0 else "top"
            off = 1.8 if v >= 0 else -2.2
            ax.text(xi, v + off, f"{v:+.1f}%", ha="center", va=va, fontsize=7.6, fontweight="bold", color="#1E3A8A")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("Reducción / Ahorro respecto a FP32 [%]")
    ax.set_title("(c) Compresión Empaquetada vs. Ahorro RAPL")
    ax.set_ylim(-28, 102)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(fontsize=7.3, loc="center left", bbox_to_anchor=(0.01, 0.50), framealpha=0.94)

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_fig3_watchdog_int4_diagnosis(
    cl_traces: Dict[Tuple[str, str], dict],
    shadow_res: Dict[Tuple[str, str], dict],
    master_rows: List[dict],
    out_path: Path,
) -> None:
    """Figura 3: Diagnóstico Shadow vs Lazo Cerrado del Watchdog en INT4 A1/A2 y Frontera de Estabilidad."""
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 9.8))
    fig.suptitle(
        "Diagnóstico de Frontera de Estabilidad a 4 Bits (INT4): Lazo Abierto (Shadow) vs. Lazo Cerrado en Franka Panda",
        fontweight="bold", fontsize=12.4, y=0.985
    )

    # (a) INT4 A1: J1 Shadow vs Closed-Loop
    ax = axes[0, 0]
    tr_a1 = cl_traces[("INT4", "A1")]
    sh_a1 = shadow_res[("INT4", "A1")]
    ev_a1 = tr_a1["metrics"]["wd_event"]
    ax.plot(sh_a1["early_t"], sh_a1["early_diff"][:, 0], color="#059669", lw=1.2, alpha=0.88,
            label="Modo Shadow (Lazo Abierto, 0 violaciones)")
    ax.plot(tr_a1["early_t"], tr_a1["early_diff"][:, 0], color="#DC2626", lw=1.4,
            label="Lazo Cerrado (α→1.0, divergencia)")
    ax.axhline(5.0, color="#7F1D1D", ls="--", lw=1.2, label="Umbral Watchdog J1 (±5.0 Nm)")
    ax.axhline(-5.0, color="#7F1D1D", ls="--", lw=1.2)
    if ev_a1:
        ax.axvline(ev_a1["t_act_s"], color="#991B1B", ls=":", lw=1.4)
        ax.scatter([ev_a1["t_act_s"]], [ev_a1["trigger_diff_nm"]], s=75, c="#DC2626", zorder=6)
        ax.annotate(f"Disparo WD\nt={ev_a1['t_act_s']:.2f} s\nΔτ_J1={ev_a1['trigger_diff_nm']:.2f} Nm\n(CRC=100%)",
                    xy=(ev_a1["t_act_s"], ev_a1["trigger_diff_nm"]),
                    xytext=(ev_a1["t_act_s"] + 0.65, -4.4),
                    fontsize=8.0, fontweight="bold", color="#991B1B",
                    bbox=dict(boxstyle="round,pad=0.3", fc="#FEF2F2", ec="#DC2626", lw=0.8),
                    arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.1))
    ax.set_xlim(0, 9.5)
    ax.set_ylim(-6.3, 6.3)
    ax.set_xlabel("Tiempo desde inicio de trayectoria activa [s]")
    ax.set_ylabel(r"$\Delta\tau_{J1} = \tau_{\mathrm{NN},1} - \tau_{\mathrm{master},1}$ [Nm]")
    ax.set_title("(a) INT4 A1 (1.46 KB, 32→32): Corrimiento de Distribución en J1")
    ax.grid(True, alpha=0.28)
    ax.legend(fontsize=7.9, loc="upper right")

    # (b) INT4 A2: J5 Shadow vs Closed-Loop
    ax = axes[0, 1]
    tr_a2 = cl_traces[("INT4", "A2")]
    sh_a2 = shadow_res[("INT4", "A2")]
    ev_a2 = tr_a2["metrics"]["wd_event"]
    ax.plot(sh_a2["early_t"], sh_a2["early_diff"][:, 4], color="#059669", lw=1.2, alpha=0.88,
            label="Modo Shadow (Lazo Abierto, 0 violaciones)")
    ax.plot(tr_a2["early_t"], tr_a2["early_diff"][:, 4], color="#DC2626", lw=1.4,
            label="Lazo Cerrado (α→1.0, divergencia)")
    ax.axhline(2.5, color="#7F1D1D", ls="--", lw=1.2, label="Umbral Watchdog J5 (±2.5 Nm)")
    ax.axhline(-2.5, color="#7F1D1D", ls="--", lw=1.2)
    if ev_a2:
        ax.axvline(ev_a2["t_act_s"], color="#991B1B", ls=":", lw=1.4)
        ax.scatter([ev_a2["t_act_s"]], [ev_a2["trigger_diff_nm"]], s=75, c="#DC2626", zorder=6)
        ax.annotate(f"Disparo WD\nt={ev_a2['t_act_s']:.2f} s\nΔτ_J5={ev_a2['trigger_diff_nm']:+.2f} Nm\n(CRC=100%)",
                    xy=(ev_a2["t_act_s"], ev_a2["trigger_diff_nm"]),
                    xytext=(ev_a2["t_act_s"] + 0.55, 1.3),
                    fontsize=8.0, fontweight="bold", color="#991B1B",
                    bbox=dict(boxstyle="round,pad=0.3", fc="#FEF2F2", ec="#DC2626", lw=0.8),
                    arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.1))
    ax.set_xlim(0, 9.5)
    ax.set_ylim(-3.4, 3.4)
    ax.set_xlabel("Tiempo desde inicio de trayectoria activa [s]")
    ax.set_ylabel(r"$\Delta\tau_{J5} = \tau_{\mathrm{NN},5} - \tau_{\mathrm{master},5}$ [Nm]")
    ax.set_title("(b) INT4 A2 (2.63 KB, 64→32): Corrimiento de Distribución en J5")
    ax.grid(True, alpha=0.28)
    ax.legend(fontsize=7.9, loc="lower right")

    # (c) Mapa de calor / frontera de estabilidad Capacidad × Precisión
    ax = axes[1, 0]
    by_key = {(r["precision"], r["arch"]): r for r in master_rows if r["arch"] != "Tradicional"}
    precs = ["FP32", "INT8", "INT6", "INT4"]
    mat = np.zeros((len(ARCH_LIST), len(precs)), dtype=np.float64)
    for i, a in enumerate(ARCH_LIST):
        for j, pr in enumerate(precs):
            mat[i, j] = by_key[(pr, a)]["ee_rmse_mm"]
    im = ax.imshow(mat, cmap="RdYlGn_r", vmin=7.0, vmax=10.6, aspect="auto")
    ax.set_xticks(np.arange(len(precs)))
    ax.set_xticklabels(precs, fontweight="bold")
    ax.set_yticks(np.arange(len(ARCH_LIST)))
    ax.set_yticklabels([f"{a} ({ARCH_META[a]['hidden']})" for a in ARCH_LIST], fontsize=8.8, fontweight="bold")
    for i, a in enumerate(ARCH_LIST):
        for j, pr in enumerate(precs):
            r = by_key[(pr, a)]
            txt = f"{r['ee_rmse_mm']:.2f} mm\n{r['model_kb']:.1f} KB"
            if r["watchdog_tripped"]:
                txt = f"WATCHDOG\n({r['duration_s']:.1f}s, {r['model_kb']:.1f}KB)"
                ax.add_patch(plt.Rectangle((j - 0.48, i - 0.48), 0.96, 0.96, fill=False, ec="#7F1D1D", lw=2.4))
            ax.text(j, i, txt, ha="center", va="center", fontsize=8.0,
                    fontweight="bold" if r["watchdog_tripped"] or (pr == "INT6" and a == "A4") else "normal",
                    color="#FFFFFF" if mat[i, j] > 9.4 else "#0F172A")
    cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    cbar.set_label("RMSE Efector Final 3D [mm]")
    ax.set_title("(c) Frontera Empírica de Estabilidad: Capacidad × Precisión")

    # (d) Amplificación de error de par Shadow -> Lazo Cerrado (INT6 vs INT4)
    ax = axes[1, 1]
    x = np.arange(len(ARCH_LIST))
    w = 0.20
    sh6 = [shadow_res[("INT6", a)]["shadow_rmse_nm"] for a in ARCH_LIST]
    cl6 = [by_key[("INT6", a)]["tau_nn_vs_master_rmse_nm"] for a in ARCH_LIST]
    sh4 = [shadow_res[("INT4", a)]["shadow_rmse_nm"] for a in ARCH_LIST]
    cl4 = [by_key[("INT4", a)]["tau_nn_vs_master_rmse_nm"] for a in ARCH_LIST]

    ax.bar(x - 1.5 * w, sh6, width=w, color="#C4B5FD", edgecolor="#4C1D95", label="INT6 Shadow (lazo abierto)")
    ax.bar(x - 0.5 * w, cl6, width=w, color="#7C3AED", edgecolor="#4C1D95", label="INT6 Lazo Cerrado")
    ax.bar(x + 0.5 * w, sh4, width=w, color="#FCA5A5", edgecolor="#991B1B", label="INT4 Shadow (lazo abierto)")
    b4 = ax.bar(x + 1.5 * w, cl4, width=w, color="#DC2626", edgecolor="#991B1B", label="INT4 Lazo Cerrado")
    for idx_a in (0, 1):
        b4[idx_a].set_hatch("//")
        ax.text(b4[idx_a].get_x() + b4[idx_a].get_width() / 2, b4[idx_a].get_height() + 0.015,
                "WD", ha="center", va="bottom", fontsize=7.6, fontweight="bold", color="#991B1B")
    ax.set_xticks(x)
    ax.set_xticklabels(ARCH_LIST, fontweight="bold")
    ax.set_ylabel("RMSE de Par vs. Controlador Maestro [Nm]")
    ax.set_title("(d) Amplificación Lazo Abierto → Lazo Cerrado (INT6 vs. INT4)")
    ax.set_ylim(0, 0.96)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(fontsize=7.9, loc="upper right")

    fig.tight_layout(rect=[0, 0, 1, 0.962])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_group_7joints(traces: List[dict], title: str, out_path: Path) -> None:
    fig, axes = plt.subplots(4, 2, figsize=(14.5, 11.0))
    fig.suptitle(title, fontweight="bold", fontsize=12.2, y=0.985)
    flat_ax = axes.flatten()
    for j in range(7):
        ax = flat_ax[j]
        ax.axhline(0.0, color="#94A3B8", lw=0.9, ls="--", zorder=1)
        for idx, tr in enumerate(traces):
            c = ARCH_COLORS[idx % len(ARCH_COLORS)]
            ls = LINESTYLES[idx % len(LINESTYLES)]
            rms_j = tr["metrics"][f"j{j+1}_rmse_mrad"]
            ax.plot(tr["t_s"], tr["E_mrad"][:, j], color=c, ls=ls, lw=1.15, alpha=0.88,
                    label=f"{tr['precision']} {tr['arch']} ({rms_j:.2f} mrad)")
        ax.set_title(f"Articulación J{j+1}", fontsize=9.8, fontweight="bold")
        ax.set_ylabel("Error e [mrad]", fontsize=8.4)
        ax.set_xlabel("Tiempo activo [s]", fontsize=8.2)
        ax.grid(True, alpha=0.28)
        ax.legend(loc="upper right", fontsize=7.0, framealpha=0.92)

    ax_g = flat_ax[7]
    for idx, tr in enumerate(traces):
        c = ARCH_COLORS[idx % len(ARCH_COLORS)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        rms_inst = np.sqrt(np.mean(tr["E_mrad"] ** 2, axis=1))
        ax_g.plot(tr["t_s"], rms_inst, color=c, ls=ls, lw=1.25, alpha=0.90,
                  label=f"{tr['precision']} {tr['arch']} (Global={tr['metrics']['joint_rmse_mrad']:.2f} mrad)")
    ax_g.axhline(12.414, color="#0F172A", ls="--", lw=1.1, label="Tradicional OE1 (12.41)")
    ax_g.set_title("Error RMS Instantáneo Global (7 GDL)", fontsize=9.8, fontweight="bold")
    ax_g.set_ylabel("RMS(e1..e7) [mrad]", fontsize=8.4)
    ax_g.set_xlabel("Tiempo activo [s]", fontsize=8.2)
    ax_g.grid(True, alpha=0.28)
    ax_g.legend(loc="upper right", fontsize=7.0, framealpha=0.92)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_overlay_group_ee_cdf(traces: List[dict], title: str, out_path: Path) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(14.0, 4.9))
    fig.suptitle(title, fontweight="bold", fontsize=11.8, y=0.99)
    for idx, tr in enumerate(traces):
        c = ARCH_COLORS[idx % len(ARCH_COLORS)]
        ls = LINESTYLES[idx % len(LINESTYLES)]
        m = tr["metrics"]
        axes[0].plot(tr["t_ee_s"], tr["ee_dist_mm"], color=c, ls=ls, lw=1.15, alpha=0.88,
                     label=f"{tr['precision']} {tr['arch']} (RMSE={m['ee_rmse_mm']:.2f} mm)")
        s = np.sort(tr["ee_dist_mm"])
        cdf = np.linspace(0.0, 100.0, len(s))
        axes[1].plot(s, cdf, color=c, ls=ls, lw=1.6,
                     label=f"{tr['precision']} {tr['arch']} (P95={m['ee_p95_mm']:.2f} mm)")

    axes[0].axhline(7.133, color="#0F172A", ls="--", lw=1.2, label="Tradicional OE1 (7.13 mm)")
    axes[0].set_title("(a) Error Euclidiano 3D de la Brida en el Tiempo")
    axes[0].set_xlabel("Tiempo activo [s]")
    axes[0].set_ylabel("Error 3D [mm]")
    axes[0].grid(True, alpha=0.28)
    axes[0].legend(fontsize=7.8, loc="upper right")

    axes[1].axhline(95.0, color="#64748B", ls=":", lw=1.0)
    axes[1].axvline(11.22, color="#0F172A", ls="--", lw=1.2, label="Tradicional OE1 P95 (11.22 mm)")
    axes[1].set_title("(b) Distribución Acumulada (CDF) del Error 3D")
    axes[1].set_xlabel("Error Euclidiano 3D [mm]")
    axes[1].set_ylabel("Porcentaje de muestras [%]")
    axes[1].grid(True, alpha=0.28)
    axes[1].legend(fontsize=7.8, loc="lower right")

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_fig6_juntas_y_determinismo(
    master_rows: List[dict],
    int8v3_rows: dict,
    cl_traces: Dict[Tuple[str, str], dict],
    out_path: Path,
) -> None:
    """Figura 6: Perfil J1..J7 en A4 multiprecisión + Determinismo RT (powersave vs performance)."""
    fig, axes = plt.subplots(1, 2, figsize=(14.4, 5.0))
    fig.suptitle(
        "Perfil Articular Multiprecisión (Arquitectura Óptima A4) e Impacto del Determinismo RT en CPU",
        fontweight="bold", fontsize=11.8, y=0.99
    )

    by_key = {(r["precision"], r["arch"]): r for r in master_rows}
    j_idx = np.arange(7)
    j_lbls = [f"J{j+1}" for j in range(7)]

    # (a) Perfil J1..J7 de A4
    ax = axes[0]
    series = [
        ("Tradicional", "Tradicional", "Tradicional OE1 (12.41 mrad)", "o--"),
        ("FP32", "A4", "A4 FP32 (43.3 KB, 13.63 mrad)", "o-"),
        ("INT8", "A4", "A4 INT8 perf (11.5 KB, 13.15 mrad)", "s-"),
        ("INT6", "A4", "A4 INT6 (8.9 KB, 13.26 mrad)", "D-"),
        ("INT4", "A4", "A4 INT4 (6.3 KB, 14.11 mrad)", "^-"),
    ]
    for pr, a, lbl, fmt in series:
        r = by_key[(pr, a)]
        vals = [r[f"j{j+1}_rmse_mrad"] for j in range(7)]
        ax.plot(j_idx, vals, fmt, color=PREC_COLORS[pr], lw=1.7, ms=6.0, label=lbl)
    ax.set_xticks(j_idx)
    ax.set_xticklabels(j_lbls, fontweight="bold")
    ax.set_ylabel("RMSE Articular por Eje [mrad]")
    ax.set_title("(a) Distribución de Error J1–J7 en A4 (Tradicional vs. FP32/INT8/INT6/INT4)")
    ax.grid(True, alpha=0.28)
    ax.legend(fontsize=8.0, loc="upper left")

    # (b) Determinismo RT powersave vs performance+chrt en A2 y A4 INT8
    ax = axes[1]
    cats = ["A2 INT8\n(powersave)", "A2 INT8\n(perf+chrt)", "A4 INT8\n(powersave)", "A4 INT8\n(perf+chrt)"]
    a2_old = int8v3_rows["A2"]
    a4_old = int8v3_rows["A4"]
    a2_new = cl_traces[("INT8_perf", "A2")]["metrics"]
    a4_new = cl_traces[("INT8_perf", "A4")]["metrics"]
    means = [float(a2_old["int8v3_lat_mean_us"]), a2_new["lat_mean_us"], float(a4_old["int8v3_lat_mean_us"]), a4_new["lat_mean_us"]]
    p99s  = [float(a2_old["int8v3_lat_p99_us"]),  a2_new["lat_p99_us"],  float(a4_old["int8v3_lat_p99_us"]),  a4_new["lat_p99_us"]]
    maxs  = [float(a2_old["int8v3_lat_max_us"]),  a2_new["lat_max_us"],  float(a4_old["int8v3_lat_max_us"]),  a4_new["lat_max_us"]]
    cx = np.arange(4)
    w = 0.24
    ax.bar(cx - w, means, width=w, color="#2563EB", edgecolor="#0F172A", lw=0.6, label="Media [µs]")
    ax.bar(cx,     p99s,  width=w, color="#D97706", edgecolor="#0F172A", lw=0.6, label="P99 [µs]")
    ax.bar(cx + w, maxs,  width=w, color="#DC2626", edgecolor="#0F172A", lw=0.6, label="Máximo [µs]")
    for i, v in enumerate(maxs):
        ax.text(cx[i] + w, v + 8, f"{v:.0f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#991B1B")
    ax.set_xticks(cx)
    ax.set_xticklabels(cats, fontsize=8.6, fontweight="bold")
    ax.set_ylabel("Latencia RTT del Lazo 1 kHz [µs]")
    ax.set_title("(b) Reducción de Jitter y Picos RTT (performance + SCHED_FIFO)")
    ax.set_ylim(0, 460)
    ax.grid(True, axis="y", alpha=0.28)
    ax.legend(fontsize=8.2, loc="upper right")

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def write_latex_tables(
    master_rows: List[dict],
    energy_rows: Dict[Tuple[str, str], dict],
    shadow_res: Dict[Tuple[str, str], dict],
    int8v3_rows: dict,
    cl_traces: Dict[Tuple[str, str], dict],
    out_path: Path,
) -> None:
    lines: List[str] = []
    lines.append("% Tablas LaTeX (booktabs) generadas automáticamente — Cierre Experimental Multiprecisión TT2")
    lines.append("% Requiere: \\usepackage{booktabs, multirow}\n")

    # Tabla 1: Maestra Multiprecisión
    lines.append("\\begin{table}[htbp]")
    lines.append("\\centering")
    lines.append("\\caption{Comparativa física en lazo cerrado (1\\,kHz, \\texttt{--seed 999}, 168.59\\,s activos) sobre Franka Emika Panda entre el control tradicional (OE1), ANN \\texttt{FP32} (OE2) y QNN \\texttt{INT8}/\\texttt{INT6}/\\texttt{INT4} (0\\,LSB).}")
    lines.append("\\label{tab:comparativa_maestra_multiprecision}")
    lines.append("\\resizebox{\\textwidth}{!}{%")
    lines.append("\\begin{tabular}{llrrrrrrrrrc}")
    lines.append("\\toprule")
    lines.append("Arq. & Precisión & Mem. [KB] & Red. [\\%] & Dur. [s] & RMSE Art. [mrad] & RMSE EE [mm] & P95 EE [mm] & RMSE $\\Delta\\tau$ [Nm] & RTT P99 [\\textmu s] & CRC [\\%] & WD \\\\")
    lines.append("\\midrule")
    for r in master_rows:
        if r["arch"] == "Tradicional":
            lines.append(
                f"Trad. & \\texttt{{libfranka}} & --- & --- & {r['duration_s']:.2f} & "
                f"\\textbf{{{r['joint_rmse_mrad']:.2f}}} & \\textbf{{{r['ee_rmse_mm']:.2f}}} & "
                f"\\textbf{{{r['ee_p95_mm']:.2f}}} & 0.000 & {r['lat_p99_us']:.1f} & {r['crc_ok_pct']:.3f} & 0 \\\\"
            )
            lines.append("\\midrule")
            continue
        wd_s = "\\textbf{Disp.}" if r["watchdog_tripped"] else "0"
        star = "$^*$" if r["watchdog_tripped"] else ""
        lines.append(
            f"{r['arch']} & \\texttt{{{r['precision']}}} & {r['model_kb']:.2f} & {r['mem_red_pct']:+.1f} & "
            f"{r['duration_s']:.2f}{star} & {r['joint_rmse_mrad']:.2f}{star} & {r['ee_rmse_mm']:.2f}{star} & "
            f"{r['ee_p95_mm']:.2f}{star} & {r['tau_nn_vs_master_rmse_nm']:.3f}{star} & {r['lat_p99_us']:.1f} & "
            f"{r['crc_ok_pct']:.3f} & {wd_s} \\\\"
        )
        if r["precision"] == "INT4" and r["arch"] != "A10":
            lines.append("\\addlinespace[3pt]")
    lines.append("\\bottomrule")
    lines.append("\\end{tabular}}")
    lines.append("\\end{table}\n")

    # Tabla 2: Energía Nivel 1
    lines.append("\\begin{table}[htbp]")
    lines.append("\\centering")
    lines.append("\\caption{Comparativa energética Nivel 1 (Intel RAPL, 500\\,000 iteraciones, gobernador \\texttt{performance}) entre el control tradicional analítico completo (\\texttt{libfranka::Model}) y las redes \\texttt{FP32}/\\texttt{INT8}/\\texttt{INT6}/\\texttt{INT4}.}")
    lines.append("\\label{tab:energia_rapl_nivel1}")
    lines.append("\\resizebox{\\textwidth}{!}{%")
    lines.append("\\begin{tabular}{lrrrrrrrrrr}")
    lines.append("\\toprule")
    lines.append("Arq. & Trad. [\\textmu s] & Trad. [\\textmu J] & \\texttt{FP32} [\\textmu s] & \\texttt{FP32} [\\textmu J] & \\texttt{INT8} [\\textmu s] & \\texttt{INT8} [\\textmu J] & \\texttt{INT6} [\\textmu J] & \\texttt{INT4} [\\textmu J] & $\\Delta E_{\\text{INT8/Trad}}$ [\\%] & $\\Delta E_{\\text{INT8/FP32}}$ [\\%] \\\\")
    lines.append("\\midrule")
    for a in ARCH_LIST:
        ec = energy_rows[(a, "classic_libfranka")]
        ef = energy_rows[(a, "fp32")]
        e8 = energy_rows[(a, "int8")]
        e6 = energy_rows[(a, "int6")]
        e4 = energy_rows[(a, "int4")]
        lines.append(
            f"{a} & {float(ec['us_per_inf']):.2f} & {float(ec['delta_uj_per_inf']):.2f} & "
            f"{float(ef['us_per_inf']):.2f} & {float(ef['delta_uj_per_inf']):.2f} & "
            f"{float(e8['us_per_inf']):.2f} & {float(e8['delta_uj_per_inf']):.2f} & "
            f"{float(e6['delta_uj_per_inf']):.2f} & {float(e4['delta_uj_per_inf']):.2f} & "
            f"{float(e8['vs_classic_energy_diff_pct']):+.1f} & {float(e8['vs_fp32_energy_diff_pct']):+.1f} \\\\"
        )
    lines.append("\\bottomrule")
    lines.append("\\end{tabular}}")
    lines.append("\\end{table}\n")

    # Tabla 3: Diagnóstico Shadow vs Lazo Cerrado (INT6 & INT4)
    lines.append("\\begin{table}[htbp]")
    lines.append("\\centering")
    lines.append("\\caption{Diagnóstico comparativo entre modo Shadow (lazo abierto, 38\\,473 muestras) y operación física en lazo cerrado para \\texttt{INT6} e \\texttt{INT4}, evidenciando la frontera empírica de estabilidad a 4 bits.}")
    lines.append("\\label{tab:shadow_vs_cl_int6_int4}")
    lines.append("\\resizebox{\\textwidth}{!}{%")
    lines.append("\\begin{tabular}{llrrrrrl}")
    lines.append("\\toprule")
    lines.append("Prec. & Arq. & Mem. [KB] & Shadow RMSE [Nm] & Shadow Máx. $J_{1\\text{--}4}$/$J_{5\\text{--}7}$ [Nm] & Viol. Shadow & CL RMSE $\\Delta\\tau$ [Nm] & Estado Lazo Cerrado \\\\")
    lines.append("\\midrule")
    by_key = {(r["precision"], r["arch"]): r for r in master_rows}
    for pr in ["INT6", "INT4"]:
        for a in ARCH_LIST:
            sh = shadow_res[(pr, a)]
            r = by_key[(pr, a)]
            ev = r.get("wd_event")
            if r["watchdog_tripped"] and ev:
                estado = f"Watchdog en $t={ev['t_act_s']:.2f}$\\,s ({ev['trigger_joint']}: {ev['trigger_diff_nm']:+.2f}\\,Nm)"
            else:
                estado = f"Estable 168.59\\,s (EE={r['ee_rmse_mm']:.2f}\\,mm)"
            lines.append(
                f"\\texttt{{{pr}}} & {a} & {r['model_kb']:.2f} & {sh['shadow_rmse_nm']:.4f} & "
                f"{sh['shadow_max_j1_4_nm']:.2f} / {sh['shadow_max_j5_7_nm']:.2f} & {sh['shadow_wd_exceed']} & "
                f"{r['tau_nn_vs_master_rmse_nm']:.4f} & {estado} \\\\"
            )
        if pr == "INT6":
            lines.append("\\midrule")
    lines.append("\\bottomrule")
    lines.append("\\end{tabular}}")
    lines.append("\\end{table}\n")

    # Tabla 4: Determinismo RT
    lines.append("\\begin{table}[htbp]")
    lines.append("\\centering")
    lines.append("\\caption{Efecto del determinismo del sistema operativo (\\texttt{powersave} + \\texttt{SCHED\\_OTHER} vs. \\texttt{performance} + \\texttt{SCHED\\_FIFO}) sobre latencia, jitter y fiabilidad UDP en \\texttt{A2} y \\texttt{A4} \\texttt{INT8}.}")
    lines.append("\\label{tab:determinismo_rt_perf}")
    lines.append("\\begin{tabular}{llrrrrrr}")
    lines.append("\\toprule")
    lines.append("Arq. & Configuración OS & Inf. Srv [\\textmu s] & RTT Med [\\textmu s] & RTT P99 [\\textmu s] & RTT Máx [\\textmu s] & CRC [\\%] & RMSE EE [mm] \\\\")
    lines.append("\\midrule")
    for a, srv_new in [("A2", 2.25), ("A4", 6.00)]:
        old = int8v3_rows[a]
        new = cl_traces[("INT8_perf", a)]["metrics"]
        lines.append(
            f"{a} & \\texttt{{powersave}} & {float(old['int8v3_srv_inf_us']):.2f} & {float(old['int8v3_lat_mean_us']):.1f} & "
            f"{float(old['int8v3_lat_p99_us']):.1f} & {float(old['int8v3_lat_max_us']):.1f} & {float(old['int8v3_crc_pct']):.3f} & {float(old['int8v3_ee_rmse_mm']):.2f} \\\\"
        )
        lines.append(
            f"{a} & \\texttt{{performance + FIFO}} & {srv_new:.2f} & {new['lat_mean_us']:.1f} & "
            f"{new['lat_p99_us']:.1f} & {new['lat_max_us']:.1f} & \\textbf{{{new['crc_ok_pct']:.3f}}} & {new['ee_rmse_mm']:.2f} \\\\"
        )
    lines.append("\\bottomrule")
    lines.append("\\end{tabular}")
    lines.append("\\end{table}\n")

    out_path.write_text("\n".join(lines), encoding="utf-8")


def write_summary_md(
    master_rows: List[dict],
    energy_rows: Dict[Tuple[str, str], dict],
    shadow_res: Dict[Tuple[str, str], dict],
    out_path: Path,
) -> None:
    md: List[str] = []
    md.append("# Cierre Experimental Multiprecisión TT2 (Etapa 6h)")
    md.append("")
    md.append("Paquete consolidado con la totalidad de pruebas físicas en lazo cerrado (1 kHz, `--seed 999`) sobre el manipulador **Franka Emika Panda (7 GDL)**, incluyendo **Control Tradicional (`libfranka`)**, **ANN `FP32`**, **QNN `INT8`**, **QNN `INT6`**, **QNN `INT4`**, trazas **Shadow (lazo abierto)**, verificación **Verilator RTL `0 LSB`** (18/18 modelos) y **comparativa energética Nivel 1 (`Intel RAPL`)**.")
    md.append("")
    md.append("## 1. Tabla Maestra en Lazo Cerrado (`Tradicional` vs. `FP32` vs. `INT8` vs. `INT6` vs. `INT4`)")
    md.append("")
    md.append("| Arq. | Precisión | Memoria (KB) | Red. vs FP32 | Dur. (s) | RMSE Art. (mrad) | RMSE EE 3D (mm) | P95 EE (mm) | Error Par (Nm) | RTT med/P99/max (µs) | CRC (%) | WD |")
    md.append("| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :---: |")
    for r in master_rows:
        if r["arch"] == "Tradicional":
            md.append(
                f"| **Trad.** | `libfranka` | — | — | {r['duration_s']:.2f} | **{r['joint_rmse_mrad']:.2f}** | "
                f"**{r['ee_rmse_mm']:.2f}** | **{r['ee_p95_mm']:.2f}** | 0.000 | {r['lat_mean_us']:.1f}/{r['lat_p99_us']:.1f}/{r['lat_max_us']:.1f} | {r['crc_ok_pct']:.3f} | 0 |"
            )
            continue
        wd_s = "**Disp.**" if r["watchdog_tripped"] else "0"
        st = "*" if r["watchdog_tripped"] else ""
        lmax = f"{r['lat_max_us']:.1f}" if r["lat_max_us"] > 0 else "—"
        md.append(
            f"| {r['arch']} | `{r['precision']}` | {r['model_kb']:.2f} | {r['mem_red_pct']:+.1f}% | {r['duration_s']:.2f}{st} | "
            f"{r['joint_rmse_mrad']:.2f}{st} | {r['ee_rmse_mm']:.2f}{st} | {r['ee_p95_mm']:.2f}{st} | "
            f"{r['tau_nn_vs_master_rmse_nm']:.4f}{st} | {r['lat_mean_us']:.1f}/{r['lat_p99_us']:.1f}/{lmax} | {r['crc_ok_pct']:.3f} | {wd_s} |"
        )
    md.append("")
    md.append("*Nota: Para `A2 INT8` y `A4 INT8` se reportan las re-corridas deterministas (`performance` + `chrt -f 50`) de `Paso_6/` (`100.000%` CRC).*")
    md.append("")
    md.append("## 2. Comparativa Energética Nivel 1 (`Intel RAPL`, 500,000 ciclos, `libfranka::Model` real)")
    md.append("")
    md.append("| Arq. | Trad. (µs / µJ) | FP32 (µs / µJ) | INT8 (µs / µJ) | INT6 (µs / µJ) | INT4 (µs / µJ) | INT8 vs Trad. | INT8 vs FP32 |")
    md.append("| :--- | :---: | :---: | :---: | :---: | :---: | ---: | ---: |")
    for a in ARCH_LIST:
        ec = energy_rows[(a, "classic_libfranka")]
        ef = energy_rows[(a, "fp32")]
        e8 = energy_rows[(a, "int8")]
        e6 = energy_rows[(a, "int6")]
        e4 = energy_rows[(a, "int4")]
        md.append(
            f"| **{a}** | {float(ec['us_per_inf']):.2f} / {float(ec['delta_uj_per_inf']):.2f} | "
            f"{float(ef['us_per_inf']):.2f} / {float(ef['delta_uj_per_inf']):.2f} | "
            f"{float(e8['us_per_inf']):.2f} / {float(e8['delta_uj_per_inf']):.2f} | "
            f"{float(e6['us_per_inf']):.2f} / {float(e6['delta_uj_per_inf']):.2f} | "
            f"{float(e4['us_per_inf']):.2f} / {float(e4['delta_uj_per_inf']):.2f} | "
            f"{float(e8['vs_classic_energy_diff_pct']):+.2f}% | {float(e8['vs_fp32_energy_diff_pct']):+.2f}% |"
        )
    md.append("")
    md.append("## 3. Hallazgos Clave y Conclusiones Experimentales")
    md.append("")
    md.append("1. **`INT6` (`W6/A6/X6`) es la frontera óptima de compresión sin pérdida de estabilidad ni precisión:** Las 6 arquitecturas completaron los 168.59 s activos con `WD = 0`. **`A4 INT6` (8.92 KB, -79.4 % vs FP32)** alcanzó **7.18 mm** en EE 3D (`+0.05 mm` sobre el controlador analítico real y superior a `A4 FP32` de 43.3 KB).")
    md.append("2. **Frontera empírica de estabilidad a 4 bits (`INT4`) demostrada con Shadow vs. Lazo Cerrado:** 4 de 6 redes (`A3, A4, A9, A10`, $\\ge 128$ neuronas ocultas, 3.17–55.37 KB) completaron los 168.59 s con `WD = 0`. En cambio, **`A1 INT4` (1.46 KB)** y **`A2 INT4` (2.63 KB)** dispararon el Watchdog de forma reproducible (`t = 5.92 s` en `J1 = -5.10 Nm` y `t = 6.17 s` en `J5 = +2.50 Nm`) pese a tener `CRC = 100.000%` y **0 violaciones en modo Shadow** (`RMSE = 0.376 / 0.340 Nm`). Esto valida experimentalmente la amplificación por *closed-loop covariate shift* cuando la capacidad neuronal es insuficiente para amortiguar el ruido de cuantización de 15 niveles.")
    md.append("3. **Superación energética y temporal del control analítico real (`A1`):** El modelo analítico real `libfranka::Model` consume **`34.87 µJ/ciclo`** y **`1.15 µs/ciclo`** promedio. **`A1 INT8` (20.74 µJ, 0.86 µs)** y **`A1 INT6` (21.27 µJ, 0.86 µs)** consumen **-40.44 % y -38.92 % menos energía RAPL** y corren **1.33–1.34× más rápido** que el controlador tradicional completo, manteniendo operación estable en los 168.59 s con `0 FLOPs` en núcleo.")
    md.append("4. **Granularidad x86-64 vs. Hardware Dedicado (RTL):** En CPU x86-64 la energía de `INT8 ≈ INT6 ≈ INT4` (la unidad mínima es byte/`int32`), obteniendo el ahorro energético del salto `FP32 → Entero` (hasta **-73.3 %** en `A10` y **-54.6 %** en `A9`), mientras que `INT6` e `INT4` comprimen el almacenamiento empaquetado hasta **-80.8 %** y **-87.0 %** con paridad `0 LSB` verificada en Verilator RTL.")
    md.append("5. **Efecto de vectorización SIMD en redes someras (`A3`/`A4`):** La inclusión de `std::clamp` dentro del lazo interno de la capa 1 en el motor multi-bit impidió la vectorización SIMD en redes de una capa oculta (`A4 INT8`: `5.07 µs / 134.6 µJ` frente a `2.13 µs / 61.0 µJ` `-53.1%` en la implementación INT8 dedicada previa), lo cual se documenta explícitamente como hallazgo de microarquitectura de software.")
    md.append("6. **Cumplimiento 100 % de OE1–OE5:** Todos los objetivos técnicos y experimentales del TT2 cuentan con evidencia física, estadística, energética y RTL completa; resta únicamente la integración formal en `Documentacion/TT2/TT2.tex` (OE6).")
    md.append("")
    out_path.write_text("\n".join(md), encoding="utf-8")


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stats_out = OUT_DIR / "lab_stats"
    stats_out.mkdir(parents=True, exist_ok=True)
    indiv_out = OUT_DIR / "individual"
    indiv_out.mkdir(parents=True, exist_ok=True)

    # 1. Preservar metadatos ligeros de Paso_6/ en lab_stats/
    for pat in ("*.stats.json", "lab_energy_nivel1_completo.csv", "lab_cpu_microbench_v3_full.csv", "nn_server_runs.csv"):
        for fp in sorted(PASO6_DIR.glob(pat)):
            shutil.copy2(fp, stats_out / fp.name)

    # 2. Cargar referencias previas (OE1, OE2, INT8 v3, Nivel 1 RAPL, QAT offline)
    oe12_rows, int8v3_rows, energy_rows, qat_offline, srv_last = load_reference_tables()

    # 3. Evaluar las 14 corridas físicas de lazo cerrado de Paso_6/
    cl_traces: Dict[Tuple[str, str], dict] = {}
    run_specs = [
        ("INT8_perf", "A2", PASO6_DIR / "bench_int8_cpu_A2_s999_v3_perf.csv"),
        ("INT8_perf", "A4", PASO6_DIR / "bench_int8_cpu_A4_s999_v3_perf.csv"),
    ]
    for pr in ("INT6", "INT4"):
        for a in ARCH_LIST:
            run_specs.append((pr, a, PASO6_DIR / f"bench_{pr.lower()}_cpu_{a}_s999_v3.csv"))

    for pr, a, path in run_specs:
        print(f"[CL] Evaluando {pr:9s} {a:3s} -> {path.name}")
        tr = evaluate_closed_loop_csv(path, pr, a)
        cl_traces[(pr, a)] = tr
        plot_individual_run(tr, indiv_out / f"{pr}_{a}")

    # 4. Evaluar las 12 corridas Shadow de Paso_6/
    shadow_res: Dict[Tuple[str, str], dict] = {}
    for pr in ("INT6", "INT4"):
        for a in ARCH_LIST:
            sp = PASO6_DIR / f"shadow_{pr.lower()}_{a}_v3.csv"
            print(f"[SH] Evaluando {pr:4s} {a:3s} -> {sp.name}")
            shadow_res[(pr, a)] = evaluate_shadow_csv(sp, pr, a)

    # 5. Construir tabla maestra unificada (25 filas: Tradicional + 6×FP32 + 6×INT8 + 6×INT6 + 6×INT4)
    master_rows: List[dict] = []
    trad = oe12_rows["Tradicional (OE1)"]
    trad_row = {
        "arch": "Tradicional",
        "precision": "Tradicional",
        "hidden": "libfranka::Model",
        "params": 0,
        "model_kb": 0.0,
        "mem_red_pct": 0.0,
        "duration_s": float(trad["duration_s"]),
        "joint_rmse_mrad": float(trad["joint_rmse_mrad"]),
        "joint_max_mrad": float(trad["joint_max_mrad"]),
        "ee_rmse_mm": float(trad["ee_rmse_mm"]),
        "ee_p95_mm": float(trad["ee_p95_mm"]),
        "ee_max_mm": float(trad["ee_max_mm"]),
        "tau_nn_vs_master_rmse_nm": 0.0,
        "lat_mean_us": float(trad["lat_mean_us"]),
        "lat_p99_us": float(trad["lat_p99_us"]),
        "lat_max_us": float(trad["lat_max_us"]),
        "crc_ok_pct": float(trad["crc_ok_pct"]),
        "watchdog_tripped": False,
        "watchdog_steps": 0,
        "wd_event": None,
        "rapl_us_inf": round(float(np.mean([float(energy_rows[(a, "classic_libfranka")]["us_per_inf"]) for a in ARCH_LIST])), 3),
        "rapl_uj_inf": round(float(np.mean([float(energy_rows[(a, "classic_libfranka")]["delta_uj_per_inf"]) for a in ARCH_LIST])), 3),
        "offline_test_rmse_nm": 0.0,
    }
    for j in range(1, 8):
        trad_row[f"j{j}_rmse_mrad"] = float(trad[f"j{j}_rmse_mrad"])
    master_rows.append(trad_row)

    for a in ARCH_LIST:
        i8 = int8v3_rows[a]
        fp_kb = float(energy_rows[(a, "fp32")]["model_kb"])
        fp_lbl = next(k for k in oe12_rows if k.startswith(f"FP32 {a} "))
        fp = oe12_rows[fp_lbl]

        # FP32
        r_fp = {
            "arch": a,
            "precision": "FP32",
            "hidden": ARCH_META[a]["hidden"],
            "params": ARCH_META[a]["params"],
            "model_kb": fp_kb,
            "mem_red_pct": 0.0,
            "duration_s": float(fp["duration_s"]),
            "joint_rmse_mrad": float(fp["joint_rmse_mrad"]),
            "joint_max_mrad": float(fp["joint_max_mrad"]),
            "ee_rmse_mm": float(fp["ee_rmse_mm"]),
            "ee_p95_mm": float(fp["ee_p95_mm"]),
            "ee_max_mm": float(fp["ee_max_mm"]),
            "tau_nn_vs_master_rmse_nm": float(fp["tau_nn_vs_master_rmse_nm"]),
            "lat_mean_us": float(fp["lat_mean_us"]),
            "lat_p99_us": float(fp["lat_p99_us"]),
            "lat_max_us": float(fp["lat_max_us"]),
            "crc_ok_pct": float(fp["crc_ok_pct"]),
            "watchdog_tripped": False,
            "watchdog_steps": 0,
            "wd_event": None,
            "rapl_us_inf": float(energy_rows[(a, "fp32")]["us_per_inf"]),
            "rapl_uj_inf": float(energy_rows[(a, "fp32")]["delta_uj_per_inf"]),
            "offline_test_rmse_nm": float(i8["offline_v3_fp32_rmse_nm"]),
        }
        for j in range(1, 8):
            r_fp[f"j{j}_rmse_mrad"] = float(fp[f"j{j}_rmse_mrad"])
        master_rows.append(r_fp)

        # INT8 (usa INT8_perf para A2/A4, y Etapa 6f para A1/A3/A9/A10)
        kb8 = float(energy_rows[(a, "int8")]["model_kb"])
        if ("INT8_perf", a) in cl_traces:
            m8 = cl_traces[("INT8_perf", a)]["metrics"]
            r_8 = {
                "arch": a,
                "precision": "INT8",
                "hidden": ARCH_META[a]["hidden"],
                "params": ARCH_META[a]["params"],
                "model_kb": kb8,
                "mem_red_pct": round(-100.0 * (1.0 - kb8 / fp_kb), 2),
                "duration_s": m8["duration_s"],
                "joint_rmse_mrad": m8["joint_rmse_mrad"],
                "joint_max_mrad": m8["joint_max_mrad"],
                "ee_rmse_mm": m8["ee_rmse_mm"],
                "ee_p95_mm": m8["ee_p95_mm"],
                "ee_max_mm": m8["ee_max_mm"],
                "tau_nn_vs_master_rmse_nm": m8["tau_nn_vs_master_rmse_nm"],
                "lat_mean_us": m8["lat_mean_us"],
                "lat_p99_us": m8["lat_p99_us"],
                "lat_max_us": m8["lat_max_us"],
                "crc_ok_pct": m8["crc_ok_pct"],
                "watchdog_tripped": False,
                "watchdog_steps": 0,
                "wd_event": None,
                "rapl_us_inf": float(energy_rows[(a, "int8")]["us_per_inf"]),
                "rapl_uj_inf": float(energy_rows[(a, "int8")]["delta_uj_per_inf"]),
                "offline_test_rmse_nm": float(i8["offline_v3_int8_rmse_nm"]),
            }
            for j in range(1, 8):
                r_8[f"j{j}_rmse_mrad"] = m8[f"j{j}_rmse_mrad"]
        else:
            r_8 = {
                "arch": a,
                "precision": "INT8",
                "hidden": ARCH_META[a]["hidden"],
                "params": ARCH_META[a]["params"],
                "model_kb": kb8,
                "mem_red_pct": round(-100.0 * (1.0 - kb8 / fp_kb), 2),
                "duration_s": 168.59,
                "joint_rmse_mrad": float(i8["int8v3_joint_rmse_mrad"]),
                "joint_max_mrad": 0.0,
                "ee_rmse_mm": float(i8["int8v3_ee_rmse_mm"]),
                "ee_p95_mm": float(i8["int8v3_ee_p95_mm"]),
                "ee_max_mm": 0.0,
                "tau_nn_vs_master_rmse_nm": float(i8["int8v3_tau_rmse_nm"]),
                "lat_mean_us": float(i8["int8v3_lat_mean_us"]),
                "lat_p99_us": float(i8["int8v3_lat_p99_us"]),
                "lat_max_us": float(i8["int8v3_lat_max_us"]),
                "crc_ok_pct": float(i8["int8v3_crc_pct"]),
                "watchdog_tripped": False,
                "watchdog_steps": 0,
                "wd_event": None,
                "rapl_us_inf": float(energy_rows[(a, "int8")]["us_per_inf"]),
                "rapl_uj_inf": float(energy_rows[(a, "int8")]["delta_uj_per_inf"]),
                "offline_test_rmse_nm": float(i8["offline_v3_int8_rmse_nm"]),
            }
            for j in range(1, 8):
                r_8[f"j{j}_rmse_mrad"] = float(i8[f"int8v3_j{j}_rmse_mrad"])
        master_rows.append(r_8)

        # INT6 e INT4
        for pr in ("INT6", "INT4"):
            m = cl_traces[(pr, a)]["metrics"]
            kb = float(energy_rows[(a, pr.lower())]["model_kb"])
            r_q = {
                "arch": a,
                "precision": pr,
                "hidden": ARCH_META[a]["hidden"],
                "params": ARCH_META[a]["params"],
                "model_kb": kb,
                "mem_red_pct": round(-100.0 * (1.0 - kb / fp_kb), 2),
                "duration_s": m["duration_s"],
                "joint_rmse_mrad": m["joint_rmse_mrad"],
                "joint_max_mrad": m["joint_max_mrad"],
                "ee_rmse_mm": m["ee_rmse_mm"],
                "ee_p95_mm": m["ee_p95_mm"],
                "ee_max_mm": m["ee_max_mm"],
                "tau_nn_vs_master_rmse_nm": m["tau_nn_vs_master_rmse_nm"],
                "lat_mean_us": m["lat_mean_us"],
                "lat_p99_us": m["lat_p99_us"],
                "lat_max_us": m["lat_max_us"],
                "crc_ok_pct": m["crc_ok_pct"],
                "watchdog_tripped": m["watchdog_tripped"],
                "watchdog_steps": m["watchdog_steps"],
                "wd_event": m["wd_event"],
                "rapl_us_inf": float(energy_rows[(a, pr.lower())]["us_per_inf"]),
                "rapl_uj_inf": float(energy_rows[(a, pr.lower())]["delta_uj_per_inf"]),
                "offline_test_rmse_nm": float(qat_offline[pr][a]["int_test_rmse_nm"]),
            }
            for j in range(1, 8):
                r_q[f"j{j}_rmse_mrad"] = m[f"j{j}_rmse_mrad"]
            master_rows.append(r_q)

    # 6. Guardar CSV maestro y CSV Shadow
    csv_fields = [
        "arch", "precision", "hidden", "params", "model_kb", "mem_red_pct", "duration_s",
        "joint_rmse_mrad", "joint_max_mrad", "ee_rmse_mm", "ee_p95_mm", "ee_max_mm",
        "tau_nn_vs_master_rmse_nm", "lat_mean_us", "lat_p99_us", "lat_max_us", "crc_ok_pct",
        "watchdog_tripped", "watchdog_steps", "rapl_us_inf", "rapl_uj_inf", "offline_test_rmse_nm",
        "j1_rmse_mrad", "j2_rmse_mrad", "j3_rmse_mrad", "j4_rmse_mrad", "j5_rmse_mrad", "j6_rmse_mrad", "j7_rmse_mrad",
    ]
    with open(OUT_DIR / "master_multiprecision_tt2.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=csv_fields, extrasaction="ignore")
        wr.writeheader()
        wr.writerows(master_rows)

    sh_fields = ["precision", "arch", "samples", "shadow_rmse_nm", "shadow_max_j1_4_nm", "shadow_max_j5_7_nm", "shadow_wd_exceed"]
    with open(OUT_DIR / "shadow_int6_int4_summary.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=sh_fields, extrasaction="ignore")
        wr.writeheader()
        for pr in ("INT6", "INT4"):
            for a in ARCH_LIST:
                wr.writerow(shadow_res[(pr, a)])

    # 7. Generar las figuras maestras
    print("[PLOT] Generando figuras maestras...")
    plot_fig1_master_multiprecision(master_rows, OUT_DIR / "fig1_comparativa_maestra_multiprecision.png")
    plot_fig2_energy_rapl_level1(energy_rows, OUT_DIR / "fig2_energia_rapl_nivel1_vs_tradicional.png")
    plot_fig3_watchdog_int4_diagnosis(cl_traces, shadow_res, master_rows, OUT_DIR / "fig3_diagnostico_watchdog_int4_shadow_vs_cl.png")

    int6_traces = [cl_traces[("INT6", a)] for a in ARCH_LIST]
    plot_overlay_group_7joints(
        int6_traces,
        "Error de Seguimiento Articular e_j(t) en las 7 Articulaciones — QNN INT6 (6/6 Estables, 0 LSB)",
        OUT_DIR / "fig4a_overlay_int6_tracking_error_7joints.png",
    )
    plot_overlay_group_ee_cdf(
        int6_traces,
        "Error Cartesiano 3D y Distribución Acumulada — QNN INT6 (6/6 Estables, 1 kHz)",
        OUT_DIR / "fig4b_overlay_int6_ee_error_cdf.png",
    )

    int4_stable = [cl_traces[("INT6", "A4")]] + [cl_traces[("INT4", a)] for a in ("A3", "A4", "A9", "A10")]
    plot_overlay_group_7joints(
        int4_stable,
        "Error Articular e_j(t) — QNN INT4 Estables (A3, A4, A9, A10) vs. Referencia A4 INT6",
        OUT_DIR / "fig5a_overlay_int4_estables_tracking_error.png",
    )
    plot_overlay_group_ee_cdf(
        int4_stable,
        "Error Cartesiano 3D y CDF — QNN INT4 Estables (A3, A4, A9, A10) vs. Referencia A4 INT6",
        OUT_DIR / "fig5b_overlay_int4_estables_ee_cdf.png",
    )

    plot_fig6_juntas_y_determinismo(master_rows, int8v3_rows, cl_traces, OUT_DIR / "fig6_juntas_multiprecision_y_determinismo_rt.png")

    # 8. Generar tablas LaTeX y resumen Markdown
    write_latex_tables(master_rows, energy_rows, shadow_res, int8v3_rows, cl_traces, OUT_DIR / "tablas_latex_multiprecision_tt2.tex")
    write_summary_md(master_rows, energy_rows, shadow_res, OUT_DIR / "RESUMEN_EXPERIMENTAL_FINAL_TT2.md")
    print(f"[OK] Paquete final multiprecisión generado en: {OUT_DIR}")


if __name__ == "__main__":
    main()
