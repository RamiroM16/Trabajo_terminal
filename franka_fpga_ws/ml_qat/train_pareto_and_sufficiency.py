"""Ejecutor completo de experimentos QAT Integer-Only en GPU (RTX 4070 Ti):
  1. Estudio de Suficiencia de Datos (2, 5, 8 y ~10.5 min de entrenamiento sobre A5).
  2. Embudo Experimental de las 10 Arquitecturas (A1-A10):
       - Entrenamiento FP32 -> Calibración de activaciones -> Ajuste fino QAT Integer-Only.
       - Exportación bit-exacta a enteros (int8/uint8/int32/int16, (acc*M0)>>shift_n).
       - Validación offline sobre conjunto Test independiente (FP32 vs QAT vs Integer-Only).
       - Validación ONLINE en lazo cerrado a 1 kHz sobre MuJoCo (trayectorias Test inéditas).
       - Generación de curvas de suficiencia de datos, frontera de Pareto y tablas JSON/CSV.
"""

import argparse
import json
from pathlib import Path
import pickle
import sys
import time
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

# Añadir sim/ al path para evaluación online en lazo cerrado en MuJoCo
ML_DIR = Path(__file__).resolve().parent
WS_DIR = ML_DIR.parent
sys.path.insert(0, str(WS_DIR / "sim"))

from architectures import ARCHITECTURES, QATControllerNet
from data_utils import InputQuantizer, load_split_dataset, select_train_subset_by_duration
from panda_simulator import PandaTorqueSimulator
from quant_ops import IntegerOnlyModel


def set_seed(seed: int) -> None:
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)


def evaluate_torch_rmse(
    model: nn.Module,
    X_norm: np.ndarray,
    Y: np.ndarray,
    device: torch.device,
    batch_size: int = 8192,
) -> Tuple[float, np.ndarray]:
    """Calcula RMSE global y por articulación [Nm] en PyTorch."""
    model.eval()
    se_sum = np.zeros(7, dtype=np.float64)
    n_total = len(X_norm)
    with torch.no_grad():
        for i in range(0, n_total, batch_size):
            xb = torch.from_numpy(X_norm[i : i + batch_size]).to(device, non_blocking=True)
            pred = model(xb).cpu().numpy().astype(np.float64)
            diff = pred - Y[i : i + batch_size].astype(np.float64)
            se_sum += np.sum(diff * diff, axis=0)
    rmse_joint = np.sqrt(se_sum / n_total)
    rmse_total = float(np.sqrt(np.mean(se_sum / n_total)))
    return rmse_total, rmse_joint


def train_single_architecture(
    arch_id: str,
    X_train_raw: np.ndarray,
    Y_train: np.ndarray,
    X_val_raw: np.ndarray,
    Y_val: np.ndarray,
    X_test_raw: np.ndarray,
    Y_test: np.ndarray,
    device: torch.device,
    fp32_epochs: int = 25,
    qat_epochs: int = 20,
    batch_size: int = 2048,
    seed: int = 42,
    error_headroom: float = 2.5,
    weight_bits: int = 8,
    act_bits: int = 8,
    input_bits: int = 8,
) -> Dict:
    """Entrena una arquitectura en 2 etapas (FP32 -> QAT Integer-Only) y la exporta."""
    set_seed(seed)
    t0 = time.perf_counter()

    # Escalado ajustado EXCLUSIVAMENTE sobre train (cero data leakage) con holgura anti-saturación
    in_quant = InputQuantizer.fit(
        X_train_raw, percentile=99.9, error_headroom=error_headroom, input_bits=input_bits
    )
    X_tr = in_quant.normalize_float32(X_train_raw)
    X_va = in_quant.normalize_float32(X_val_raw)
    X_te = in_quant.normalize_float32(X_test_raw)

    # Normalización de pesos de pérdida por articulación (J5-J7 tienen torques ~6x menores que J1-J4)
    # Ponderación suave para que muñeca J5-J7 también alcance precisión fina sin descuidar J1-J4
    y_std = np.maximum(np.std(Y_train, axis=0), 0.15)
    loss_weights = torch.tensor((1.0 / y_std) / np.mean(1.0 / y_std), dtype=torch.float32, device=device)

    # Cargar tensores completos en VRAM (655k x 35 float32 ≈ 91 MB << 12 GB RTX 4070 Ti)
    X_tr_t = torch.from_numpy(X_tr).to(device)
    Y_tr_t = torch.from_numpy(Y_train).to(device)
    X_va_t = torch.from_numpy(X_va).to(device)
    Y_va_t = torch.from_numpy(Y_val).to(device)
    n_train = X_tr_t.shape[0]

    def _eval_val_rmse() -> float:
        model.eval()
        with torch.no_grad():
            pred = model(X_va_t)
            return float(torch.sqrt(torch.mean((pred - Y_va_t) ** 2)).item())

    model = QATControllerNet(
        arch_id, weight_bits=weight_bits, act_bits=act_bits, input_bits=input_bits
    ).to(device)
    # Learning rate y regularización adaptadas a capacidad (Pipeline v3.0, Sección 3.2)
    is_small = arch_id in ("A1", "A2", "A3", "A4")
    lr_fp32 = 3e-3 if is_small else 2e-3
    wd_fp32 = 1e-4 if is_small else 3e-4
    lr_qat = 4e-4
    wd_qat = 5e-5 if is_small else 1.5e-4

    # --- ETAPA 1: Convergencia en FP32 ---
    model.set_qat(False)
    opt = torch.optim.AdamW(model.parameters(), lr=lr_fp32, weight_decay=wd_fp32)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=fp32_epochs, eta_min=1e-5)

    best_fp32_val = float("inf")
    best_fp32_state = None
    for _ in range(fp32_epochs):
        model.train()
        perm = torch.randperm(n_train, device=device)
        for i in range(0, n_train, batch_size):
            idx = perm[i : i + batch_size]
            opt.zero_grad(set_to_none=True)
            pred = model(X_tr_t[idx])
            loss = torch.mean(loss_weights * (pred - Y_tr_t[idx]) ** 2)
            loss.backward()
            opt.step()
        sched.step()

        val_rmse = _eval_val_rmse()
        if val_rmse < best_fp32_val:
            best_fp32_val = val_rmse
            best_fp32_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

    model.load_state_dict(best_fp32_state)
    fp32_test_rmse, fp32_test_joint = evaluate_torch_rmse(model, X_te, Y_test, device)

    # --- ETAPA 2: Calibración de activaciones + Ajuste fino QAT Integer-Only ---
    calib_idx = torch.linspace(0, n_train - 1, min(65536, n_train), dtype=torch.long, device=device)
    model.calibrate_activations(X_tr_t[calib_idx], percentile=99.95)
    model.set_qat(True)

    opt_qat = torch.optim.AdamW(model.parameters(), lr=lr_qat, weight_decay=wd_qat)
    sched_qat = torch.optim.lr_scheduler.CosineAnnealingLR(opt_qat, T_max=qat_epochs, eta_min=1e-5)

    best_qat_val = float("inf")
    best_qat_state = None
    for _ in range(qat_epochs):
        model.train()
        perm = torch.randperm(n_train, device=device)
        for i in range(0, n_train, batch_size):
            idx = perm[i : i + batch_size]
            opt_qat.zero_grad(set_to_none=True)
            pred = model(X_tr_t[idx])
            loss = torch.mean(loss_weights * (pred - Y_tr_t[idx]) ** 2)
            loss.backward()
            opt_qat.step()
        sched_qat.step()

        val_rmse = _eval_val_rmse()
        if val_rmse < best_qat_val:
            best_qat_val = val_rmse
            best_qat_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

    model.load_state_dict(best_qat_state)
    qat_test_rmse, qat_test_joint = evaluate_torch_rmse(model, X_te, Y_test, device)

    # --- ETAPA 3: Exportación pura a enteros (int8/uint8/int32/int16) y validación bit-exact ---
    int_model = model.export_integer_only()
    q_in_test = in_quant.quantize_int8(X_test_raw)
    pred_int_nm = int_model.predict_torques_nm(q_in_test)
    diff_int = pred_int_nm - Y_test.astype(np.float64)
    int_test_joint = np.sqrt(np.mean(diff_int ** 2, axis=0))
    int_test_rmse = float(np.sqrt(np.mean(diff_int ** 2)))

    # Evaluar también RMSE en Train (muestreo 1 de cada 4) para medir brecha de generalización
    q_in_tr_sub = in_quant.quantize_int8(X_train_raw[::4])
    pred_int_tr = int_model.predict_torques_nm(q_in_tr_sub)
    int_train_rmse = float(np.sqrt(np.mean((pred_int_tr - Y_train[::4].astype(np.float64)) ** 2)))

    # Comparación directa PyTorch QAT (con exactamente los mismos enteros de entrada) vs IntegerOnlyModel
    with torch.no_grad():
        x_int_as_float = (q_in_test.astype(np.float32) / float(in_quant.q_max))
        preds_qat_exact = []
        for i in range(0, len(x_int_as_float), 8192):
            xb = torch.from_numpy(x_int_as_float[i : i + 8192]).to(device)
            preds_qat_exact.append(model(xb).cpu().numpy())
        pred_qat_nm = np.vstack(preds_qat_exact).astype(np.float64)
    parity_rmse_nm = float(np.sqrt(np.mean((pred_int_nm - pred_qat_nm) ** 2)))

    elapsed = time.perf_counter() - t0
    return {
        "arch_id": arch_id,
        "train_time_s": elapsed,
        "fp32_val_rmse_nm": best_fp32_val,
        "fp32_test_rmse_nm": fp32_test_rmse,
        "fp32_test_joint_nm": fp32_test_joint,
        "qat_val_rmse_nm": best_qat_val,
        "qat_test_rmse_nm": qat_test_rmse,
        "qat_test_joint_nm": qat_test_joint,
        "int_train_rmse_nm": int_train_rmse,
        "int_test_rmse_nm": int_test_rmse,
        "int_test_joint_nm": int_test_joint,
        "qat_vs_int_parity_rmse_nm": parity_rmse_nm,
        "torch_model": model,
        "int_model": int_model,
        "in_quant": in_quant,
    }


def evaluate_closed_loop_mujoco(
    int_model: IntegerOnlyModel,
    in_quant: InputQuantizer,
    test_segments: List,
    sim: PandaTorqueSimulator,
) -> Dict[str, float]:
    """Evalúa el controlador 100% entero (emulando la FPGA bit a bit) en lazo
    cerrado a 1 kHz sobre MuJoCo usando las trayectorias de prueba inéditas.
    """
    def fpga_controller(q, dq, e, de, ddq_d):
        x = np.concatenate([q, dq, e, de, ddq_d])
        q_in = in_quant.quantize_int8(x)
        return int_model.predict_torques_nm(q_in)

    all_e = []
    max_err = 0.0
    max_rate = 0.0
    collisions = 0
    min_z = float("inf")
    unstable = False

    for seg in test_segments:
        res = sim.run_segment(
            seg,
            controller_fn=fpga_controller,
            apply_perturbation=False,
            reset_state=True,
        )
        all_e.append(res.e)
        max_err = max(max_err, res.max_abs_err_rad)
        max_rate = max(max_rate, res.max_torque_rate_nms)
        collisions += res.collision_steps
        min_z = min(min_z, res.min_flange_z)
        if res.max_abs_err_rad > 0.50 or not np.all(np.isfinite(res.e)):
            unstable = True

    e_cat = np.vstack(all_e)
    cl_rmse_rad = float(np.sqrt(np.mean(e_cat ** 2)))
    return {
        "cl_rmse_mrad": cl_rmse_rad * 1e3,
        "cl_max_err_mrad": max_err * 1e3,
        "cl_max_torque_rate_nms": max_rate,
        "cl_collisions": int(collisions),
        "cl_min_flange_z_m": min_z,
        "cl_stable": not unstable,
    }


def plot_data_sufficiency(df_suf: pd.DataFrame, out_path: Path, has_closed_loop: bool = True) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.6))
    subtitle = "Dataset Real Franka Panda" if not has_closed_loop else "Simulación MuJoCo 1 kHz"
    fig.suptitle(f"Estudio de Suficiencia de Datos — {subtitle} (A5: 128→64, QAT Integer-Only)", fontweight="bold")

    mins = df_suf["train_minutes"].values
    axes[0].plot(mins, df_suf["fp32_test_rmse_nm"], "o--", color="#64748B", label="FP32 (Test Offline)", linewidth=1.8)
    axes[0].plot(mins, df_suf["int_test_rmse_nm"], "s-", color="#2563EB", label="Integer-Only INT8 (Test Offline)", linewidth=2.2)
    axes[0].set_xlabel("Duración de entrenamiento [min @ 1 kHz]")
    axes[0].set_ylabel("RMSE de Par en Test [Nm]")
    axes[0].set_title("Error Offline de Par vs. Tamaño de Dataset")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    if has_closed_loop:
        axes[1].plot(mins, df_suf["cl_rmse_mrad"], "D-", color="#D97706", linewidth=2.2, label="Lazo Cerrado MuJoCo 1 kHz (INT8)")
        axes[1].set_ylabel("RMSE de Seguimiento Articular [mrad]")
        axes[1].set_title("Error en Lazo Cerrado (Trayectorias Test Inéditas)")
    else:
        axes[1].plot(mins, df_suf["int_train_rmse_nm"], "o--", color="#0F766E", linewidth=1.8, label="Train INT8 [Nm]")
        axes[1].plot(mins, df_suf["int_test_rmse_nm"], "s-", color="#D97706", linewidth=2.2, label="Test INT8 [Nm]")
        axes[1].set_ylabel("RMSE de Par [Nm]")
        axes[1].set_title("Brecha de Generalización (Train vs. Test Real)")
    axes[1].set_xlabel("Duración de entrenamiento [min @ 1 kHz]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def plot_pareto_funnel(
    df: pd.DataFrame,
    out_path: Path,
    has_closed_loop: bool = True,
    q_label: str = "INT8",
) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.2))
    src_lbl = "Dataset Real Franka Panda 7 GDL" if not has_closed_loop else "Franka Panda 7 GDL (Simulación 1 kHz)"
    fig.suptitle(f"Embudo Experimental de 10 Arquitecturas QAT Integer-Only ({q_label}) — {src_lbl}", fontweight="bold")

    fam_colors = {
        "1. Ultraligera": "#0EA5E9",
        "2. Somera Ancha": "#10B981",
        "3. Piramidal Balanceada": "#2563EB",
        "4. Profunda": "#8B5CF6",
        "5. Residual (ResMLP)": "#F59E0B",
        "5. Alta Capacidad": "#EF4444",
    }

    # Panel 1: Offline Torque RMSE (Integer-Only) vs BRAM KB
    for _, row in df.iterrows():
        c = fam_colors.get(row["family"], "#334155")
        axes[0].scatter(row["bram_kb"], row["int_test_rmse_nm"], s=95, color=c, edgecolor="black", zorder=3)
        axes[0].annotate(row["arch_id"], (row["bram_kb"], row["int_test_rmse_nm"]), xytext=(5, 4), textcoords="offset points", fontsize=9, fontweight="bold")

    # Trazar frontera de Pareto (menor BRAM y menor RMSE)
    pareto_pts = []
    best_y = float("inf")
    for _, row in df.sort_values("bram_kb").iterrows():
        if row["int_test_rmse_nm"] < best_y:
            best_y = row["int_test_rmse_nm"]
            pareto_pts.append((row["bram_kb"], row["int_test_rmse_nm"]))
    if pareto_pts:
        px, py = zip(*pareto_pts)
        axes[0].plot(px, py, "--", color="#1E293B", alpha=0.75, linewidth=1.6, label="Frontera de Pareto")

    axes[0].set_xscale("log")
    axes[0].set_xlabel(f"Memoria BRAM exacta (pesos {q_label} + sesgos INT32) [KB, escala log]")
    axes[0].set_ylabel(f"RMSE de Par en Test (Integer-Only {q_label}) [Nm]")
    axes[0].set_title("Precisión Offline vs. Huella en BRAM")
    axes[0].grid(True, which="both", alpha=0.3)
    axes[0].legend()

    # Panel 2: Closed-Loop Tracking RMSE (o Offline INT8 RMSE en dataset real) vs Latencia FPGA
    for _, row in df.iterrows():
        c = fam_colors.get(row["family"], "#334155")
        lat_us = row["cycles_p16"] / 100.0  # a 100 MHz
        y_val = row["cl_rmse_mrad"] if has_closed_loop else row["int_test_rmse_nm"]
        axes[1].scatter(lat_us, y_val, s=95, color=c, edgecolor="black", zorder=3, label=row["family"])
        axes[1].annotate(row["arch_id"], (lat_us, y_val), xytext=(5, 4), textcoords="offset points", fontsize=9, fontweight="bold")

    handles, labels = axes[1].get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    axes[1].legend(by_label.values(), by_label.keys(), fontsize=8, loc="upper right")
    axes[1].set_xscale("log")
    axes[1].set_xlabel("Latencia estimada en FPGA (P=16 MACs @ 100 MHz) [µs, escala log]")
    if has_closed_loop:
        axes[1].set_ylabel("RMSE en Lazo Cerrado MuJoCo 1 kHz [mrad]")
        axes[1].set_title("Seguimiento en Lazo Cerrado vs. Latencia FPGA")
    else:
        axes[1].set_ylabel(f"RMSE de Par en Test Real ({q_label}) [Nm]")
        axes[1].set_title(f"Error de Par Real ({q_label}) vs. Latencia FPGA")
    axes[1].grid(True, which="both", alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Estudio de suficiencia de datos y embudo Pareto QAT A1-A10.")
    parser.add_argument("--dataset", type=str, default="franka_fpga_ws/data/panda_sim_15min.npz")
    parser.add_argument("--test-pkl", type=str, default="", help="Opcional: segmentos Test MuJoCo para lazo cerrado.")
    parser.add_argument("--skip-closed-loop", action="store_true", help="Omitir evaluación en MuJoCo (ej. dataset físico real).")
    parser.add_argument("--out-dir", type=str, default="franka_fpga_ws/ml_qat/results")
    parser.add_argument("--fp32-epochs", type=int, default=60)
    parser.add_argument("--qat-epochs", type=int, default=40)
    parser.add_argument("--batch-size", type=int, default=4096)
    parser.add_argument("--max-cl-test", type=int, default=8, help="Máximo de trayectorias Test a correr en lazo cerrado.")
    parser.add_argument("--error-headroom", type=float, default=2.5, help="Factor de holgura en canales e/de del InputQuantizer.")
    parser.add_argument("--weight-bits", type=int, default=8, help="Ancho de bit simétrico para pesos (ej. 8=INT8, 6=INT6, 4=INT4).")
    parser.add_argument("--act-bits", type=int, default=8, help="Ancho de bit sin signo para activaciones ocultas post-ReLU (ej. 8, 6, 4).")
    parser.add_argument("--input-bits", type=int, default=8, help="Ancho de bit simétrico para las 35 entradas cinemáticas (ej. 8, 6, 4).")
    parser.add_argument("--archs", nargs="+", default=None, help="Subconjunto opcional de arquitecturas (default: A1..A10).")
    parser.add_argument("--skip-sufficiency", action="store_true", help="Omitir estudio de suficiencia y entrenar solo Pareto A1-A10.")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    q_label = f"INT{args.weight_bits}"

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Dispositivo de entrenamiento: {device} ({torch.cuda.get_device_name(0) if device.type == 'cuda' else 'CPU'})")

    out_dir = Path(args.out_dir)
    art_dir = out_dir / "artifacts"
    out_dir.mkdir(parents=True, exist_ok=True)
    art_dir.mkdir(parents=True, exist_ok=True)

    data = load_split_dataset(Path(args.dataset))
    has_closed_loop = (not args.skip_closed_loop) and bool(args.test_pkl) and Path(args.test_pkl).exists()
    test_segments = []
    sim = None
    if has_closed_loop:
        with open(args.test_pkl, "rb") as f:
            all_test_segments = pickle.load(f)
        poly_t = [s for s in all_test_segments if s.traj_type == "poly7"]
        four_t = [s for s in all_test_segments if s.traj_type == "fourier"]
        half_k = max(1, args.max_cl_test // 2)
        test_segments = poly_t[:half_k] + four_t[:half_k]
        sim = PandaTorqueSimulator()

    val_mask = data["split"] == 1
    test_mask = data["split"] == 2
    train_full_mask = data["split"] == 0

    X_val, Y_val = data["X"][val_mask], data["Y"][val_mask]
    X_test, Y_test = data["X"][test_mask], data["Y"][test_mask]

    full_train_min = float(np.sum(train_full_mask)) / 60000.0
    cl_msg = f"{len(test_segments)} tray. lazo cerrado MuJoCo" if has_closed_loop else "modo dataset físico (offline puro)"
    print(
        f"Dataset cargado | Train: {np.sum(train_full_mask):,} ({full_train_min:.2f} min) | "
        f"Val: {np.sum(val_mask):,} | Test: {np.sum(test_mask):,} ({cl_msg})"
    )

    # =========================================================================
    # ESTUDIO 1: SUFICIENCIA DE DATOS (sobre arquitectura central A5)
    # =========================================================================
    suf_rows = []
    if not args.skip_sufficiency:
        print("\n=== ESTUDIO 1: SUFICIENCIA DE DATOS (Arquitectura A5: 128->64) ===")
        cand_targets = [2.0, 4.0, 6.5, 9.5, 16.0]
        suf_targets = [m for m in cand_targets if m < full_train_min - 1.2] + [full_train_min]
        for t_min in suf_targets:
            sub_mask = select_train_subset_by_duration(data, target_minutes=t_min, seed=args.seed)
            actual_min = float(np.sum(sub_mask)) / 60000.0
            n_tids = len(np.unique(data["trajectory_id"][sub_mask]))
            res = train_single_architecture(
                arch_id="A5",
                X_train_raw=data["X"][sub_mask],
                Y_train=data["Y"][sub_mask],
                X_val_raw=X_val,
                Y_val=Y_val,
                X_test_raw=X_test,
                Y_test=Y_test,
                device=device,
                fp32_epochs=args.fp32_epochs,
                qat_epochs=args.qat_epochs,
                batch_size=args.batch_size,
                seed=args.seed,
                error_headroom=args.error_headroom,
                weight_bits=args.weight_bits,
                act_bits=args.act_bits,
                input_bits=args.input_bits,
            )
            cl = evaluate_closed_loop_mujoco(res["int_model"], res["in_quant"], test_segments, sim) if has_closed_loop else {
                "cl_rmse_mrad": float("nan"), "cl_max_err_mrad": float("nan"), "cl_collisions": 0
            }
            row = {
                "train_minutes": round(actual_min, 2),
                "train_samples": int(np.sum(sub_mask)),
                "train_trajectories": int(n_tids),
                "int_train_rmse_nm": round(res["int_train_rmse_nm"], 5),
                "fp32_test_rmse_nm": round(res["fp32_test_rmse_nm"], 5),
                "qat_test_rmse_nm": round(res["qat_test_rmse_nm"], 5),
                "int_test_rmse_nm": round(res["int_test_rmse_nm"], 5),
                "cl_rmse_mrad": round(cl["cl_rmse_mrad"], 3) if has_closed_loop else None,
                "cl_max_err_mrad": round(cl["cl_max_err_mrad"], 2) if has_closed_loop else None,
                "cl_collisions": cl["cl_collisions"] if has_closed_loop else None,
            }
            suf_rows.append(row)
            cl_str = f" | Lazo Cerrado={row['cl_rmse_mrad']:.2f} mrad (max={row['cl_max_err_mrad']:.2f}, col={cl['cl_collisions']})" if has_closed_loop else ""
            print(
                f"  {actual_min:5.2f} min ({n_tids:2d} tray, {row['train_samples']:9,d} m) | "
                f"Tr={row['int_train_rmse_nm']:.4f} | FP32={row['fp32_test_rmse_nm']:.4f} | "
                f"INT8={row['int_test_rmse_nm']:.4f} Nm{cl_str}"
            )

        df_suf = pd.DataFrame(suf_rows)
        df_suf.to_csv(out_dir / "data_sufficiency.csv", index=False)
        plot_data_sufficiency(df_suf, out_dir / "data_sufficiency_curve.png", has_closed_loop=has_closed_loop)

    # =========================================================================
    # ESTUDIO 2: EMBUDO PARETO DE LAS 10 ARQUITECTURAS (A1-A10)
    # =========================================================================
    print(f"\n=== ESTUDIO 2: EMBUDO PARETO QAT INTEGER-ONLY {q_label} (W{args.weight_bits}/A{args.act_bits}/X{args.input_bits}) ===")
    X_train_full, Y_train_full = data["X"][train_full_mask], data["Y"][train_full_mask]

    selected_archs = args.archs if args.archs else list(ARCHITECTURES.keys())
    pareto_rows = []
    for aid in selected_archs:
        spec = ARCHITECTURES[aid]
        res = train_single_architecture(
            arch_id=aid,
            X_train_raw=X_train_full,
            Y_train=Y_train_full,
            X_val_raw=X_val,
            Y_val=Y_val,
            X_test_raw=X_test,
            Y_test=Y_test,
            device=device,
            fp32_epochs=args.fp32_epochs,
            qat_epochs=args.qat_epochs,
            batch_size=args.batch_size,
            seed=args.seed,
            error_headroom=args.error_headroom,
            weight_bits=args.weight_bits,
            act_bits=args.act_bits,
            input_bits=args.input_bits,
        )
        cl = evaluate_closed_loop_mujoco(res["int_model"], res["in_quant"], test_segments, sim) if has_closed_loop else {
            "cl_rmse_mrad": None, "cl_max_err_mrad": None, "cl_max_torque_rate_nms": None, "cl_collisions": None, "cl_stable": None
        }

        # Guardar artefactos enteros exactos y cuantizador de entrada
        res["int_model"].save_npz(art_dir / f"{aid}_integer_only.npz")
        res["in_quant"].save_npz(art_dir / "input_quantizer.npz")
        torch.save(res["torch_model"].state_dict(), art_dir / f"{aid}_qat.pt")

        mem = res["int_model"].memory_breakdown_bytes()
        gap = res["int_test_rmse_nm"] / max(res["int_train_rmse_nm"], 1e-6)
        row = {
            "arch_id": aid,
            "family": spec.family,
            "hidden": "->".join(str(x) for x in spec.hidden_dims) + (" (skip)" if spec.is_residual else ""),
            "params": spec.total_params,
            "weight_bits": args.weight_bits,
            "act_bits": args.act_bits,
            "input_bits": args.input_bits,
            "weights_int8": spec.total_weights,
            "biases_int32": spec.total_biases,
            "bram_kb": round(mem["total_bram_bytes"] / 1024.0, 2),
            "macs": spec.total_macs,
            "cycles_p16": spec.est_fpga_cycles(16),
            "est_us_100mhz_p16": round(spec.est_fpga_cycles(16) / 100.0, 2),
            "int_train_rmse_nm": round(res["int_train_rmse_nm"], 5),
            "fp32_test_rmse_nm": round(res["fp32_test_rmse_nm"], 5),
            "qat_test_rmse_nm": round(res["qat_test_rmse_nm"], 5),
            "int_test_rmse_nm": round(res["int_test_rmse_nm"], 5),
            "overfit_gap": round(gap, 2),
            "parity_rmse_nm": round(res["qat_vs_int_parity_rmse_nm"], 6),
            "cl_rmse_mrad": round(cl["cl_rmse_mrad"], 3) if has_closed_loop else None,
            "cl_max_err_mrad": round(cl["cl_max_err_mrad"], 2) if has_closed_loop else None,
            "cl_max_rate_nms": round(cl["cl_max_torque_rate_nms"], 2) if has_closed_loop else None,
            "cl_collisions": cl["cl_collisions"],
            "cl_stable": cl["cl_stable"],
            "train_s": round(res["train_time_s"], 1),
        }
        for j_idx in range(7):
            row[f"int_test_j{j_idx+1}_nm"] = round(float(res["int_test_joint_nm"][j_idx]), 5)
        pareto_rows.append(row)
        cl_str = f" | Lazo Cerrado={row['cl_rmse_mrad']:5.2f} mrad (max={row['cl_max_err_mrad']:5.2f}, col={cl['cl_collisions']})" if has_closed_loop else ""
        print(
            f"  {aid:3s} ({row['hidden']:16s}) | BRAM={row['bram_kb']:6.2f} KB | "
            f"Tr={row['int_train_rmse_nm']:.4f} | FP32={row['fp32_test_rmse_nm']:.4f} -> "
            f"{q_label}={row['int_test_rmse_nm']:.4f} Nm (gap={row['overfit_gap']:.2f}x, par={row['parity_rmse_nm']:.5f}){cl_str} | "
            f"{row['train_s']:4.1f}s"
        )

    df_pareto = pd.DataFrame(pareto_rows)
    df_pareto.to_csv(out_dir / "pareto_10_architectures.csv", index=False)
    plot_pareto_funnel(df_pareto, out_dir / "pareto_10_architectures.png", has_closed_loop=has_closed_loop, q_label=q_label)

    # Identificar automáticamente la Frontera de Pareto (menor BRAM y menor RMSE)
    pareto_ids = []
    best_rmse = float("inf")
    for _, r in df_pareto.sort_values("bram_kb").iterrows():
        if r["int_test_rmse_nm"] < best_rmse:
            best_rmse = r["int_test_rmse_nm"]
            pareto_ids.append(r["arch_id"])

    summary = {
        "pareto_frontier_ids": pareto_ids,
        "data_sufficiency": suf_rows,
        "architectures": pareto_rows,
    }
    (out_dir / "summary_report.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"\nFrontera de Pareto (BRAM vs {q_label} RMSE): {pareto_ids}")
    print(f"Resultados y gráficas guardados en: {out_dir}")


if __name__ == "__main__":
    main()
