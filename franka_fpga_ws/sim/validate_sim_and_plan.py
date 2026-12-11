"""Script de validación integral de la simulación MuJoCo a 1 kHz y generación
de dataset híbrido (60% Séptico + 40% Fourier) para el Franka Emika Panda.

Verifica:
  1. Separación exacta entre g(q) y tau_maestro (reposo -> tau_maestro == 0 Nm).
  2. Cumplimiento 100% de restricciones geométricas (z_flange > 0.15 m, r > 0.20 m),
     límites asimétricos de J4/J6 y cero colisiones.
  3. Límite estricto de derivada de torque (<= 1000 Nm/s).
  4. Exportación de dataset CSV etiquetado por trajectory_id y gráficas de diagnóstico.
"""

import argparse
from pathlib import Path
import time
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from panda_config import (
    DT,
    INPUT_COLUMNS,
    MIN_FLANGE_Z,
    MIN_RADIAL_DIST,
    N_JOINTS,
    Q_SAFE_MAX,
    Q_SAFE_MIN,
    REF_COLUMNS,
    SAFE_CENTER_POSTURES,
    TARGET_COLUMNS,
    TAU_MAX,
)
from panda_simulator import PandaTorqueSimulator
from trajectory_generator import HybridTrajectoryPlanner


def verify_gravity_separation(sim: PandaTorqueSimulator) -> float:
    """Prueba unitaria: en reposo exacto con e=0, de=0, ddq_d=0, tau_maestro debe ser 0."""
    max_residual = 0.0
    for q0 in SAFE_CENTER_POSTURES:
        sim.reset(q0)
        tau_m, g = sim.compute_master_torque(
            q=q0,
            dq=np.zeros(N_JOINTS),
            q_d=q0,
            dq_d=np.zeros(N_JOINTS),
            ddq_d=np.zeros(N_JOINTS),
            kp=np.full(N_JOINTS, 100.0),
            kd=np.full(N_JOINTS, 20.0),
        )
        assert np.linalg.norm(g) > 1.0, "g(q) no debe ser nulo en postura real."
        max_residual = max(max_residual, float(np.max(np.abs(tau_m))))
    return max_residual


def save_diagnostics(results, out_dir: Path) -> None:
    """Genera gráficas de diagnóstico para validar trayectorias, errores y pares."""
    out_dir.mkdir(parents=True, exist_ok=True)

    # Elegir un ejemplo poly7 y un ejemplo fourier (preferiblemente con excitación)
    poly_ex = next((r for r in results if r.traj_type == "poly7" and r.excited_error), results[0])
    four_ex = next((r for r in results if r.traj_type == "fourier"), results[-1])

    for name, res in [("ejemplo_poly7", poly_ex), ("ejemplo_fourier", four_ex)]:
        t = np.arange(res.n_steps) * DT
        fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
        fig.suptitle(
            f"Validación MuJoCo 1 kHz — ID {res.trajectory_id} ({res.traj_type}, "
            f"excitación={res.excited_error}) | RMSE={res.rmse_total_rad*1e3:.2f} mrad",
            fontsize=11,
            fontweight="bold",
        )

        for j in range(N_JOINTS):
            axes[0].plot(t, res.q[:, j], label=f"J{j+1}", linewidth=1.1)
            axes[0].plot(t, res.q_d[:, j], linestyle="--", alpha=0.45, linewidth=0.9)
        axes[0].set_ylabel("Posición q [rad]")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(ncol=7, fontsize=8, loc="upper right")

        for j in range(N_JOINTS):
            axes[1].plot(t, res.e[:, j] * 1e3, label=f"e{j+1}", linewidth=1.0)
        axes[1].set_ylabel("Error e [mrad]")
        axes[1].grid(True, alpha=0.3)

        for j in range(N_JOINTS):
            axes[2].plot(t, res.tau_maestro[:, j], label=f"J{j+1}", linewidth=1.0)
        axes[2].set_ylabel("tau_maestro [Nm]\n(sin g(q))")
        axes[2].set_xlabel("Tiempo [s]")
        axes[2].grid(True, alpha=0.3)

        fig.tight_layout()
        fig.savefig(out_dir / f"{name}.png", dpi=150)
        plt.close(fig)

    # Distribución de cobertura articular frente a límites seguros
    all_q = np.vstack([r.q for r in results])
    all_tau = np.vstack([r.tau_maestro for r in results])

    fig, axes = plt.subplots(2, 1, figsize=(11, 6.5))
    fig.suptitle("Cobertura del Dataset Simulado (Franka Panda 7 GDL @ 1 kHz)", fontweight="bold")
    idx = np.arange(1, N_JOINTS + 1)

    q_min_obs = np.min(all_q, axis=0)
    q_max_obs = np.max(all_q, axis=0)
    axes[0].vlines(idx, Q_SAFE_MIN, Q_SAFE_MAX, color="#94A3B8", linewidth=10, alpha=0.5, label="Rango seguro permitido")
    axes[0].vlines(idx, q_min_obs, q_max_obs, color="#2563EB", linewidth=4, label="Rango cubierto en simulación")
    axes[0].axhline(0.0, color="black", linestyle=":", linewidth=0.8)
    axes[0].set_xticks(idx)
    axes[0].set_xticklabels([f"J{i}" for i in idx])
    axes[0].set_ylabel("Ángulo articular [rad]")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right")

    tau_min_obs = np.min(all_tau, axis=0)
    tau_max_obs = np.max(all_tau, axis=0)
    axes[1].vlines(idx, -TAU_MAX, TAU_MAX, color="#CBD5E1", linewidth=10, alpha=0.5, label="Límite físico Panda (±87 / ±12 Nm)")
    axes[1].vlines(idx, tau_min_obs, tau_max_obs, color="#D97706", linewidth=4, label="tau_maestro observado (sin g(q))")
    axes[1].axhline(0.0, color="black", linestyle=":", linewidth=0.8)
    axes[1].set_xticks(idx)
    axes[1].set_xticklabels([f"J{i}" for i in idx])
    axes[1].set_ylabel("Par sin gravedad [Nm]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(out_dir / "cobertura_dataset_panda.png", dpi=150)
    plt.close(fig)


def export_dataset_csv(results, csv_path: Path) -> None:
    """Exporta las trayectorias en formato tabular limpio etiquetado por trajectory_id."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    frames = []
    for res in results:
        X = np.hstack([res.q, res.dq, res.e, res.de, res.ddq_d])
        Y = res.tau_maestro
        R = np.hstack([res.q_d, res.dq_d])
        data_mat = np.hstack([X, Y, R])
        cols = INPUT_COLUMNS + TARGET_COLUMNS + REF_COLUMNS
        df = pd.DataFrame(data_mat.astype(np.float32), columns=cols)
        df.insert(0, "excited_error", int(res.excited_error))
        df.insert(0, "traj_type", res.traj_type)
        df.insert(0, "trajectory_id", res.trajectory_id)
        frames.append(df)

    full_df = pd.concat(frames, ignore_index=True)
    full_df.to_csv(csv_path, index=False)


def verify_startup_homing(sim: PandaTorqueSimulator, planner: HybridTrajectoryPlanner) -> None:
    """Prueba unitaria de validación única de arranque desde postura arbitraria y postura insegura."""
    # 1. Postura arbitraria válida (incluso con J1=2.25 rad, fuera de Q_SAFE=2.0 pero dentro de Q_MECH=2.897)
    q_arbitrary = np.array([2.25, -0.50, -0.40, -2.10, 0.60, 1.80, -1.00], dtype=np.float64)
    homing_seg = planner.validate_and_plan_homing(q_arbitrary)
    assert homing_seg is not None and homing_seg.traj_type == "homing"
    res = sim.run_continuous_campaign([homing_seg])[0]
    assert res.collision_steps == 0, "Colisión inesperada durante homing!"
    assert res.max_torque_rate_nms <= 1000.0, "Exceso de derivada de torque en homing!"
    print(
        f"[CHECK 2] Homing automático desde postura arbitraria (J1=2.25 rad): "
        f"duración={len(homing_seg.t)*DT:.1f} s, max|d_tau/dt|={res.max_torque_rate_nms:.2f} Nm/s, "
        f"colisiones={res.collision_steps}, RMSE={res.rmse_total_rad*1e3:.3f} mrad"
    )

    # 2. Postura insegura (cerca del tope mecánico de J4 = -0.070 rad) debe abortarse antes de aplicar par
    q_unsafe = np.array([0.0, 1.50, 0.0, -0.08, 0.0, 0.10, 0.0], dtype=np.float64)
    rejected = False
    try:
        planner.validate_and_plan_homing(q_unsafe)
    except ValueError:
        rejected = True
    assert rejected, "Una postura inicial insegura DEBE ser rechazada antes de activar control!"
    print("[CHECK 3] Rechazo seguro de postura inicial inválida (cerca de tope/mesa): OK")


def main():
    parser = argparse.ArgumentParser(description="Validación y generación de dataset Franka Panda 1 kHz.")
    parser.add_argument("--duration", type=float, default=120.0, help="Duración total deseada [s] (ej. 120 o 900).")
    parser.add_argument("--seed", type=int, default=42, help="Semilla aleatoria reproducible.")
    parser.add_argument("--export-csv", type=str, default="", help="Ruta opcional para guardar el dataset CSV.")
    parser.add_argument("--diag-dir", type=str, default="franka_fpga_ws/sim/diagnostics", help="Carpeta de gráficas.")
    args = parser.parse_args()

    t0 = time.perf_counter()
    sim = PandaTorqueSimulator()
    grav_res = verify_gravity_separation(sim)
    print(f"[CHECK 1] Separación exacta de g(q): residuo máximo en reposo = {grav_res:.2e} Nm")
    assert grav_res < 1e-10, "Error en separación de gravedad!"

    planner = HybridTrajectoryPlanner(seed=args.seed)
    verify_startup_homing(sim, planner)
    segments = planner.generate_campaign(total_duration_sec=args.duration)

    n_poly = sum(1 for s in segments if s.traj_type == "poly7")
    n_four = sum(1 for s in segments if s.traj_type == "fourier")
    n_tran = sum(1 for s in segments if s.traj_type == "transition")
    sec_poly = sum(len(s.t) * DT for s in segments if s.traj_type == "poly7")
    sec_four = sum(len(s.t) * DT for s in segments if s.traj_type == "fourier")
    sec_tran = sum(len(s.t) * DT for s in segments if s.traj_type == "transition")
    active_sec = sec_poly + sec_four
    total_sec = active_sec + sec_tran
    print(
        f"[PLAN] {len(segments)} segmentos continuos ({total_sec:.1f} s = {int(round(total_sec*1000)):,} muestras @ 1 kHz) | "
        f"Poly7: {n_poly} ({100*sec_poly/active_sec:.1f}%), Fourier: {n_four} ({100*sec_four/active_sec:.1f}%), "
        f"Transiciones suaves: {n_tran} ({sec_tran:.1f} s) | "
        f"Waypoints rechazados por filtro anticolisión: {planner.rejected_samples}"
    )

    results = sim.run_continuous_campaign(segments)
    elapsed = time.perf_counter() - t0

    # Verificar continuidad física real en las fronteras entre segmentos
    max_boundary_jump_q = max(
        float(np.max(np.abs(results[i + 1].q[0] - results[i].q[-1])))
        for i in range(len(results) - 1)
    ) if len(results) > 1 else 0.0
    max_boundary_tau_rate = max(
        float(np.max(np.abs(results[i + 1].tau_maestro[0] - results[i].tau_maestro[-1])) / DT)
        for i in range(len(results) - 1)
    ) if len(results) > 1 else 0.0

    # Resumen global de validación
    total_collisions = sum(r.collision_steps for r in results)
    total_rate_clips = sum(r.rate_clipped_steps for r in results)
    min_z_global = min(r.min_flange_z for r in results)
    min_r_global = min(r.min_flange_r for r in results)
    max_rate_global = max(max(r.max_torque_rate_nms for r in results), max_boundary_tau_rate)
    all_e = np.vstack([r.e for r in results])
    all_tau = np.vstack([r.tau_maestro for r in results])
    rmse_nom = np.sqrt(np.mean(np.vstack([r.e for r in results if not r.excited_error]) ** 2))
    rmse_exc = np.sqrt(np.mean(np.vstack([r.e for r in results if r.excited_error]) ** 2)) if any(r.excited_error for r in results) else 0.0

    print("\n=== RESUMEN DE VALIDACIÓN FÍSICA CONTINUA (MuJoCo 1 kHz) ===")
    print(f"Tiempo de cómputo simulación : {elapsed:.2f} s ({total_sec/elapsed:.1f}x tiempo real)")
    print(f"Salto máx q entre segmentos  : {max_boundary_jump_q:.6f} rad (continuidad física)")
    print(f"Máx |d_tau/dt| en fronteras  : {max_boundary_tau_rate:.2f} Nm/s")
    print(f"Colisiones detectadas        : {total_collisions} pasos")
    print(f"Altura mínima brida (z)      : {min_z_global:.3f} m (límite > {MIN_FLANGE_Z:.2f} m)")
    print(f"Radio mínimo brida (r)       : {min_r_global:.3f} m (límite > {MIN_RADIAL_DIST:.2f} m)")
    print(f"Máx |d_tau/dt| observado     : {max_rate_global:.2f} Nm/s (límite <= 1000.0 Nm/s, clips={total_rate_clips})")
    print(f"RMSE seguimiento nominal     : {rmse_nom*1e3:.3f} mrad ({rmse_nom:.5f} rad)")
    print(f"RMSE con excitación de error : {rmse_exc*1e3:.3f} mrad (máx |e|={np.max(np.abs(all_e))*1e3:.2f} mrad)")
    print(f"Rango |tau_maestro| máx [Nm] : {np.round(np.max(np.abs(all_tau), axis=0), 2)}")

    diag_dir = Path(args.diag_dir)
    save_diagnostics(results, diag_dir)
    print(f"Gráficas guardadas en        : {diag_dir}")

    if args.export_csv:
        csv_path = Path(args.export_csv)
        export_dataset_csv(results, csv_path)
        size_mb = csv_path.stat().st_size / (1024 * 1024)
        print(f"Dataset exportado            : {csv_path} ({size_mb:.1f} MB)")


if __name__ == "__main__":
    main()
