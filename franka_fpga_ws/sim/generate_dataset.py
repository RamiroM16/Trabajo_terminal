"""Genera el dataset simulado completo a 1 kHz del Franka Emika Panda en MuJoCo
para el estudio de suficiencia de datos y el embudo QAT de 10 arquitecturas (A1-A10).

Características garantizadas:
  - Sesión física 100% continua (cero saltos entre trayectorias).
  - 60% polinomios de 7.° orden + pausas y 40% series de Fourier ventaneadas.
  - ~30% de trayectorias con excitación controlada de (e, de) mediante tau_dist suave.
  - Partición estricta por `trajectory_id` completo (70% train / 15% val / 15% test),
    excluyendo segmentos de transición/homing de `val` y `test` (cero data leakage).
  - Guarda los segmentos `test` originales (`test_segments.pkl`) para evaluar
    las redes cuantizadas en lazo cerrado real a 1 kHz sobre MuJoCo.
"""

import argparse
import json
from pathlib import Path
import pickle
import time
import numpy as np

from panda_config import DT, MIN_FLANGE_Z, MIN_RADIAL_DIST
from panda_simulator import PandaTorqueSimulator
from trajectory_generator import HybridTrajectoryPlanner


def split_trajectory_ids(segments, seed: int = 42):
    """Particiona IDs de trayectorias activas (poly7 / fourier) en train/val/test
    de forma estratificada por tipo y sin fuga temporal entre conjuntos.
    """
    rng = np.random.default_rng(seed)
    poly_ids = [s.trajectory_id for s in segments if s.traj_type == "poly7"]
    four_ids = [s.trajectory_id for s in segments if s.traj_type == "fourier"]
    tran_ids = [s.trajectory_id for s in segments if s.traj_type in ("transition", "homing")]

    rng.shuffle(poly_ids)
    rng.shuffle(four_ids)

    def _split_list(ids):
        n = len(ids)
        n_test = max(1, int(round(0.15 * n)))
        n_val = max(1, int(round(0.15 * n)))
        n_train = max(1, n - n_val - n_test)
        return ids[:n_train], ids[n_train : n_train + n_val], ids[n_train + n_val :]

    p_tr, p_va, p_te = _split_list(poly_ids)
    f_tr, f_va, f_te = _split_list(four_ids)

    # Transiciones suaves se dejan fuera de val/test (y opcionalmente fuera de train para pureza)
    train_ids = sorted(p_tr + f_tr)
    val_ids = sorted(p_va + f_va)
    test_ids = sorted(p_te + f_te)
    return train_ids, val_ids, test_ids, sorted(tran_ids)


def main():
    parser = argparse.ArgumentParser(description="Genera dataset simulado de Franka Panda @ 1 kHz.")
    parser.add_argument("--duration", type=float, default=900.0, help="Duración activa objetivo [s] (900 s = 15 min).")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--excitation-prob", type=float, default=0.50, help="Fracción de trayectorias con excitación de (e, de).")
    parser.add_argument("--poly7-hops", type=int, default=3, help="Waypoints por trayectoria poly7 (menor = más trayectorias independientes).")
    parser.add_argument("--fourier-min", type=float, default=12.0, help="Duración mínima de cada trayectoria Fourier [s].")
    parser.add_argument("--fourier-max", type=float, default=16.0, help="Duración máxima de cada trayectoria Fourier [s].")
    parser.add_argument("--out-dir", type=str, default="franka_fpga_ws/data")
    parser.add_argument("--name", type=str, default="panda_sim_15min")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    t0 = time.perf_counter()
    print(
        f"Planificando campaña continua de {args.duration/60.0:.1f} min "
        f"(60% Poly7 + 40% Fourier, excitación={args.excitation_prob*100:.0f}%, centros Fourier diversos)..."
    )
    planner = HybridTrajectoryPlanner(seed=args.seed)
    segments = planner.generate_campaign(
        total_duration_sec=args.duration,
        poly7_ratio=0.60,
        excitation_prob=args.excitation_prob,
        poly7_hops_per_traj=args.poly7_hops,
        fourier_duration_range=(args.fourier_min, args.fourier_max),
        close_loop=False,
        diverse_fourier_centers=True,
    )

    n_poly = sum(1 for s in segments if s.traj_type == "poly7")
    n_four = sum(1 for s in segments if s.traj_type == "fourier")
    n_tran = sum(1 for s in segments if s.traj_type == "transition")
    sec_poly = sum(len(s.t) * DT for s in segments if s.traj_type == "poly7")
    sec_four = sum(len(s.t) * DT for s in segments if s.traj_type == "fourier")
    sec_tran = sum(len(s.t) * DT for s in segments if s.traj_type == "transition")
    print(
        f"Segmentos generados: {len(segments)} total | Poly7={n_poly} ({sec_poly:.1f}s), "
        f"Fourier={n_four} ({sec_four:.1f}s), Transiciones={n_tran} ({sec_tran:.1f}s)"
    )

    print("Ejecutando simulación física continua en MuJoCo a 1 kHz...")
    sim = PandaTorqueSimulator()
    results = sim.run_continuous_campaign(segments)
    sim_elapsed = time.perf_counter() - t0

    # Validaciones de seguridad globales
    total_collisions = sum(r.collision_steps for r in results)
    min_z = min(r.min_flange_z for r in results)
    min_r = min(r.min_flange_r for r in results)
    max_rate = max(r.max_torque_rate_nms for r in results)
    max_jump = max(
        float(np.max(np.abs(results[i + 1].q[0] - results[i].q[-1])))
        for i in range(len(results) - 1)
    )
    print(
        f"Simulación completada en {sim_elapsed:.1f} s ({(sec_poly+sec_four+sec_tran)/sim_elapsed:.1f}x RT) | "
        f"colisiones={total_collisions}, z_min={min_z:.3f}m, r_min={min_r:.3f}m, "
        f"max|d_tau/dt|={max_rate:.2f} Nm/s, max_jump={max_jump:.6f} rad"
    )
    assert total_collisions == 0, "Se detectaron colisiones en la campaña!"
    assert min_z > MIN_FLANGE_Z, f"z_min={min_z:.3f} <= {MIN_FLANGE_Z}"
    assert min_r > MIN_RADIAL_DIST, f"r_min={min_r:.3f} <= {MIN_RADIAL_DIST}"
    assert max_rate <= 1000.0 + 1e-3, f"max_rate={max_rate:.2f} > 1000 Nm/s"

    train_ids, val_ids, test_ids, tran_ids = split_trajectory_ids(segments, seed=args.seed)
    train_set, val_set, test_set = set(train_ids), set(val_ids), set(test_ids)

    # Ensamblar arreglos float32 compactos excluyendo transiciones de train/val/test
    X_list, Y_list, tid_list, split_list, type_list, exc_list = [], [], [], [], [], []
    # split code: 0=train, 1=val, 2=test
    # type code: 0=poly7, 1=fourier
    for res in results:
        if res.trajectory_id in train_set:
            scode = 0
        elif res.trajectory_id in val_set:
            scode = 1
        elif res.trajectory_id in test_set:
            scode = 2
        else:
            continue

        X_seg = np.hstack([res.q, res.dq, res.e, res.de, res.ddq_d]).astype(np.float32)
        Y_seg = res.tau_maestro.astype(np.float32)
        n = len(X_seg)
        X_list.append(X_seg)
        Y_list.append(Y_seg)
        tid_list.append(np.full(n, res.trajectory_id, dtype=np.int32))
        split_list.append(np.full(n, scode, dtype=np.int8))
        type_list.append(np.full(n, 0 if res.traj_type == "poly7" else 1, dtype=np.int8))
        exc_list.append(np.full(n, 1 if res.excited_error else 0, dtype=np.int8))

    X = np.vstack(X_list)
    Y = np.vstack(Y_list)
    trajectory_id = np.concatenate(tid_list)
    split = np.concatenate(split_list)
    traj_type = np.concatenate(type_list)
    excited = np.concatenate(exc_list)

    npz_path = out_dir / f"{args.name}.npz"
    np.savez(
        npz_path,
        X=X,
        Y=Y,
        trajectory_id=trajectory_id,
        split=split,
        traj_type=traj_type,
        excited=excited,
    )

    # Guardar los segmentos de prueba (test) para validación en lazo cerrado en MuJoCo
    test_segments = [s for s in segments if s.trajectory_id in test_set]
    pkl_path = out_dir / f"{args.name}_test_segments.pkl"
    with open(pkl_path, "wb") as f:
        pickle.dump(test_segments, f)

    meta = {
        "name": args.name,
        "seed": args.seed,
        "total_active_samples": int(len(X)),
        "train_samples": int(np.sum(split == 0)),
        "val_samples": int(np.sum(split == 1)),
        "test_samples": int(np.sum(split == 2)),
        "train_trajectory_ids": train_ids,
        "val_trajectory_ids": val_ids,
        "test_trajectory_ids": test_ids,
        "excluded_transition_ids": tran_ids,
        "poly7_sec": round(sec_poly, 2),
        "fourier_sec": round(sec_four, 2),
        "transition_sec": round(sec_tran, 2),
        "min_flange_z_m": round(min_z, 4),
        "min_flange_r_m": round(min_r, 4),
        "max_torque_rate_nms": round(max_rate, 3),
        "collisions": int(total_collisions),
        "max_tau_abs_nm": [round(float(v), 3) for v in np.max(np.abs(Y), axis=0)],
    }
    meta_path = out_dir / f"{args.name}_meta.json"
    meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")

    size_mb = npz_path.stat().st_size / (1024 * 1024)
    print(f"\nDataset guardado en: {npz_path} ({size_mb:.1f} MB)")
    print(
        f"  Train: {meta['train_samples']:,} muestras ({len(train_ids)} tray.) | "
        f"Val: {meta['val_samples']:,} ({len(val_ids)} tray.) | "
        f"Test: {meta['test_samples']:,} ({len(test_ids)} tray.)"
    )
    print(f"  Test segments para lazo cerrado: {pkl_path} ({len(test_segments)} trayectorias)")


if __name__ == "__main__":
    main()
