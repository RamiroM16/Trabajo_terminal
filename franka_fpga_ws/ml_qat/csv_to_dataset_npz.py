"""Convierte un CSV grabado en el robot fisico Franka Emika Panda mediante
`./panda_controller <IP> CLASSIC_COLLECT` al formato `.npz` particionado
estrictamente por `trajectory_id` completo (70% train / 15% val / 15% test),
listo para entrar directo al pipeline `train_pareto_and_sufficiency.py`.

Excluye automaticamente los segmentos `homing`, `transition` y `j7_test` para
preservar la higiene del dataset y evitar fuga temporal (data leakage).
"""

import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd


INPUT_COLS = (
    [f"q_{i}" for i in range(1, 8)]
    + [f"dq_{i}" for i in range(1, 8)]
    + [f"e_{i}" for i in range(1, 8)]
    + [f"de_{i}" for i in range(1, 8)]
    + [f"ddq_d_{i}" for i in range(1, 8)]
)
TARGET_COLS = [f"tau_m_{i}" for i in range(1, 8)]


def main():
    parser = argparse.ArgumentParser(description="Convierte CSV fisico de libfranka a dataset .npz sin data leakage.")
    parser.add_argument("--csv", type=str, required=True, help="Ruta del CSV grabado en el Panda fisico.")
    parser.add_argument("--out", type=str, default="franka_fpga_ws/data/panda_real_dataset.npz")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    csv_path = Path(args.csv)
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    print(f"Leyendo dataset fisico: {csv_path}...")
    df = pd.read_csv(csv_path)
    n_raw = len(df)

    # Filtrar solo trayectorias activas (poly7 y fourier); excluir homing y transition
    df_act = df[df["traj_type"].isin(["poly7", "fourier"])].copy()
    print(
        f"Filas totales: {n_raw:,} | Activas (poly7+fourier): {len(df_act):,} "
        f"({len(df_act)/60000.0:.2f} min @ 1 kHz) | Excluidas (homing/transition): {n_raw - len(df_act):,}"
    )

    # Verificar ausencia de NaN / Inf
    X = df_act[INPUT_COLS].to_numpy(dtype=np.float32)
    Y = df_act[TARGET_COLS].to_numpy(dtype=np.float32)
    assert np.all(np.isfinite(X)) and np.all(np.isfinite(Y)), "Se detectaron NaN o Inf en el CSV fisico!"

    tids = df_act["trajectory_id"].to_numpy(dtype=np.int32)
    ttype_str = df_act["traj_type"].to_numpy()
    traj_type = np.where(ttype_str == "poly7", 0, 1).astype(np.int8)
    excited = df_act["excited_error"].to_numpy(dtype=np.int8)

    # Particion estratificada estricta por trajectory_id completo (70 / 15 / 15)
    rng = np.random.default_rng(args.seed)
    poly_ids = sorted(df_act.loc[df_act["traj_type"] == "poly7", "trajectory_id"].unique().tolist())
    four_ids = sorted(df_act.loc[df_act["traj_type"] == "fourier", "trajectory_id"].unique().tolist())
    rng.shuffle(poly_ids)
    rng.shuffle(four_ids)

    def _split(ids):
        n = len(ids)
        n_te = max(1, int(round(0.15 * n)))
        n_va = max(1, int(round(0.15 * n)))
        n_tr = max(1, n - n_va - n_te)
        return ids[:n_tr], ids[n_tr : n_tr + n_va], ids[n_tr + n_va :]

    p_tr, p_va, p_te = _split(poly_ids)
    f_tr, f_va, f_te = _split(four_ids)
    train_ids = set(p_tr + f_tr)
    val_ids = set(p_va + f_va)
    test_ids = set(p_te + f_te)

    split = np.full(len(df_act), -1, dtype=np.int8)
    split[np.isin(tids, list(train_ids))] = 0
    split[np.isin(tids, list(val_ids))] = 1
    split[np.isin(tids, list(test_ids))] = 2
    assert np.all(split >= 0)

    np.savez(
        out_path,
        X=X,
        Y=Y,
        trajectory_id=tids,
        split=split,
        traj_type=traj_type,
        excited=excited,
    )

    meta = {
        "source_csv": str(csv_path),
        "raw_rows": int(n_raw),
        "active_rows": int(len(df_act)),
        "train_rows": int(np.sum(split == 0)),
        "val_rows": int(np.sum(split == 1)),
        "test_rows": int(np.sum(split == 2)),
        "train_trajectories": sorted(int(x) for x in train_ids),
        "val_trajectories": sorted(int(x) for x in val_ids),
        "test_trajectories": sorted(int(x) for x in test_ids),
        "max_abs_e_mrad": round(float(np.max(np.abs(X[:, 14:21])) * 1e3), 2),
        "max_abs_tau_nm": [round(float(v), 3) for v in np.max(np.abs(Y), axis=0)],
        "avg_latency_us": round(float(df_act["latency_us"].mean()), 2) if "latency_us" in df_act else None,
        "max_latency_us": round(float(df_act["latency_us"].max()), 2) if "latency_us" in df_act else None,
    }
    meta_path = out_path.with_suffix(".meta.json")
    meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")

    print(f"Guardado: {out_path} ({out_path.stat().st_size / (1024*1024):.1f} MB)")
    print(
        f"  Train: {meta['train_rows']:,} ({len(train_ids)} tray.) | "
        f"Val: {meta['val_rows']:,} ({len(val_ids)} tray.) | "
        f"Test: {meta['test_rows']:,} ({len(test_ids)} tray.)"
    )
    print(f"  Max |tau_m| [Nm]: {meta['max_abs_tau_nm']} | Max |e|: {meta['max_abs_e_mrad']} mrad")


if __name__ == "__main__":
    main()
