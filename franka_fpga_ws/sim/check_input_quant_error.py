"""Cuantifica el error introducido por la cuantización estática INT8 de las
35 entradas [q, dq, e, de, ddq_d] usando escalado precalculado offline.

Compara:
  (A) Estandarización Z-score + escala compartida S_in = 4.0 / 127 ([-4 sigma, +4 sigma])
  (B) Pre-escalado por percentil 99.9% de |x_i - mu_i| + escala compartida S_in = 1.0 / 127

En ambos casos la PC ejecuta en tiempo real únicamente:
    q_in[i] = clip(round((x[i] - mu[i]) * k[i]), -127, 127)
sin recalcular ninguna escala durante la inferencia, y la FPGA recibe un tensor
INT8 con una única escala compartida S_in y zero_point = 0.
"""

import numpy as np
from panda_config import KD_NOMINAL, KP_NOMINAL, N_JOINTS
from panda_simulator import PandaTorqueSimulator
from trajectory_generator import HybridTrajectoryPlanner


def eval_scheme(X: np.ndarray, mu: np.ndarray, r: np.ndarray, label: str) -> None:
    k = 127.0 / (r + 1e-12)
    q_int8 = np.clip(np.round((X - mu) * k), -127, 127).astype(np.int8)
    X_hat = mu + q_int8.astype(np.float64) / k
    err = X_hat - X

    groups = [
        ("q [rad]", slice(0, 7)),
        ("dq [rad/s]", slice(7, 14)),
        ("e [rad]", slice(14, 21)),
        ("de [rad/s]", slice(21, 28)),
        ("ddq_d [rad/s^2]", slice(28, 35)),
    ]
    print(f"\n--- {label} ---")
    for name, sl in groups:
        sig_rms = float(np.sqrt(np.mean(X[:, sl] ** 2)))
        err_rms = float(np.sqrt(np.mean(err[:, sl] ** 2)))
        sqnr_db = 20.0 * np.log10((sig_rms + 1e-12) / (err_rms + 1e-12))
        sat_pct = 100.0 * float(np.mean(np.abs(q_int8[:, sl]) == 127))
        print(
            f"  {name:16s} | RMS_err = {err_rms:.5f} | SQNR = {sqnr_db:5.1f} dB | "
            f"Saturado(±127) = {sat_pct:.3f}%"
        )

    # Impacto aproximado del error de cuantización de (e, de, ddq_d) sobre a_cmd
    e_err = err[:, 14:21]
    de_err = err[:, 21:28]
    ddq_err = err[:, 28:35]
    da_cmd = ddq_err + KP_NOMINAL * e_err + KD_NOMINAL * de_err
    print(f"  => Ruido equivalente en a_cmd = ddq_d + Kp*e + Kd*de: RMS = {np.sqrt(np.mean(da_cmd**2)):.4f} rad/s^2")


def main():
    sim = PandaTorqueSimulator()
    planner = HybridTrajectoryPlanner(seed=42)
    segs = planner.generate_campaign(total_duration_sec=120.0)
    runs = sim.run_continuous_campaign(segs)

    X = np.vstack([np.hstack([r.q, r.dq, r.e, r.de, r.ddq_d]) for r in runs])
    mu = np.mean(X, axis=0)
    std = np.std(X, axis=0)
    p999 = np.percentile(np.abs(X - mu), 99.9, axis=0)

    print(f"Muestras evaluadas: {X.shape[0]:,} x {X.shape[1]}")
    eval_scheme(X, mu, 4.0 * std, "Esquema A: Z-score (mu, std) con rango compartido [-4σ, +4σ]")
    eval_scheme(X, mu, p999, "Esquema B: Pre-escalado por percentil 99.9% (mu, P99.9) -> [-127, +127]")


if __name__ == "__main__":
    main()
