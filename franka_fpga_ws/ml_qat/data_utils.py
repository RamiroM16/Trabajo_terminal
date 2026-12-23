"""Utilidades de carga de datasets sin fuga temporal (data leakage) y
pre-escalado offline Esquema B (percentil 99.9% por canal -> int8 simétrico).
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple
import numpy as np


@dataclass
class InputQuantizer:
    """Cuantizador de entrada offline para la PC (cero recálculo en tiempo real).

    Normaliza cada variable i por su percentil 99.9% de |x_i - mu_i| calculado
    EXCLUSIVAMENTE en train:
        z_i = (x_i - mu_i) / r_i   (en ~[-1, +1] para todas las 35 variables)
        q_i = clip(round((x_i - mu_i) * k_i), -q_max, q_max),  con k_i = q_max / r_i
    Soporta precisión paramétrica `input_bits` (8 -> q_max=127, 6 -> q_max=31, 4 -> q_max=7).
    """

    mu: np.ndarray        # (35,) float64
    r: np.ndarray         # (35,) float64 (P99.9 de |x_i - mu_i| con headroom)
    k: np.ndarray         # (35,) float64 (= q_max / r)
    input_bits: int = 8   # 8 (INT8), 6 (INT6) o 4 (INT4)

    @property
    def q_max(self) -> int:
        return (1 << (int(self.input_bits) - 1)) - 1

    @classmethod
    def fit(
        cls,
        X_train: np.ndarray,
        percentile: float = 99.9,
        error_headroom: float = 2.5,
        vel_headroom: float = 1.3,
        acc_headroom: float = 1.6,
        input_bits: int = 8,
    ) -> "InputQuantizer":
        """Ajusta cuantizador offline con margen de holgura (headroom) en canales dinámicos
        para evitar saturación de entrada [-q_max, +q_max] ante transitorios en lazo cerrado
        en trayectorias inéditas (hallazgo físico Etapa 6d en J7).

        Orden de los 35 canales: q[0:7], dq[7:14], e[14:21], de[21:28], ddq_d[28:35].
        """
        q_max = (1 << (int(input_bits) - 1)) - 1
        X64 = np.asarray(X_train, dtype=np.float64)
        mu = np.mean(X64, axis=0)
        r = np.percentile(np.abs(X64 - mu), percentile, axis=0)
        r = np.maximum(r, 1e-4)
        if X64.shape[1] == 35:
            r[7:14] *= float(vel_headroom)
            r[14:28] *= float(error_headroom)
            r[28:35] *= float(acc_headroom)
        k = float(q_max) / r
        return cls(mu=mu, r=r, k=k, input_bits=int(input_bits))

    def normalize_float32(self, X: np.ndarray) -> np.ndarray:
        """Normaliza a espacio z in ~[-1, 1] para entrenamiento FP32 / QAT."""
        return ((X - self.mu) / self.r).astype(np.float32)

    def quantize_int8(self, X: np.ndarray) -> np.ndarray:
        """Cuantización entera en contenedor int8 [-q_max, +q_max] idéntica al bucle 1 kHz C++."""
        qm = self.q_max
        return np.clip(np.round((X - self.mu) * self.k), -qm, qm).astype(np.int8)

    def save_npz(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(path, mu=self.mu, r=self.r, k=self.k, input_bits=np.array(self.input_bits, dtype=np.int32))

    @classmethod
    def load_npz(cls, path: Path) -> "InputQuantizer":
        d = np.load(path)
        in_bits = int(d["input_bits"]) if "input_bits" in d else 8
        return cls(mu=d["mu"], r=d["r"], k=d["k"], input_bits=in_bits)


def load_split_dataset(npz_path: Path) -> Dict[str, np.ndarray]:
    """Carga el archivo .npz generado por `generate_dataset.py`."""
    d = np.load(npz_path)
    return {
        "X": d["X"].astype(np.float32),
        "Y": d["Y"].astype(np.float32),
        "trajectory_id": d["trajectory_id"].astype(np.int32),
        "split": d["split"].astype(np.int8),        # 0=train, 1=val, 2=test
        "traj_type": d["traj_type"].astype(np.int8), # 0=poly7, 1=fourier
        "excited": d["excited"].astype(np.int8),
    }


def select_train_subset_by_duration(
    data: Dict[str, np.ndarray],
    target_minutes: float,
    seed: int = 42,
) -> np.ndarray:
    """Selecciona un subconjunto estratificado de trayectorias COMPLETAS de `train`
    que sume aproximadamente `target_minutes` (60% Poly7 / 40% Fourier) sin partir
    ninguna trayectoria por la mitad.
    """
    train_mask = data["split"] == 0
    tids = np.unique(data["trajectory_id"][train_mask])

    poly_tids, four_tids = [], []
    tid_len = {}
    for tid in tids:
        m = (data["trajectory_id"] == tid) & train_mask
        tid_len[int(tid)] = int(np.sum(m))
        ttype = int(data["traj_type"][m][0])
        if ttype == 0:
            poly_tids.append(int(tid))
        else:
            four_tids.append(int(tid))

    rng = np.random.default_rng(seed)
    rng.shuffle(poly_tids)
    rng.shuffle(four_tids)

    target_samples = int(round(target_minutes * 60.0 * 1000.0))
    total_train = int(np.sum(train_mask))
    if target_samples >= total_train:
        return train_mask

    target_poly = int(round(0.60 * target_samples))
    target_four = target_samples - target_poly

    chosen: List[int] = []
    acc = 0
    for tid in poly_tids:
        chosen.append(tid)
        acc += tid_len[tid]
        if acc >= target_poly:
            break

    acc = 0
    for tid in four_tids:
        chosen.append(tid)
        acc += tid_len[tid]
        if acc >= target_four:
            break

    return train_mask & np.isin(data["trajectory_id"], np.array(chosen, dtype=np.int32))
