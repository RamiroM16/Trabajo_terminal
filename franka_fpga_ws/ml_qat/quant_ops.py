"""Primitivas QAT Integer-Only y motor de inferencia 100% entero bit-exacto
para despliegue en FPGA (Terasic DE25-Nano / Altera Agilex 5).

Especificación aritmética exacta (cero punto flotante dentro de la FPGA):
  - Entrada (35 vars):   int8 simétrico [-127, 127], S_in = 1/127, Z_in = 0
  - Pesos W:             int8 simétrico [-127, 127], S_w por capa, Z_w = 0
  - Sesgos b:            int32, escala S_in * S_w
  - Acumulador MAC:      int32 (libre de overflow hasta >500 neuronas)
  - Re-escalado oculto:  ((max(acc, 0) * M0) + (1 << (n-1))) >> n -> uint8 [0, 255]
  - Salida final (7):    int16 simétrico [-32767, 32767], S_out = 1/256 Nm/LSB, Z_out = 0
                         (entero 0 == exactamente 0.0 Nm en reposo, resolución 3.91 mNm)
"""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F


# Constantes fijas del protocolo binario PC <-> FPGA (Pipeline v3.0)
S_IN_FIXED = 1.0 / 127.0       # Entrada int8 simétrica [-127, 127] -> [-1.0, +1.0]
S_OUT_FIXED = 1.0 / 256.0      # Salida int16 simétrica: 1 LSB = 0.00390625 Nm (rango ±128 Nm)
M0_BITS = 15                   # Multiplicador sin signo de 15 bits [16384, 32767] (cabe en DSP 18x19)


def ste_round(x: torch.Tensor) -> torch.Tensor:
    """Straight-Through Estimator para redondeo diferenciable."""
    return (torch.round(x) - x).detach() + x


def quantize_multiplier(real_mult: float, m0_bits: int = M0_BITS) -> Tuple[int, int]:
    """Descompone un multiplicador real positivo M_real en (M0, shift_n) enteros
    tales que M0 / 2^shift_n ≈ M_real, con M0 in [2^(b-1), 2^b - 1] y shift_n >= 1.
    """
    if real_mult <= 0.0:
        return 0, 1
    # Queremos M_real * 2^shift_n en [2^(m0_bits-1), 2^m0_bits)
    exp = math.floor(math.log2(real_mult))
    shift_n = (m0_bits - 1) - exp
    if shift_n < 1:
        # Caso raro donde real_mult es muy grande: escalamos shift_n=1 y permitimos M0 mayor
        shift_n = 1
    m0 = int(round(real_mult * (2.0 ** shift_n)))
    max_m0 = (1 << m0_bits) - 1
    if m0 > max_m0 and shift_n > 1:
        m0 = m0 >> 1
        shift_n -= 1
    return int(m0), int(shift_n)


def arshift_round_int64(val: np.ndarray, shift_n: int) -> np.ndarray:
    """Corrimiento aritmético a la derecha con redondeo half-up idéntico a SystemVerilog:
    $signed(val + (48'sd1 <<< (shift_n - 1))) >>> shift_n
    """
    val64 = np.asarray(val, dtype=np.int64)
    if shift_n <= 0:
        return val64
    half = np.int64(1) << np.int64(shift_n - 1)
    return (val64 + half) >> np.int64(shift_n)


class SymmetricInputQuant(nn.Module):
    """Simula la cuantización de entrada simétrica entera (INT8/INT6/INT4, Z=0)."""

    def __init__(self, scale: Optional[float] = None, input_bits: int = 8):
        super().__init__()
        self.input_bits = int(input_bits)
        self.q_max = float((1 << (self.input_bits - 1)) - 1)
        s_val = (1.0 / self.q_max) if scale is None else float(scale)
        self.register_buffer("scale", torch.tensor(s_val, dtype=torch.float32))
        self.qat_enabled = False

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if not self.qat_enabled:
            return x
        q = ste_round(x / self.scale).clamp(-self.q_max, self.q_max)
        return q * self.scale


class Uint8ReLUQuant(nn.Module):
    """ReLU + cuantización estática sin signo [0, 2^act_bits - 1] con zero_point = 0 y escala entrenable."""

    def __init__(self, init_scale: float = 0.02, act_bits: int = 8):
        super().__init__()
        self.act_bits = int(act_bits)
        self.q_max = float((1 << self.act_bits) - 1)
        self.log_scale = nn.Parameter(torch.tensor(math.log(init_scale), dtype=torch.float32))
        self.qat_enabled = False

    @property
    def scale(self) -> torch.Tensor:
        return torch.exp(self.log_scale).clamp(min=1e-6, max=10.0)

    @torch.no_grad()
    def set_scale_from_max(self, max_val: float) -> None:
        s = max(float(max_val) / self.q_max, 1e-5)
        self.log_scale.fill_(math.log(s))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        y = F.relu(x)
        if not self.qat_enabled:
            return y
        s = self.scale
        q = ste_round(y / s).clamp(0.0, self.q_max)
        return q * s


class QATLinear(nn.Module):
    """Capa lineal con cuantización simétrica en pesos (INT8/INT6/INT4) y sesgo cuantizado int32."""

    def __init__(self, in_features: int, out_features: int, weight_bits: int = 8):
        super().__init__()
        self.in_features = in_features
        self.out_features = out_features
        self.weight_bits = int(weight_bits)
        self.w_max = float((1 << (self.weight_bits - 1)) - 1)
        self.weight = nn.Parameter(torch.empty(out_features, in_features))
        self.bias = nn.Parameter(torch.zeros(out_features))
        nn.init.kaiming_uniform_(self.weight, a=math.sqrt(5))
        self.qat_enabled = False

    def get_weight_scale(self) -> torch.Tensor:
        return self.weight.detach().abs().max().clamp(min=1e-7) / self.w_max

    def forward(self, x: torch.Tensor, in_scale: torch.Tensor) -> torch.Tensor:
        if not self.qat_enabled:
            return F.linear(x, self.weight, self.bias)

        s_w = self.get_weight_scale()
        w_q = ste_round(self.weight / s_w).clamp(-self.w_max, self.w_max) * s_w
        s_b = (in_scale * s_w).detach().clamp(min=1e-12)
        b_q = ste_round(self.bias / s_b).clamp(-2147483647.0, 2147483647.0) * s_b
        return F.linear(x, w_q, b_q)


@dataclass
class IntegerLayerSpec:
    """Parámetros enteros exactos de una capa lista para FPGA (.h / .mem)."""

    name: str
    W_int8: np.ndarray        # (out, in) int8
    b_int32: np.ndarray       # (out,) int32
    M0: int                   # multiplicador entero 15-bit sin signo
    shift_n: int              # corrimiento a la derecha
    is_output: bool           # True si capa final (salida int16 sin ReLU)
    has_skip: bool = False    # True solo en capa 2 de A9 (ResMLP)
    M0_skip: int = 0          # multiplicador del atajo h1 -> escala S2
    shift_skip: int = 1       # corrimiento del atajo h1 -> escala S2


class IntegerOnlyModel:
    """Motor de inferencia 100% entero (bit-exacto respecto a C++ y RTL SystemVerilog).

    Recibe q_in (N, 35) en [-q_in_max, +q_in_max] (almacenado en int8) y devuelve
    q_out (N, 7) int16 usando exclusivamente enteros y corrimientos de bits.
    Soporta precisión paramétrica: INT8 (8/8/8), INT6 (6/6/6), INT4 (4/4/4).
    """

    def __init__(
        self,
        arch_id: str,
        layers: List[IntegerLayerSpec],
        s_out: float = S_OUT_FIXED,
        weight_bits: int = 8,
        act_bits: int = 8,
        input_bits: int = 8,
    ):
        self.arch_id = arch_id
        self.layers = layers
        self.s_out = float(s_out)
        self.weight_bits = int(weight_bits)
        self.act_bits = int(act_bits)
        self.input_bits = int(input_bits)

    @property
    def q_in_max(self) -> int:
        return (1 << (self.input_bits - 1)) - 1

    @property
    def act_max(self) -> int:
        return (1 << self.act_bits) - 1

    def forward_int16(self, q_in: np.ndarray) -> np.ndarray:
        """Inferencia pura en enteros: (N, 35) int8 -> (N, 7) int16."""
        single = q_in.ndim == 1
        qm_in = self.q_in_max
        a_max = self.act_max
        x = np.clip(np.atleast_2d(q_in).astype(np.int64), -qm_in, qm_in)
        h_prev: Optional[np.ndarray] = None

        for layer in self.layers:
            W = layer.W_int8.astype(np.int64)     # (out, in) valores en [-w_max, +w_max]
            b = layer.b_int32.astype(np.int64)    # (out,)
            # MAC exacto en int32 (emulado en int64 sin pérdida)
            acc = x @ W.T + b[None, :]

            if layer.is_output:
                # Capa de salida simétrica int16 (sin ReLU, con signo)
                prod = acc * np.int64(layer.M0)
                q_out = arshift_round_int64(prod, layer.shift_n)
                q_out = np.clip(q_out, -32767, 32767).astype(np.int16)
                return q_out[0] if single else q_out

            # Capa oculta: ReLU entero antes de re-escalar a [0, 2^act_bits - 1]
            acc_relu = np.maximum(acc, 0)
            y_scaled = arshift_round_int64(acc_relu * np.int64(layer.M0), layer.shift_n)

            if layer.has_skip:
                assert h_prev is not None
                skip_scaled = arshift_round_int64(
                    h_prev * np.int64(layer.M0_skip), layer.shift_skip
                )
                y_scaled = y_scaled + skip_scaled

            x = np.clip(y_scaled, 0, a_max).astype(np.int64)
            h_prev = x

        raise RuntimeError("La red no tiene capa de salida marcada.")

    def predict_torques_nm(self, q_in: np.ndarray) -> np.ndarray:
        """Inferencia entera + conversión final en PC (tau_int16 * S_out)."""
        q_out = self.forward_int16(q_in)
        return q_out.astype(np.float64) * self.s_out

    def memory_breakdown_bytes(self) -> Dict[str, int]:
        """Desglose exacto de memoria: pesos empaquetados a `weight_bits` + sesgos int32 + constantes."""
        n_weights = sum(int(l.W_int8.size) for l in self.layers)
        w_packed_bytes = int(math.ceil(n_weights * self.weight_bits / 8.0))
        b_bytes = sum(int(l.b_int32.size) * 4 for l in self.layers)
        meta_bytes = len(self.layers) * 8  # M0 + shift_n por capa
        return {
            "weight_bits": self.weight_bits,
            "act_bits": self.act_bits,
            "input_bits": self.input_bits,
            "weights_count": n_weights,
            "weights_int8_bytes": n_weights,
            "weights_packed_bytes": w_packed_bytes,
            "biases_int32_bytes": b_bytes,
            "scale_meta_bytes": meta_bytes,
            "total_bram_bytes": w_packed_bytes + b_bytes + meta_bytes,
            "total_container_bytes": n_weights + b_bytes + meta_bytes,
        }

    def save_npz(self, path: Path) -> None:
        """Guarda todos los parámetros enteros exactos para carga o exportación HDL."""
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "arch_id": np.array(self.arch_id),
            "s_out": np.array(self.s_out),
            "n_layers": np.array(len(self.layers)),
            "weight_bits": np.array(self.weight_bits, dtype=np.int32),
            "act_bits": np.array(self.act_bits, dtype=np.int32),
            "input_bits": np.array(self.input_bits, dtype=np.int32),
        }
        for idx, l in enumerate(self.layers):
            payload[f"L{idx}_name"] = np.array(l.name)
            payload[f"L{idx}_W"] = l.W_int8
            payload[f"L{idx}_b"] = l.b_int32
            payload[f"L{idx}_M0"] = np.array(l.M0, dtype=np.int64)
            payload[f"L{idx}_shift"] = np.array(l.shift_n, dtype=np.int64)
            payload[f"L{idx}_is_output"] = np.array(int(l.is_output), dtype=np.int8)
            payload[f"L{idx}_has_skip"] = np.array(int(l.has_skip), dtype=np.int8)
            payload[f"L{idx}_M0_skip"] = np.array(l.M0_skip, dtype=np.int64)
            payload[f"L{idx}_shift_skip"] = np.array(l.shift_skip, dtype=np.int64)
        np.savez(path, **payload)

    @classmethod
    def load_npz(cls, path: Path) -> "IntegerOnlyModel":
        d = np.load(path, allow_pickle=False)
        n_layers = int(d["n_layers"])
        w_bits = int(d["weight_bits"]) if "weight_bits" in d else 8
        a_bits = int(d["act_bits"]) if "act_bits" in d else 8
        in_bits = int(d["input_bits"]) if "input_bits" in d else 8
        layers = []
        for idx in range(n_layers):
            layers.append(
                IntegerLayerSpec(
                    name=str(d[f"L{idx}_name"]),
                    W_int8=d[f"L{idx}_W"].astype(np.int8),
                    b_int32=d[f"L{idx}_b"].astype(np.int32),
                    M0=int(d[f"L{idx}_M0"]),
                    shift_n=int(d[f"L{idx}_shift"]),
                    is_output=bool(int(d[f"L{idx}_is_output"])),
                    has_skip=bool(int(d[f"L{idx}_has_skip"])),
                    M0_skip=int(d[f"L{idx}_M0_skip"]),
                    shift_skip=int(d[f"L{idx}_shift_skip"]),
                )
            )
        return cls(
            arch_id=str(d["arch_id"]),
            layers=layers,
            s_out=float(d["s_out"]),
            weight_bits=w_bits,
            act_bits=a_bits,
            input_bits=in_bits,
        )
