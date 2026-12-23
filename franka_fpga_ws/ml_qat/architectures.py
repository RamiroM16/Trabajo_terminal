"""Definición exacta de las 10 arquitecturas del Embudo Experimental (A1-A10)
del Pipeline Técnico Integral v3.0 (35 entradas cinemáticas -> 7 pares).

Todas las capas ocultas usan potencias de 2 (32, 64, 128, 256) alineadas con
factores de paralelización P = 8, 16 o 32 multiplicadores MAC por ciclo en FPGA.
"""

from dataclasses import dataclass
from typing import Dict, List, Tuple
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from quant_ops import (
    IntegerLayerSpec,
    IntegerOnlyModel,
    QATLinear,
    S_IN_FIXED,
    S_OUT_FIXED,
    SymmetricInputQuant,
    Uint8ReLUQuant,
    quantize_multiplier,
    ste_round,
)

INPUT_DIM = 35
OUTPUT_DIM = 7


@dataclass(frozen=True)
class ArchSpec:
    arch_id: str
    family: str
    hidden_dims: Tuple[int, ...]
    is_residual: bool = False
    purpose: str = ""

    @property
    def layer_dims(self) -> List[Tuple[int, int]]:
        dims = [INPUT_DIM] + list(self.hidden_dims) + [OUTPUT_DIM]
        return [(dims[i], dims[i + 1]) for i in range(len(dims) - 1)]

    @property
    def total_weights(self) -> int:
        return sum(i * o for i, o in self.layer_dims)

    @property
    def total_biases(self) -> int:
        return sum(o for _, o in self.layer_dims)

    @property
    def total_params(self) -> int:
        return self.total_weights + self.total_biases

    @property
    def total_macs(self) -> int:
        return self.total_weights

    @property
    def bram_bytes_exact(self) -> int:
        # Pesos int8 (1 B) + sesgos int32 (4 B) + metadatos (8 B/capa)
        return self.total_weights + 4 * self.total_biases + 8 * len(self.layer_dims)

    def est_fpga_cycles(self, parallelism_p: int = 16, overhead_per_layer: int = 8) -> int:
        """Estimación de ciclos de reloj en motor MAC con P multiplicadores en paralelo."""
        cycles = 0
        for in_d, out_d in self.layer_dims:
            # Cada neurona de salida procesa ceil(in_d / P) ciclos en paralelo sobre entradas
            # o ceil(out_d / P) neuronas en paralelo (aquí paralelizamos sobre neuronas de salida o entradas)
            cycles += int(np.ceil((in_d * out_d) / parallelism_p)) + overhead_per_layer
        return cycles


ARCHITECTURES: Dict[str, ArchSpec] = {
    "A1": ArchSpec("A1", "1. Ultraligera", (32, 32), False, "Piso mínimo absoluto antes de subajuste"),
    "A2": ArchSpec("A2", "1. Ultraligera", (64, 32), False, "Evaluar < 5 KB de BRAM"),
    "A3": ArchSpec("A3", "2. Somera Ancha", (128,), False, "Mínima profundidad (1 capa oculta)"),
    "A4": ArchSpec("A4", "2. Somera Ancha", (256,), False, "Capacidad por ancho puro con mínima latencia"),
    "A5": ArchSpec("A5", "3. Piramidal Balanceada", (128, 64), False, "Candidata central (Sweet Spot)"),
    "A6": ArchSpec("A6", "3. Piramidal Balanceada", (256, 128), False, "Escalamiento 2x respecto a A5"),
    "A7": ArchSpec("A7", "4. Profunda", (128, 128, 64), False, "3 capas ocultas para Coriolis"),
    "A8": ArchSpec("A8", "4. Profunda", (128, 128, 64, 32), False, "Medir acumulación de ruido de truncamiento (4 capas)"),
    "A9": ArchSpec("A9", "5. Residual (ResMLP)", (128, 128), True, "Atajo h2 = ReLU(W2*h1) + h1"),
    "A10": ArchSpec("A10", "5. Alta Capacidad", (256, 256, 128), False, "Techo máximo en BRAM interna"),
}


class QATControllerNet(nn.Module):
    """Red neuronal parametrizable con soporte FP32 y QAT Integer-Only bit-exacto (INT8/INT6/INT4)."""

    def __init__(
        self,
        arch_id: str,
        s_in: float = None,
        s_out: float = S_OUT_FIXED,
        weight_bits: int = 8,
        act_bits: int = 8,
        input_bits: int = 8,
    ):
        super().__init__()
        self.spec = ARCHITECTURES[arch_id]
        self.arch_id = arch_id
        self.weight_bits = int(weight_bits)
        self.act_bits = int(act_bits)
        self.input_bits = int(input_bits)
        q_in_max = (1 << (self.input_bits - 1)) - 1
        self.s_in = float(1.0 / q_in_max) if s_in is None else float(s_in)
        self.s_out = float(s_out)
        self.qat_enabled = False

        self.in_quant = SymmetricInputQuant(scale=self.s_in, input_bits=self.input_bits)
        self.layers = nn.ModuleList()
        self.acts = nn.ModuleList()

        dims = self.spec.layer_dims
        for idx, (in_d, out_d) in enumerate(dims):
            self.layers.append(QATLinear(in_d, out_d, weight_bits=self.weight_bits))
            if idx < len(dims) - 1:
                self.acts.append(Uint8ReLUQuant(act_bits=self.act_bits))

        self.register_buffer("out_scale", torch.tensor(self.s_out, dtype=torch.float32))

    def set_qat(self, enabled: bool) -> None:
        self.qat_enabled = enabled
        self.in_quant.qat_enabled = enabled
        for l in self.layers:
            l.qat_enabled = enabled
        for a in self.acts:
            a.qat_enabled = enabled

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h = self.in_quant(x)
        cur_scale = self.in_quant.scale

        if self.spec.is_residual:
            # Arquitectura A9 (ResMLP): 35 -> 128 -> 128 (h2 = ReLU(W2*h1) + h1) -> 7
            h1 = self.acts[0](self.layers[0](h, cur_scale))
            s1 = self.acts[0].scale
            u2 = F.relu(self.layers[1](h1, s1))

            if not self.qat_enabled:
                h2 = u2 + h1
            else:
                # Cuantización hardware-exacta de ambas ramas a la escala S2 antes de sumar
                s2 = self.acts[1].scale
                a_max = self.acts[1].q_max
                q_u2 = ste_round(u2 / s2).clamp(0.0, a_max)
                q_h1 = ste_round(h1 / s2).clamp(0.0, a_max)
                h2 = (q_u2 + q_h1).clamp(0.0, a_max) * s2

            out = self.layers[2](h2, self.acts[1].scale)
        else:
            for idx in range(len(self.layers) - 1):
                h = self.layers[idx](h, cur_scale)
                h = self.acts[idx](h)
                cur_scale = self.acts[idx].scale
            out = self.layers[-1](h, cur_scale)

        if self.qat_enabled:
            # Cuantización simétrica int16 en salida (zero_point = 0, S_out = 1/256 Nm)
            out = ste_round(out / self.out_scale).clamp(-32767.0, 32767.0) * self.out_scale
        return out

    @torch.no_grad()
    def calibrate_activations(self, x_calib: torch.Tensor, percentile: float = 99.95) -> None:
        """Calibra las escalas iniciales uint8 de cada capa oculta a partir de FP32."""
        was_qat = self.qat_enabled
        self.set_qat(False)
        self.eval()

        h = x_calib
        if self.spec.is_residual:
            h1 = F.relu(self.layers[0](h, self.in_quant.scale))
            p1 = float(torch.quantile(h1.flatten(), percentile / 100.0).item())
            self.acts[0].set_scale_from_max(p1)

            u2 = F.relu(self.layers[1](h1, self.acts[0].scale))
            h2 = u2 + h1
            p2 = float(torch.quantile(h2.flatten(), percentile / 100.0).item())
            self.acts[1].set_scale_from_max(p2)
        else:
            for idx in range(len(self.layers) - 1):
                h = F.relu(self.layers[idx](h, self.in_quant.scale))
                p_val = float(torch.quantile(h.flatten(), percentile / 100.0).item())
                self.acts[idx].set_scale_from_max(p_val)

        self.set_qat(was_qat)

    @torch.no_grad()
    def export_integer_only(self) -> IntegerOnlyModel:
        """Exporta el modelo QAT a parámetros 100% enteros (int8/int32/M0/shift_n)."""
        self.eval()
        exported_layers: List[IntegerLayerSpec] = []
        in_scale = float(self.in_quant.scale.item())

        w_max = (1 << (self.weight_bits - 1)) - 1
        for idx, layer in enumerate(self.layers):
            W = layer.weight.detach().cpu().numpy().astype(np.float64)
            b = layer.bias.detach().cpu().numpy().astype(np.float64)

            s_w = max(float(np.max(np.abs(W))), 1e-7) / float(w_max)
            W_int8 = np.clip(np.round(W / s_w), -w_max, w_max).astype(np.int8)
            s_acc = in_scale * s_w
            b_int32 = np.clip(np.round(b / s_acc), -2147483647, 2147483647).astype(np.int32)

            is_output = idx == (len(self.layers) - 1)
            if is_output:
                out_scale = float(self.s_out)
                m0, shift_n = quantize_multiplier(s_acc / out_scale)
                exported_layers.append(
                    IntegerLayerSpec(
                        name=f"fc{idx+1}_out",
                        W_int8=W_int8,
                        b_int32=b_int32,
                        M0=m0,
                        shift_n=shift_n,
                        is_output=True,
                    )
                )
            else:
                out_scale = float(self.acts[idx].scale.item())
                m0, shift_n = quantize_multiplier(s_acc / out_scale)
                has_skip = self.spec.is_residual and (idx == 1)
                m0_skip, shift_skip = (0, 1)
                if has_skip:
                    # Escalar h1 (en in_scale = S1) hacia out_scale = S2
                    m0_skip, shift_skip = quantize_multiplier(in_scale / out_scale)

                exported_layers.append(
                    IntegerLayerSpec(
                        name=f"fc{idx+1}_relu",
                        W_int8=W_int8,
                        b_int32=b_int32,
                        M0=m0,
                        shift_n=shift_n,
                        is_output=False,
                        has_skip=has_skip,
                        M0_skip=m0_skip,
                        shift_skip=shift_skip,
                    )
                )
                in_scale = out_scale

        return IntegerOnlyModel(
            arch_id=self.arch_id,
            layers=exported_layers,
            s_out=self.s_out,
            weight_bits=self.weight_bits,
            act_bits=self.act_bits,
            input_bits=self.input_bits,
        )


if __name__ == "__main__":
    print(f"{'ID':4s} | {'Familia':24s} | {'Ocultas':18s} | {'Params':>8s} | {'Pesos':>8s} | {'Sesgos':>6s} | {'BRAM KB':>7s} | {'Cyc(P=16)':>9s}")
    print("-" * 102)
    for aid, sp in ARCHITECTURES.items():
        net = QATControllerNet(aid)
        actual_p = sum(p.numel() for p in net.parameters() if p.requires_grad and p.ndim >= 1)
        assert actual_p == sp.total_params, f"Mismatch en {aid}: {actual_p} vs {sp.total_params}"
        h_str = "->".join(str(x) for x in sp.hidden_dims) + (" (skip)" if sp.is_residual else "")
        print(
            f"{aid:4s} | {sp.family:24s} | {h_str:18s} | {sp.total_params:8,d} | "
            f"{sp.total_weights:8,d} | {sp.total_biases:6,d} | {sp.bram_bytes_exact/1024.0:7.2f} | "
            f"{sp.est_fpga_cycles(16):9,d}"
        )
