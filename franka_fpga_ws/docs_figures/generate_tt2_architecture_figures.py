"""Genera 3 figuras académicas de alta resolución para el documento TT2 y defensa:

1. arquitectura_exportacion_python_fpga_tt2.png
   Flujo completo de desacoplamiento Software (Python QAT offline) -> Artefactos
   exportados (.mem, .svh, input_scaler.txt, test_vectors.mem) -> Tiempo real 1 kHz
   (C++ libfranka + Terasic DE25-Nano SystemVerilog).

2. estructura_entera_capa_fpga_tt2.png
   Anatomía a nivel de bits de una capa Integer-Only en FPGA (matriz W int8 en BRAM,
   sesgo int32, acumulador MAC int32, re-escalado (acc*M0)>>shift_n a uint8 post-ReLU
   y salida int16), más el formato byte a byte de las tramas UDP de 38 B y 17 B.

3. matriz_arquitecturas_y_bram_tt2.png
   Comparativa visual de las 10 arquitecturas (A1-A10): desglose exacto de BRAM
   (pesos int8 vs sesgos int32) frente a los 1,052 KB de la DE25-Nano, RMSE en
   lazo cerrado v2 y latencia estimada @ P=16, destacando el Top 5 de Pareto.
"""

from pathlib import Path
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
import numpy as np
import pandas as pd

FIG_DIR = Path(__file__).resolve().parent
WS_DIR = FIG_DIR.parent
sys.path.insert(0, str(WS_DIR / "ml_qat"))

from architectures import ARCHITECTURES


# Paleta académica consistente
NAVY = "#0F172A"
SLATE = "#334155"
MUTED = "#64748B"
BG_LIGHT = "#F8FAFC"
BLUE_DARK = "#1D4ED8"
BLUE_SOFT = "#DBEAFE"
TEAL_DARK = "#0F766E"
TEAL_SOFT = "#CCFBF1"
AMBER_DARK = "#B45309"
AMBER_SOFT = "#FEF3C7"
PURPLE_DARK = "#6D28D9"
PURPLE_SOFT = "#EDE9FE"
GREEN_DARK = "#15803D"
GREEN_SOFT = "#DCFCE7"
RED_DARK = "#B91C1C"
RED_SOFT = "#FEE2E2"
BORDER_GRAY = "#CBD5E1"


def draw_box(ax, x, y, w, h, title, body="", fc="#FFFFFF", ec=SLATE, title_color=NAVY,
             body_color=SLATE, lw=1.4, title_fs=9.5, body_fs=8.0, radius=0.012, align="center"):
    patch = FancyBboxPatch(
        (x, y), w, h,
        boxstyle=f"round,pad=0.004,rounding_size={radius}",
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3
    )
    ax.add_patch(patch)
    if body:
        ax.text(
            x + w / 2.0, y + h - 0.022, title,
            ha="center", va="top", fontsize=title_fs, fontweight="bold",
            color=title_color, zorder=4
        )
        tx = x + w / 2.0 if align == "center" else x + 0.012
        ax.text(
            tx, y + h - 0.052, body,
            ha=align, va="top", fontsize=body_fs, color=body_color,
            linespacing=1.32, zorder=4
        )
    else:
        ax.text(
            x + w / 2.0, y + h / 2.0, title,
            ha="center", va="center", fontsize=title_fs, fontweight="bold",
            color=title_color, zorder=4
        )


def draw_arrow(ax, p1, p2, color=SLATE, lw=1.6, style="-|>", rad=0.0, label="", lpos=(0, 0), lfs=7.5):
    arr = FancyArrowPatch(
        p1, p2,
        connectionstyle=f"arc3,rad={rad}",
        arrowstyle=style,
        mutation_scale=13,
        linewidth=lw,
        color=color,
        zorder=5,
    )
    ax.add_patch(arr)
    if label:
        mx = (p1[0] + p2[0]) / 2.0 + lpos[0]
        my = (p1[1] + p2[1]) / 2.0 + lpos[1]
        ax.text(
            mx, my, label, ha="center", va="center", fontsize=lfs,
            fontweight="bold", color=color,
            bbox=dict(boxstyle="round,pad=0.18", fc="white", ec=color, lw=0.7, alpha=0.95),
            zorder=6,
        )


# =============================================================================
# FIGURA 1: Flujo de Desacoplamiento Python (Offline) -> Artefactos -> C++ + FPGA
# =============================================================================
def generate_fig1_export_pipeline():
    fig, ax = plt.subplots(figsize=(14.5, 8.2))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    # Título general
    ax.text(
        0.5, 0.972,
        "Flujo de Desacoplamiento Software–Hardware: De PyTorch QAT a C++ (libfranka) y FPGA (DE25-Nano)",
        ha="center", va="top", fontsize=13.5, fontweight="bold", color=NAVY
    )
    ax.text(
        0.5, 0.938,
        "Python opera únicamente offline (RTX 4070 Ti); en el lazo de 1 kHz solo corren C++17 estático y lógica SystemVerilog sin ONNX ni punto flotante",
        ha="center", va="top", fontsize=9.2, color=MUTED, style="italic"
    )

    # 3 contenedores de columna (zonas)
    zones = [
        (0.015, 0.055, 0.295, 0.855, "1. ENTRENAMIENTO OFFLINE (Python / GPU)", "#EFF6FF", BLUE_DARK),
        (0.335, 0.055, 0.300, 0.855, "2. ARTEFACTOS EXPORTADOS (Puente Puro)", "#FFFBEB", AMBER_DARK),
        (0.660, 0.055, 0.325, 0.855, "3. EJECUCIÓN EN TIEMPO REAL (1 kHz)", "#F0FDFA", TEAL_DARK),
    ]
    for x, y, w, h, lbl, fc, ec in zones:
        bg = FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.005,rounding_size=0.015",
            facecolor=fc, edgecolor=ec, linewidth=1.6, linestyle="--", zorder=1
        )
        ax.add_patch(bg)
        ax.text(
            x + w / 2.0, y + h - 0.016, lbl,
            ha="center", va="top", fontsize=9.5, fontweight="bold", color=ec, zorder=2
        )

    # --- COLUMNA 1: PYTHON OFFLINE ---
    draw_box(
        ax, 0.032, 0.725, 0.260, 0.140,
        "Dataset a 1 kHz (Partición sin Fuga)",
        "• 35 entradas: [q, dq, e, de, ddq_d]\n"
        "• 7 salidas: tau_maestro (sin g(q))\n"
        "• Partición por trajectory_id completo:\n"
        "  70% Train | 15% Val | 15% Test",
        fc="white", ec=BLUE_DARK, title_color=BLUE_DARK, align="left", body_fs=7.7
    )
    draw_box(
        ax, 0.032, 0.520, 0.260, 0.165,
        "Entrenamiento QAT (PyTorch CUDA)",
        "• 10 arquitecturas (A1–A10) en paralelo\n"
        "• Fase 1 (60%): Convergencia FP32\n"
        "• Calibración P99.95 de ReLU -> uint8\n"
        "• Fase 2 (40%): Ajuste fino QAT (STE)\n"
        "• Salida: A*_qat.pt (checkpoint PyTorch)",
        fc="white", ec=BLUE_DARK, title_color=BLUE_DARK, align="left", body_fs=7.7
    )
    draw_box(
        ax, 0.032, 0.320, 0.260, 0.155,
        "Cuantizador de Entrada (Solo Train)",
        "• input_quantizer.npz (compartido por A1–A10)\n"
        "• mu[35] = media de cada canal en Train\n"
        "• r[35]  = percentil 99.9% de |x - mu|\n"
        "• k[35]  = 127 / r  (pre-fusionado offline)",
        fc=BLUE_SOFT, ec=BLUE_DARK, title_color=BLUE_DARK, align="left", body_fs=7.6
    )
    draw_box(
        ax, 0.032, 0.095, 0.260, 0.180,
        "Exportación a Enteros Puros",
        "• A*_integer_only.npz (NumPy sin PyTorch)\n"
        "• W: int8 [-127, 127] (zp = 0)\n"
        "• b: int32 (escala S_in · S_w)\n"
        "• Re-escalado: (M0, shift_n) por capa\n"
        "• Validado en lazo cerrado MuJoCo 1 kHz\n"
        "  -> Selección Top 5 Pareto (A1,A2,A3,A9,A10)",
        fc=BLUE_SOFT, ec=BLUE_DARK, title_color=BLUE_DARK, align="left", body_fs=7.5
    )

    draw_arrow(ax, (0.162, 0.725), (0.162, 0.688), color=BLUE_DARK)
    draw_arrow(ax, (0.162, 0.520), (0.162, 0.478), color=BLUE_DARK)
    draw_arrow(ax, (0.162, 0.320), (0.162, 0.278), color=BLUE_DARK)

    # --- COLUMNA 2: ARTEFACTOS EXPORTADOS ---
    draw_box(
        ax, 0.352, 0.695, 0.266, 0.170,
        "input_scaler.txt  (Para la PC C++)",
        "• Texto plano con solo 70 flotantes:\n"
        "  35 valores mu[i] + 35 valores k[i]\n"
        "• ÚNICO archivo válido para las 10 redes\n"
        "• Se carga 1 vez al arrancar el binario;\n"
        "  cero recálculo de escalas a 1 kHz",
        fc="white", ec=AMBER_DARK, title_color=AMBER_DARK, align="left", body_fs=7.6
    )
    draw_box(
        ax, 0.352, 0.490, 0.266, 0.165,
        "Tablas Hexadecimales  *.mem",
        "• fc*_w.mem: pesos int8 en hex (2 dígitos, 1 B)\n"
        "  ej. -12 -> F4, +35 -> 23 (complemento a 2)\n"
        "• fc*_b.mem: sesgos int32 en hex (8 dígitos)\n"
        "• Quartus inicializa la BRAM M20K vía\n"
        "  $readmemh(\"A2_fc1_w.mem\", rom);",
        fc="white", ec=AMBER_DARK, title_color=AMBER_DARK, align="left", body_fs=7.5
    )
    draw_box(
        ax, 0.352, 0.285, 0.266, 0.165,
        "Parámetros RTL  arch_params.svh",
        "• Dimensiones exactas de cada topología:\n"
        "  IN_DIM=35, H1, H2, ..., OUT_DIM=7\n"
        "• Bandera HAS_SKIP (1 para A9 ResMLP)\n"
        "• Constantes M0 y SHIFT por capa\n"
        "• Cambia de red sin reescribir el motor RTL",
        fc="white", ec=AMBER_DARK, title_color=AMBER_DARK, align="left", body_fs=7.5
    )
    draw_box(
        ax, 0.352, 0.095, 0.266, 0.150,
        "Vectores Dorados  test_vectors.mem",
        "• 1,000 entradas reales int8 de Test\n"
        "• 1,000 salidas exactas int16 de Python\n"
        "• Testbench RTL exige error = 0 LSB\n"
        "  antes de sintetizar el bitstream",
        fc=AMBER_SOFT, ec=AMBER_DARK, title_color=AMBER_DARK, align="left", body_fs=7.6
    )

    # Flechas Columna 1 -> Columna 2
    draw_arrow(ax, (0.294, 0.420), (0.350, 0.770), color=AMBER_DARK, rad=-0.12)
    draw_arrow(ax, (0.294, 0.210), (0.350, 0.565), color=AMBER_DARK, rad=-0.08)
    draw_arrow(ax, (0.294, 0.185), (0.350, 0.365), color=AMBER_DARK, rad=-0.03)
    draw_arrow(ax, (0.294, 0.155), (0.350, 0.165), color=AMBER_DARK)

    # --- COLUMNA 3: TIEMPO REAL 1 kHz ---
    draw_box(
        ax, 0.678, 0.595, 0.290, 0.270,
        "PC del Laboratorio (C++17 + libfranka)",
        "Ejecutable ./panda_controller (cero Python/ROS):\n"
        "1. Lee q, dq a 1 kHz de libfranka 0.9.0-1\n"
        "2. Calcula e = q_d - q,  de = dq_d - dq\n"
        "3. Cuantiza en O(35) usando input_scaler.txt:\n"
        "   q_in[i] = clip(round((x[i]-mu[i])*k[i]),-127,127)\n"
        "4. Empaqueta trama UDP 38 B + CRC-8\n"
        "5. Recibe 17 B -> tau = int16 / 256.0 Nm\n"
        "6. Crossfade (3 s) + Watchdog + limitRate",
        fc="white", ec=TEAL_DARK, title_color=TEAL_DARK, align="left", body_fs=7.5
    )

    draw_box(
        ax, 0.678, 0.320, 0.290, 0.165,
        "DE25-Nano: HPS ARM (Cortex-A76/A55)",
        "• Recibe paquete UDP 38 B por Gigabit Ethernet\n"
        "• Verifica cabecera 0xAA 0x55 y CRC-8\n"
        "• Escribe los 35 bytes int8 al bus AXI / Avalon\n"
        "• Lee los 7 pares int16 del acelerador en ns\n"
        "• Responde paquete UDP 17 B (< 150 µs RTT)",
        fc=TEAL_SOFT, ec=TEAL_DARK, title_color=TEAL_DARK, align="left", body_fs=7.5
    )

    draw_box(
        ax, 0.678, 0.095, 0.290, 0.185,
        "DE25-Nano: Acelerador SystemVerilog",
        "Compilado con Quartus Prime Pro (Agilex 5):\n"
        "• Motor MAC parametrizable (P = 16 o 32 DSPs)\n"
        "• Pesos int8 y sesgos int32 en BRAM M20K\n"
        "• Re-escalado puro (acc * M0) >> shift_n\n"
        "• Latencia en silicio: 1.7 µs (A1) a 68 µs (A10)\n"
        "• Cero punto flotante y cero DDR externa",
        fc="white", ec=PURPLE_DARK, title_color=PURPLE_DARK, align="left", body_fs=7.5
    )

    # Flechas Columna 2 -> Columna 3
    draw_arrow(ax, (0.620, 0.775), (0.676, 0.775), color=TEAL_DARK, label="carga 1 vez", lpos=(0, 0.022), lfs=7.0)
    draw_arrow(ax, (0.620, 0.540), (0.676, 0.235), color=PURPLE_DARK, rad=0.05)
    draw_arrow(ax, (0.620, 0.355), (0.676, 0.195), color=PURPLE_DARK, rad=0.04)
    draw_arrow(ax, (0.620, 0.155), (0.676, 0.155), color=PURPLE_DARK, label="0 LSB", lpos=(0, 0.020), lfs=7.0)

    # Flechas internas Columna 3 (UDP bidireccional y AXI bidireccional)
    draw_arrow(ax, (0.765, 0.593), (0.765, 0.488), color=TEAL_DARK, lw=1.8, label="UDP 38 B", lpos=(-0.052, 0.0), lfs=7.2)
    draw_arrow(ax, (0.880, 0.488), (0.880, 0.593), color=GREEN_DARK, lw=1.8, label="UDP 17 B", lpos=(0.052, 0.0), lfs=7.2)

    draw_arrow(ax, (0.765, 0.318), (0.765, 0.283), color=PURPLE_DARK, lw=1.8)
    draw_arrow(ax, (0.880, 0.283), (0.880, 0.318), color=PURPLE_DARK, lw=1.8)
    ax.text(0.823, 0.300, "AXI / Avalon (ns)", ha="center", va="center", fontsize=7.2, fontweight="bold", color=PURPLE_DARK)

    # Nota al pie
    ax.text(
        0.5, 0.022,
        "Ventaja clave para pruebas físicas (Fases 3 y 4): cambiar de red en la FPGA solo requiere cargar otro bitstream (.mem + .svh), sin recompilar C++ ni cambiar input_scaler.txt.",
        ha="center", va="center", fontsize=8.4, fontweight="bold", color=NAVY,
        bbox=dict(boxstyle="round,pad=0.35", fc="#F1F5F9", ec=BORDER_GRAY, lw=1.0)
    )

    out = FIG_DIR / "arquitectura_exportacion_python_fpga_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


# =============================================================================
# FIGURA 2: Anatomía a Nivel de Bits de una Capa Integer-Only + Tramas 38B/17B
# =============================================================================
def generate_fig2_layer_and_frames():
    fig, ax = plt.subplots(figsize=(14.5, 8.6))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    ax.text(
        0.5, 0.975,
        "Anatomía Hardware de la Inferencia Integer-Only en FPGA y Tramas Binarias PC ↔ DE25-Nano",
        ha="center", va="top", fontsize=13.5, fontweight="bold", color=NAVY
    )
    ax.text(
        0.5, 0.942,
        "Representación exacta de matrices en BRAM M20K, anchos de bit por etapa, re-escalado entero sin punto flotante y empaquetado seguro con CRC-8",
        ha="center", va="top", fontsize=9.0, color=MUTED, style="italic"
    )

    # ---- SECCIÓN SUPERIOR: DATAPATH DE UNA CAPA EN FPGA ----
    top_bg = FancyBboxPatch(
        (0.015, 0.385), 0.970, 0.530,
        boxstyle="round,pad=0.005,rounding_size=0.015",
        facecolor="#F8FAFC", edgecolor=BLUE_DARK, linewidth=1.5, zorder=1
    )
    ax.add_patch(top_bg)
    ax.text(
        0.032, 0.900,
        "(a) Flujo de Datos Bit-a-Bit del Motor Matricial Parametrizable (Aritmética 100% Entera)",
        ha="left", va="top", fontsize=10.2, fontweight="bold", color=BLUE_DARK, zorder=2
    )

    # 1. Vector de entrada q_in
    draw_box(
        ax, 0.030, 0.655, 0.145, 0.215,
        "Vector Entrada",
        "Capa 1:\n  int8 [-127, 127]\n  N_in = 35, Z = 0\n\nCapas ocultas l≥2:\n  uint8 [0, 255]\n  (post-ReLU, Z = 0)",
        fc=BLUE_SOFT, ec=BLUE_DARK, title_color=BLUE_DARK, align="left", body_fs=7.5
    )

    # 2. Matriz de Pesos W en BRAM (con ilustración visual de matriz)
    w_box = FancyBboxPatch(
        (0.030, 0.410), 0.195, 0.215,
        boxstyle="round,pad=0.004,rounding_size=0.010",
        facecolor="white", edgecolor=AMBER_DARK, linewidth=1.4, zorder=3
    )
    ax.add_patch(w_box)
    ax.text(0.127, 0.614, "Matriz W en BRAM (*.mem)", ha="center", va="top", fontsize=8.8, fontweight="bold", color=AMBER_DARK, zorder=4)
    ax.text(0.127, 0.587, "int8 simétrico [-127, 127], Z_w = 0", ha="center", va="top", fontsize=7.3, color=SLATE, zorder=4)
    # Mini cuadrícula de matriz W (fila-mayor)
    grid_vals = [
        ["+35 (23)", "-12 (F4)", "...", "+08 (08)"],
        ["-41 (D7)", "+19 (13)", "...", "-03 (FD)"],
        ["   ...", "   ...", "...", "   ..."],
        ["+14 (0E)", "-27 (E5)", "...", "+62 (3E)"],
    ]
    gx0, gy0, cw, ch = 0.039, 0.535, 0.044, 0.025
    for r in range(4):
        for c in range(4):
            rect = Rectangle(
                (gx0 + c * cw, gy0 - r * ch), cw, ch,
                facecolor=AMBER_SOFT if r != 2 else "#F1F5F9",
                edgecolor=AMBER_DARK, linewidth=0.6, zorder=4
            )
            ax.add_patch(rect)
            ax.text(
                gx0 + c * cw + cw / 2.0, gy0 - r * ch + ch / 2.0,
                grid_vals[r][c], ha="center", va="center", fontsize=6.1,
                fontfamily="monospace", color=NAVY, zorder=5
            )
    ax.text(0.127, 0.422, "Dimensión: N_out × N_in (1 byte/peso)", ha="center", va="bottom", fontsize=7.2, color=MUTED, zorder=4)

    # 3. Vector de Sesgos b en BRAM
    draw_box(
        ax, 0.250, 0.410, 0.165, 0.135,
        "Sesgos b (*.mem)",
        "• Tipo: int32 (4 bytes/neurona)\n"
        "• Escala: S_acc = S_in · S_w\n"
        "• Pre-carga directa al acumulador\n"
        "  al iniciar cada neurona j",
        fc=AMBER_SOFT, ec=AMBER_DARK, title_color=AMBER_DARK, align="left", body_fs=7.3
    )

    # 4. Arreglo MAC paralelo + Acumulador int32
    draw_box(
        ax, 0.246, 0.600, 0.228, 0.270,
        "Arreglo MAC Paralelo (DSPs 18×19)",
        "P = 16 o 32 multiplicadores en paralelo\n"
        "Producto entero: int8 × int8/uint8 -> int16\n\n"
        "Acumulador exacto en int32:\n"
        "  acc_j = b_q[j] + Σ W_q[j,i] · q_in[i]\n\n"
        "Seguridad contra overflow:\n"
        "  max|Σ| ≤ 256×127×255 ≈ 8.3×10⁶\n"
        "  << 2³¹-1 (2.14×10⁹)  =>  0 overflow",
        fc="white", ec=PURPLE_DARK, title_color=PURPLE_DARK, align="left", title_fs=8.5, body_fs=7.4
    )

    # 5. Re-escalado entero puro (M0, shift_n)
    draw_box(
        ax, 0.515, 0.600, 0.238, 0.270,
        "Re-escalado Entero (Sin FP32)",
        "Constantes en arch_params.svh:\n"
        "  M0 (15 bits sin signo) y shift_n\n"
        "  tales que M0 / 2^n ≈ (S_in·S_w)/S_out\n\n"
        "1) Capa oculta: ReLU primero:\n"
        "   acc_r = max(acc_j, 0)\n"
        "2) Producto int48 + redondeo half-up:\n"
        "   y = (acc_r · M0 + 2^(n-1)) >>> n\n"
        "   Idéntico bit-a-bit a Python (0 LSB)",
        fc=PURPLE_SOFT, ec=PURPLE_DARK, title_color=PURPLE_DARK, align="left", title_fs=8.8, body_fs=7.4
    )

    # 5b. Recuadro especial A9 ResMLP (atajo entero)
    draw_box(
        ax, 0.515, 0.410, 0.238, 0.150,
        "Bloque Residual A9 (HAS_SKIP = 1)",
        "• Solo en Capa 2 de A9 (128 -> 128):\n"
        "  h1_s = (h1 · M0_skip + 2^(ns-1)) >>> ns\n"
        "  h2   = clip(y_main + h1_s, 0, 255)\n"
        "• Preserva términos cuasi-lineales\n"
        "  con aritmética 100% entera",
        fc=TEAL_SOFT, ec=TEAL_DARK, title_color=TEAL_DARK, align="left", title_fs=8.5, body_fs=7.3
    )

    # 6. Salida oculta vs Salida final
    draw_box(
        ax, 0.790, 0.665, 0.175, 0.205,
        "Salida Capa Oculta",
        "Saturación [0, 255]:\n"
        "  h_out -> uint8\n"
        "  (8 bits completos,\n"
        "   Z = 0, sin signo)\n\n"
        "Pasa al buffer de\n"
        "la siguiente capa",
        fc=GREEN_SOFT, ec=GREEN_DARK, title_color=GREEN_DARK, align="left", body_fs=7.5
    )

    draw_box(
        ax, 0.790, 0.410, 0.175, 0.220,
        "Salida Final (7 Pares)",
        "Sin ReLU (con signo):\n"
        "  clip[-32767, +32767]\n"
        "  tau_q -> int16 (Z=0)\n\n"
        "Escala fija S_out:\n"
        "  1 LSB = 1/256 Nm\n"
        "        = 3.91 mNm\n"
        "  Entero 0 == 0.0 Nm",
        fc=RED_SOFT, ec=RED_DARK, title_color=RED_DARK, align="left", body_fs=7.4
    )

    # Flechas del datapath superior
    draw_arrow(ax, (0.177, 0.760), (0.248, 0.760), color=BLUE_DARK)
    draw_arrow(ax, (0.227, 0.560), (0.248, 0.675), color=AMBER_DARK)
    draw_arrow(ax, (0.332, 0.548), (0.332, 0.598), color=AMBER_DARK)
    draw_arrow(ax, (0.472, 0.735), (0.513, 0.735), color=PURPLE_DARK, label="int32", lpos=(0, 0.024), lfs=7.2)
    draw_arrow(ax, (0.632, 0.563), (0.632, 0.598), color=TEAL_DARK, style="<|-|>")
    draw_arrow(ax, (0.752, 0.770), (0.788, 0.770), color=GREEN_DARK)
    draw_arrow(ax, (0.752, 0.640), (0.788, 0.540), color=RED_DARK)

    # ---- SECCIÓN INFERIOR: TRAMAS BINARIAS UDP 38 B y 17 B ----
    bot_bg = FancyBboxPatch(
        (0.015, 0.030), 0.970, 0.325,
        boxstyle="round,pad=0.005,rounding_size=0.015",
        facecolor="#FFFFFF", edgecolor=TEAL_DARK, linewidth=1.5, zorder=1
    )
    ax.add_patch(bot_bg)
    ax.text(
        0.032, 0.340,
        "(b) Empaquetado Binario Fijo Invariante por Arquitectura — Ethernet Gigabit UDP (Protección contra Desfasaje)",
        ha="left", va="top", fontsize=10.2, fontweight="bold", color=TEAL_DARK, zorder=2
    )

    # Trama 1: PC -> FPGA (38 bytes)
    ax.text(0.032, 0.295, "Paquete PC → FPGA (38 bytes totales):", ha="left", va="center", fontsize=8.8, fontweight="bold", color=NAVY)
    tx_fields = [
        ("0xAA\n1 B", 0.055, "#E2E8F0", SLATE),
        ("0x55\n1 B", 0.055, "#E2E8F0", SLATE),
        ("q (7×int8)\n7 B", 0.145, BLUE_SOFT, BLUE_DARK),
        ("dq (7×int8)\n7 B", 0.145, BLUE_SOFT, BLUE_DARK),
        ("e = q_d - q\n7 B (int8)", 0.145, TEAL_SOFT, TEAL_DARK),
        ("de = dq_d - dq\n7 B (int8)", 0.145, TEAL_SOFT, TEAL_DARK),
        ("ddq_d (7×int8)\n7 B", 0.145, PURPLE_SOFT, PURPLE_DARK),
        ("CRC-8\n1 B", 0.075, RED_SOFT, RED_DARK),
    ]
    cx = 0.032
    y_tx, h_pkt = 0.215, 0.060
    for lbl, w, fc, ec in tx_fields:
        rect = Rectangle((cx, y_tx), w, h_pkt, facecolor=fc, edgecolor=ec, linewidth=1.2, zorder=3)
        ax.add_patch(rect)
        ax.text(cx + w / 2.0, y_tx + h_pkt / 2.0, lbl, ha="center", va="center", fontsize=7.6, fontweight="bold", color=NAVY, zorder=4)
        cx += w

    # Trama 2: FPGA -> PC (17 bytes)
    ax.text(0.032, 0.175, "Paquete FPGA → PC (17 bytes totales):", ha="left", va="center", fontsize=8.8, fontweight="bold", color=NAVY)
    rx_fields = [
        ("0xAA\n1 B", 0.055, "#E2E8F0", SLATE),
        ("0x55\n1 B", 0.055, "#E2E8F0", SLATE),
        ("tau_1\n2 B (int16)", 0.095, AMBER_SOFT, AMBER_DARK),
        ("tau_2\n2 B (int16)", 0.095, AMBER_SOFT, AMBER_DARK),
        ("tau_3\n2 B (int16)", 0.095, AMBER_SOFT, AMBER_DARK),
        ("tau_4\n2 B (int16)", 0.095, AMBER_SOFT, AMBER_DARK),
        ("tau_5\n2 B (int16)", 0.095, GREEN_SOFT, GREEN_DARK),
        ("tau_6\n2 B (int16)", 0.095, GREEN_SOFT, GREEN_DARK),
        ("tau_7\n2 B (int16)", 0.095, GREEN_SOFT, GREEN_DARK),
        ("CRC-8\n1 B", 0.075, RED_SOFT, RED_DARK),
    ]
    cx = 0.032
    y_rx = 0.095
    for lbl, w, fc, ec in rx_fields:
        rect = Rectangle((cx, y_rx), w, h_pkt, facecolor=fc, edgecolor=ec, linewidth=1.2, zorder=3)
        ax.add_patch(rect)
        ax.text(cx + w / 2.0, y_rx + h_pkt / 2.0, lbl, ha="center", va="center", fontsize=7.4, fontweight="bold", color=NAVY, zorder=4)
        cx += w

    ax.text(
        0.5, 0.058,
        "Polinomio CRC-8 = 0x07 | Little-endian en int16 | Si CRC falla o timeout > 350 µs, C++ mantiene el último par válido y tras 3 fallos seguidos activa el Software Watchdog.",
        ha="center", va="center", fontsize=8.0, color=SLATE, style="italic"
    )

    out = FIG_DIR / "estructura_entera_capa_fpga_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


# =============================================================================
# FIGURA 3: Matriz de 10 Arquitecturas, Desglose Exacto de BRAM y Top 5 Pareto
# =============================================================================
def generate_fig3_arch_matrix():
    df = pd.read_csv(WS_DIR / "ml_qat" / "results_v2" / "pareto_10_architectures.csv")
    top5 = {"A1", "A2", "A3", "A9", "A10"}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 6.2), gridspec_kw={"width_ratios": [1.15, 1.0]})
    fig.patch.set_facecolor("white")
    fig.suptitle(
        "Embudo Experimental (A1–A10): Desglose Exacto de Memoria BRAM vs. Desempeño en Lazo Cerrado (v2)",
        fontsize=13.0, fontweight="bold", color=NAVY, y=0.98
    )

    y = np.arange(len(df))[::-1]
    labels = [
        f"{r['arch_id']} {'★' if r['arch_id'] in top5 else ' '} ({r['hidden']})"
        for _, r in df.iterrows()
    ]
    w_kb = df["weights_int8"].values / 1024.0
    b_kb = (df["biases_int32"].values * 4.0) / 1024.0
    tot_kb = df["bram_kb"].values

    # Panel Izquierdo: BRAM Exacta (Pesos int8 + Sesgos int32) vs capacidad DE25-Nano (1,052 KB)
    ax1.barh(y, w_kb, height=0.62, color=BLUE_DARK, label="Pesos int8 (1 B/peso)", alpha=0.90)
    ax1.barh(y, b_kb, left=w_kb, height=0.62, color=AMBER_DARK, label="Sesgos int32 (4 B/sesgo)", alpha=0.90)
    ax1.axvline(1052.5, color=RED_DARK, linestyle="--", linewidth=1.6, label="BRAM interna DE25-Nano (1,052 KB)")
    ax1.set_xscale("log")
    ax1.set_xlim(1.5, 2200)
    ax1.set_yticks(y)
    ax1.set_yticklabels(labels, fontsize=8.8, fontweight="bold")
    ax1.set_xlabel("Huella de Memoria en BRAM Interna [KB, escala logarítmica]", fontsize=9.5, fontweight="bold")
    ax1.set_title("(a) Memoria Exacta en Silicio (100% en BRAM M20K)", fontsize=10.5, fontweight="bold", color=NAVY)
    ax1.grid(True, which="both", axis="x", alpha=0.3)

    for yi, kb, pct in zip(y, tot_kb, tot_kb / 1052.5 * 100.0):
        ax1.text(kb * 1.15, yi, f"{kb:.2f} KB ({pct:.1f}%)", va="center", ha="left", fontsize=7.8, fontweight="bold", color=NAVY)
    ax1.legend(loc="upper right", fontsize=8.0, framealpha=0.95)

    # Panel Derecho: Seguimiento en Lazo Cerrado (mrad) y Latencia Estimada FPGA (us @ P=16, 100 MHz)
    cl_rmse = df["cl_rmse_mrad"].values
    lat_us = df["est_us_100mhz_p16"].values
    colors = [TEAL_DARK if aid in top5 else "#94A3B8" for aid in df["arch_id"]]

    ax2.barh(y, cl_rmse, height=0.62, color=colors, edgecolor=NAVY, linewidth=0.7)
    ax2.set_xlim(0, 10.6)
    ax2.set_yticks(y)
    ax2.set_yticklabels([r["arch_id"] for _, r in df.iterrows()], fontsize=8.8, fontweight="bold")
    ax2.set_xlabel("RMSE en Lazo Cerrado MuJoCo 1 kHz (Integer-Only) [mrad]", fontsize=9.5, fontweight="bold")
    ax2.set_title("(b) Precisión en Lazo Cerrado y Latencia Estimada (★ = Top 5)", fontsize=10.5, fontweight="bold", color=NAVY)
    ax2.grid(True, axis="x", alpha=0.3)

    for yi, rmse, us, aid in zip(y, cl_rmse, lat_us, df["arch_id"]):
        tag = f"{rmse:.2f} mrad | {us:.2f} µs"
        ax2.text(rmse + 0.14, yi, tag, va="center", ha="left", fontsize=7.9,
                 fontweight="bold" if aid in top5 else "normal",
                 color=TEAL_DARK if aid in top5 else SLATE)

    fig.text(
        0.5, 0.012,
        "★ Top 5 Pareto seleccionado para síntesis en DE25-Nano: A1 (mínimo silicio), A2 (mejor precisión/BRAM), A3 (mínima profundidad), A9 (ResMLP residual) y A10 (techo 6.09 mrad). Todas con 0 colisiones.",
        ha="center", va="center", fontsize=8.3, color=SLATE, style="italic"
    )
    fig.tight_layout(rect=[0, 0.035, 1, 0.94])

    out = FIG_DIR / "matriz_arquitecturas_y_bram_tt2.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    print(f"Generada: {out}")


if __name__ == "__main__":
    generate_fig1_export_pipeline()
    generate_fig2_layer_and_frames()
    generate_fig3_arch_matrix()
