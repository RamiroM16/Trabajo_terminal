"""Genera 4 figuras académicas adicionales de alta resolución (200 DPI) para TT2:

4. flujo_llamadas_scripts_tt2.png
   Mapa completo de llamadas entre scripts (sim/, ml_qat/, fpga/, cpp_libfranka/)
   mostrando qué envía y qué recibe cada módulo de principio a fin.

5. arquitectura_rtl_completa_de25_tt2.png
   Diagrama RTL completo del acelerador SystemVerilog: esclavo Avalon-MM (mapa de
   registros 32-bit), encadenamiento parametrizable panda_mlp_core (con atajo A9)
   y máquina de estados finita (FSM de 5 estados) de mlp_layer_mac.

6. estructura_interna_archivos_mem_tt2.png
   Explicación visual con datos REALES de A2 (fc1_w.mem, fc1_b.mem, arch_params.svh
   y test_vectors_*.mem): cómo se empaqueta la matriz W_int8 en palabras de 128 bits
   (P=16 lanes), padding de 35->48, complemento a dos y lectura vía $readmemh.

7. verificacion_rtl_latencia_y_0lsb_tt2.png
   Resultados reales de verificación RTL en Verilator 5.055 (0 LSB en 42,000 salidas):
   latencia exacta @ 100 MHz / 200 MHz y presupuesto temporal de ciclo de 1 kHz (1,000 µs).
"""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
import numpy as np
import pandas as pd

FIG_DIR = Path(__file__).resolve().parent
WS_DIR = FIG_DIR.parent

NAVY = "#0F172A"
SLATE = "#334155"
MUTED = "#64748B"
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
BORDER = "#CBD5E1"


def box(ax, x, y, w, h, title, body="", fc="white", ec=SLATE, tc=NAVY, bc=SLATE,
        lw=1.35, tfs=8.6, bfs=7.2, rad=0.011, align="left", mono_body=False,
        title_pad=0.014, body_pad=0.040, linespacing=1.28):
    p = FancyBboxPatch(
        (x, y), w, h,
        boxstyle=f"round,pad=0.004,rounding_size={rad}",
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3
    )
    ax.add_patch(p)
    if body:
        ax.text(x + w / 2.0, y + h - title_pad, title, ha="center", va="top",
                fontsize=tfs, fontweight="bold", color=tc, zorder=4)
        tx = x + w / 2.0 if align == "center" else x + 0.009
        ax.text(tx, y + h - body_pad, body, ha=align, va="top", fontsize=bfs, color=bc,
                linespacing=linespacing, family=("monospace" if mono_body else "sans-serif"), zorder=4)
    else:
        ax.text(x + w / 2.0, y + h / 2.0, title, ha="center", va="center",
                fontsize=tfs, fontweight="bold", color=tc, zorder=4)


def arrow(ax, p1, p2, color=SLATE, lw=1.5, style="-|>", rad=0.0, label="", lpos=(0, 0), lfs=6.8):
    a = FancyArrowPatch(
        p1, p2, connectionstyle=f"arc3,rad={rad}", arrowstyle=style,
        mutation_scale=12, linewidth=lw, color=color, zorder=5
    )
    ax.add_patch(a)
    if label:
        mx = (p1[0] + p2[0]) / 2.0 + lpos[0]
        my = (p1[1] + p2[1]) / 2.0 + lpos[1]
        ax.text(mx, my, label, ha="center", va="center", fontsize=lfs, fontweight="bold",
                color=color, bbox=dict(boxstyle="round,pad=0.16", fc="white", ec=color, lw=0.65, alpha=0.97),
                zorder=7)


def poly_arrow(ax, pts, color=SLATE, lw=1.5, style="-|>", label="", label_xy=None, lfs=6.8, rot=0):
    """Dibuja una flecha ortogonal limpia siguiendo una lista de vértices (x, y)."""
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    if len(pts) > 2:
        ax.plot(xs[:-1], ys[:-1], color=color, linewidth=lw, solid_capstyle="round",
                solid_joinstyle="round", zorder=5)
    a = FancyArrowPatch(
        pts[-2], pts[-1], arrowstyle=style, mutation_scale=12,
        linewidth=lw, color=color, zorder=5
    )
    ax.add_patch(a)
    if label and label_xy is not None:
        ax.text(label_xy[0], label_xy[1], label, ha="center", va="center",
                fontsize=lfs, fontweight="bold", color=color, rotation=rot,
                bbox=dict(boxstyle="round,pad=0.16", fc="white", ec=color, lw=0.65, alpha=0.97),
                zorder=7)


# =============================================================================
# FIGURA 4: Mapa Completo de Llamadas entre Scripts (sim -> ml_qat -> fpga -> lab)
# =============================================================================
def generate_fig4_script_call_graph():
    fig, ax = plt.subplots(figsize=(15.6, 9.8))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    ax.text(0.51, 0.985,
            "Mapa Completo de Llamadas entre Scripts y Flujo de Datos en franka_fpga_ws/",
            ha="center", va="top", fontsize=13.5, fontweight="bold", color=NAVY)
    ax.text(0.51, 0.955,
            "Interacción exacta entre módulos librería, scripts ejecutables y artefactos generados en Simulación, QAT, RTL y Laboratorio",
            ha="center", va="top", fontsize=9.0, color=MUTED, style="italic")

    # 4 carriles horizontales con pestaña vertical a la izquierda (estilo BPMN limpio)
    # Dejando x=0.006..0.032 libre como canal de retorno vertical para datos reales
    lanes = [
        (0.738, 0.192, "ETAPA A\nSimulación\n1 kHz\n(sim/)", "#EFF6FF", BLUE_SOFT, BLUE_DARK),
        (0.510, 0.192, "ETAPA B\nQAT + Pareto\n(ml_qat/)", "#FFFBEB", AMBER_SOFT, AMBER_DARK),
        (0.282, 0.192, "ETAPA C\nExport + RTL\n(fpga/)", "#F5F3FF", PURPLE_SOFT, PURPLE_DARK),
        (0.054, 0.192, "ETAPA D\nLaboratorio\n(libfranka +\nDE25-Nano)", "#F0FDFA", TEAL_SOFT, TEAL_DARK),
    ]
    for ly, lh, lbl, fc, tab_fc, ec in lanes:
        p = FancyBboxPatch((0.038, ly), 0.948, lh, boxstyle="round,pad=0.003,rounding_size=0.011",
                           facecolor=fc, edgecolor=ec, linewidth=1.35, linestyle="--", zorder=1)
        ax.add_patch(p)
        tab = FancyBboxPatch((0.042, ly + 0.008), 0.068, lh - 0.016,
                             boxstyle="round,pad=0.002,rounding_size=0.009",
                             facecolor=tab_fc, edgecolor=ec, linewidth=1.2, zorder=2)
        ax.add_patch(tab)
        ax.text(0.076, ly + lh / 2.0, lbl, ha="center", va="center",
                fontsize=7.8, fontweight="bold", color=ec, linespacing=1.25, zorder=3)

    # Coordenadas horizontales uniformes para 4 cajas por carril (x=0.122..0.976)
    c1x, c1w = 0.122, 0.195
    c2x, c2w = 0.348, 0.205
    c3x, c3w = 0.585, 0.188
    c4x, c4w = 0.802, 0.174
    bh = 0.164

    # --- CARRIL A: sim/ ---
    ya = 0.752
    box(ax, c1x, ya, c1w, bh,
        "Módulos Base (Librerías)",
        "• panda_torque_scene.xml (7 GDL)\n"
        "• panda_config.py (límites, Kp/Kd)\n"
        "• trajectory_generator.py\n"
        "  (60% Poly7 + 40% Fourier + Homing)",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.9)

    box(ax, c2x, ya, c2w, bh,
        "panda_simulator.py (Lazo 1 kHz)",
        "• Recibe: segmentos + controller_fn\n"
        "• Extrae M(q), C(q,dq)dq y g(q)\n"
        "• Aplica tau_safe + g(q) a MuJoCo\n"
        "• Registra SOLO tau_maestro (sin g)",
        fc=BLUE_SOFT, ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.9)

    box(ax, c3x, ya, c3w, bh,
        "Scripts Ejecutables sim/",
        "• generate_dataset.py (30 min)\n"
        "• validate_sim_and_plan.py\n"
        "• visualize_sim / compare_visual\n"
        "• check_input_quant_error.py",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.9)

    box(ax, c4x, ya, c4w, bh,
        "Salidas en data/ y sim/",
        "• panda_sim_30min_v2.npz\n"
        "  (X[N,35], Y[N,7], 70/15/15)\n"
        "• *_test_segments.pkl (16 tray.)\n"
        "• sim/diagnostics/*.png",
        fc="#E0F2FE", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.8)

    arrow(ax, (c1x + c1w + 0.003, ya + bh / 2), (c2x - 0.003, ya + bh / 2), color=BLUE_DARK, label="import", lpos=(0, 0.020))
    arrow(ax, (c2x + c2w + 0.003, ya + bh / 2), (c3x - 0.003, ya + bh / 2), color=BLUE_DARK, label="llama", lpos=(0, 0.020))
    arrow(ax, (c3x + c3w + 0.003, ya + bh / 2), (c4x - 0.003, ya + bh / 2), color=BLUE_DARK, label="guarda", lpos=(0, 0.020))

    # --- CARRIL B: ml_qat/ ---
    yb = 0.524
    box(ax, c1x, yb, c1w, bh,
        "data_utils.py",
        "• load_split_dataset(.npz)\n"
        "• select_train_subset (2..21 min)\n"
        "• InputQuantizer.fit(X_train):\n"
        "  mu[35], r=P99.9, k=127/r\n"
        "  (único escalador A1–A10)",
        fc="white", ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.8)

    box(ax, c2x, yb, c2w, bh,
        "architectures.py + quant_ops.py",
        "• Define A1–A10 (QATControllerNet)\n"
        "• QATLinear (int8) + Uint8ReLUQuant\n"
        "• Fase 1: 60 ép FP32 -> calib P99.95\n"
        "• Fase 2: 40 ép QAT -> export entero\n"
        "• IntegerOnlyModel ((acc·M0)>>>n)",
        fc="white", ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.8)

    box(ax, c3x, yb, c3w, bh,
        "train_pareto_and_sufficiency.py",
        "Script maestro (RTX 4070 Ti):\n"
        "1. Estudio 1: suficiencia (6 pts)\n"
        "2. Estudio 2: Pareto A1–A10\n"
        "3. Evalúa offline (Nm) + llama a\n"
        "   panda_simulator (lazo cerrado)",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.8)

    box(ax, c4x, yb, c4w, bh,
        "Salidas ml_qat/results_v2/",
        "• artifacts/A*_qat.pt\n"
        "• artifacts/A*_integer_only.npz\n"
        "• artifacts/input_quantizer.npz\n"
        "• pareto_10_architectures.csv/.png\n"
        "• data_sufficiency_curve.png",
        fc="#FEF9C3", ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.7)

    arrow(ax, (c1x + c1w + 0.003, yb + bh / 2), (c2x - 0.003, yb + bh / 2), color=AMBER_DARK)
    arrow(ax, (c2x + c2w + 0.003, yb + bh / 2), (c3x - 0.003, yb + bh / 2), color=AMBER_DARK)
    arrow(ax, (c3x + c3w + 0.003, yb + bh / 2), (c4x - 0.003, yb + bh / 2), color=AMBER_DARK, label="guarda", lpos=(0, 0.020))

    # Flechas ortogonales limpias en el canal entre A y B (y=0.702..0.738)
    poly_arrow(ax, [(0.889, ya - 0.003), (0.889, 0.720), (0.715, 0.720), (0.715, yb + bh + 0.003)],
               color=BLUE_DARK, label=".npz + .pkl (dataset y test)", label_xy=(0.802, 0.720))
    poly_arrow(ax, [(0.640, yb + bh + 0.003), (0.640, 0.720), (0.450, 0.720), (0.450, ya - 0.003)],
               color=AMBER_DARK, label="evalúa en lazo cerrado", label_xy=(0.545, 0.720))

    # --- CARRIL C: fpga/ ---
    yc = 0.296
    box(ax, c1x, yc, c1w, bh,
        "export_to_fpga.py",
        "Lee A*_integer_only.npz + scaler:\n"
        "• fc*_w.mem (int8, P=16/línea)\n"
        "• fc*_b.mem (int32, 8 hex)\n"
        "• arch_params.svh (M0, SHIFT)\n"
        "• input_scaler.txt (70 floats)",
        fc="white", ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.8)

    box(ax, c2x, yc, c2w, bh,
        "RTL SystemVerilog (fpga/rtl/)",
        "• mlp_layer_mac.sv (P=16 DSPs)\n"
        "  BRAM M20K vía $readmemh\n"
        "• panda_mlp_core.sv (2–5 capas,\n"
        "  atajo residual HAS_SKIP en A9)\n"
        "• panda_mlp_avalon_mm.sv (32-bit)",
        fc=PURPLE_SOFT, ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.8)

    box(ax, c3x, yc, c3w, bh,
        "run_all_rtl_verification.py",
        "• Invoca export_to_fpga.py\n"
        "• Compila RTL + tb_panda_mlp.sv\n"
        "  en Verilator 5.055 (1,000 vec.)\n"
        "• Verifica sintetizabilidad en\n"
        "  Yosys + Slang (0 warnings)",
        fc="white", ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.8)

    box(ax, c4x, yc, c4w, bh,
        "Salidas Verificadas (fpga/)",
        "• generated/{A1,A2,A3,A8,A9,A10}/\n"
        "• rtl_verification_report.csv\n"
        "  (42,000 salidas = 0 LSB error)\n"
        "• quartus/create_de25_project.tcl\n"
        "• quartus/timing.sdc (100 MHz)",
        fc="#F3E8FF", ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.7)

    arrow(ax, (c1x + c1w + 0.003, yc + bh / 2), (c2x - 0.003, yc + bh / 2), color=PURPLE_DARK, label=".mem/.svh", lpos=(0, 0.020))
    arrow(ax, (c2x + c2w + 0.003, yc + bh / 2), (c3x - 0.003, yc + bh / 2), color=PURPLE_DARK, label="simula", lpos=(0, 0.020))
    arrow(ax, (c3x + c3w + 0.003, yc + bh / 2), (c4x - 0.003, yc + bh / 2), color=PURPLE_DARK, label="0 LSB", lpos=(0, 0.020))

    # Flecha ortogonal limpia en el canal entre B y C (y=0.474..0.510)
    poly_arrow(ax, [(0.889, yb - 0.003), (0.889, 0.492), (0.220, 0.492), (0.220, yc + bh + 0.003)],
               color=PURPLE_DARK, label="artifacts/A*_integer_only.npz + input_quantizer.npz", label_xy=(0.555, 0.492))

    # --- CARRIL D: Laboratorio ---
    yd = 0.068
    box(ax, c1x, yd, c1w + 0.022, bh,
        "cpp_libfranka/ (./panda_controller)",
        "• CLASSIC_COLLECT (18 min @ 1 kHz)\n"
        "  -> graba panda_real_18min.csv\n"
        "• SHADOW / FPGA_CONTROL:\n"
        "  lee input_scaler.txt + UDP 38B/17B",
        fc="white", ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.8)

    box(ax, c2x + 0.022, yd, c2w - 0.015, bh,
        "ml_qat/csv_to_dataset_npz.py",
        "• Filtra homing y transition\n"
        "• Parte 70/15/15 por trajectory_id\n"
        "• Genera panda_real_18min.npz\n"
        "  (re-entra directo a Etapa B)",
        fc=TEAL_SOFT, ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.8)

    box(ax, c3x + 0.008, yd, c3w - 0.005, bh,
        "DE25-Nano: fpga_udp_bridge.c",
        "• Corre en HPS ARM (Linux)\n"
        "• UDP 38 B -> /dev/mem mmap\n"
        "• Dispara panda_mlp_avalon_mm\n"
        "• Responde UDP 17 B + CRC-8",
        fc="white", ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.8)

    box(ax, c4x + 0.005, yd, c4w - 0.005, bh,
        "Franka Panda Real (7 GDL)",
        "• libfranka 0.9.0-1 a 1 kHz\n"
        "• Firmware compensa g(q)\n"
        "• Crossfade 3 s + Watchdog\n"
        "• franka::limitRate 1000 Nm/s",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.8)

    arrow(ax, (c1x + c1w + 0.025, yd + bh / 2), (c2x + 0.019, yd + bh / 2), color=TEAL_DARK, label=".csv", lpos=(0, 0.020))
    arrow(ax, (c3x + c3w + 0.006, yd + bh / 2), (c4x + 0.002, yd + bh / 2), color=GREEN_DARK)

    # Flechas ortogonales limpias en el canal entre C y D (y=0.246..0.282)
    poly_arrow(ax, [(0.220, yc - 0.003), (0.220, yd + bh + 0.003)],
               color=AMBER_DARK, label="input_scaler.txt", label_xy=(0.220, 0.264))
    poly_arrow(ax, [(0.889, yc - 0.003), (0.889, 0.264), (0.685, 0.264), (0.685, yd + bh + 0.003)],
               color=PURPLE_DARK, label="bitstream Quartus (.sof/.rbf)", label_xy=(0.787, 0.264))

    # Canal inferior para comunicación bidireccional Ethernet UDP 38B/17B (y=0.024)
    ax.plot([0.230, 0.230, 0.685, 0.685], [yd - 0.003, 0.024, 0.024, yd - 0.003],
            color=TEAL_DARK, lw=1.6, zorder=5)
    ax.add_patch(FancyArrowPatch((0.230, 0.040), (0.230, yd - 0.002), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=TEAL_DARK, zorder=5))
    ax.add_patch(FancyArrowPatch((0.685, 0.040), (0.685, yd - 0.002), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=TEAL_DARK, zorder=5))
    ax.text(0.457, 0.024, "Ethernet Gigabit UDP bidireccional (38 B entrada int8 ↔ 17 B torque int16 + CRC-8)",
            ha="center", va="center", fontsize=6.9, fontweight="bold", color=TEAL_DARK,
            bbox=dict(boxstyle="round,pad=0.18", fc="white", ec=TEAL_DARK, lw=0.7, alpha=0.98), zorder=7)

    # Canal vertical izquierdo (x=0.018): retorno de datos reales panda_real_18min.npz -> Etapa B (entra por arriba de data_utils.py)
    poly_arrow(
        ax,
        [(0.465, yd - 0.003), (0.465, 0.008), (0.018, 0.008), (0.018, 0.720), (0.215, 0.720), (0.215, yb + bh + 0.003)],
        color=GREEN_DARK, lw=1.6,
        label="Reentrenamiento con datos reales (panda_real_18min.npz)",
        label_xy=(0.018, 0.365), lfs=6.8, rot=90
    )

    out = FIG_DIR / "flujo_llamadas_scripts_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


# =============================================================================
# FIGURA 5: Arquitectura RTL Completa (Avalon-MM + panda_mlp_core + FSM)
# =============================================================================
def generate_fig5_rtl_architecture():
    fig, ax = plt.subplots(figsize=(15.8, 9.8))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    ax.text(0.5, 0.985,
            "Arquitectura RTL Completa del Acelerador Neuronal en SystemVerilog (Terasic DE25-Nano)",
            ha="center", va="top", fontsize=13.5, fontweight="bold", color=NAVY)
    ax.text(0.5, 0.955,
            "Jerarquía de módulos: Esclavo Avalon-MM (32-bit) → Núcleo Parametrizable panda_mlp_core → Máquina de Estados (FSM) de mlp_layer_mac",
            ha="center", va="top", fontsize=9.0, color=MUTED, style="italic")

    # ---- NIVEL 1 (IZQUIERDA): ESCLAVO AVALON-MM ----
    p1 = FancyBboxPatch((0.012, 0.432), 0.340, 0.498, boxstyle="round,pad=0.004,rounding_size=0.014",
                        facecolor="#F0FDFA", edgecolor=TEAL_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(p1)
    ax.text(0.182, 0.918, "1. panda_mlp_avalon_mm.sv (Interfaz HPS)",
            ha="center", va="top", fontsize=9.3, fontweight="bold", color=TEAL_DARK, zorder=2)

    box(ax, 0.026, 0.785, 0.312, 0.112,
        "HPS ARM Cortex-A76/A55 (fpga_udp_bridge.c)",
        "• Lightweight HPS-to-FPGA Bridge (bus de 32 bits)\n"
        "• Puertos: avs_address[4:0], avs_write/read,\n"
        "  avs_writedata[31:0], avs_readdata[31:0]",
        fc=TEAL_SOFT, ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.9, title_pad=0.012, body_pad=0.036)

    # Tabla visual de mapa de registros Avalon-MM (2 líneas compactas, 0 desborde)
    ax.text(0.182, 0.764, "Mapa de Registros (Palabras de 32 bits)",
            ha="center", va="center", fontsize=8.3, fontweight="bold", color=NAVY, zorder=4)
    regs = [
        ("0x00", "RW", "CTRL/STATUS\nwr[0]=start | rd[0]=busy, rd[1]=done", AMBER_SOFT, AMBER_DARK),
        ("0x01", "R ", "CYCLE_COUNT\nCiclos exactos medidos en silicio", "#E2E8F0", SLATE),
        ("0x02..0A", "RW", "IN_VEC_PACKED (9×32 bits)\n35 bytes int8 empaquetados (4 B/pal)", BLUE_SOFT, BLUE_DARK),
        ("0x10..12", "R ", "OUT_TAU[0..5] (6 torques int16)\n{tau[1],tau[0]} .. {tau[5],tau[4]}", GREEN_SOFT, GREEN_DARK),
        ("0x13", "R ", "OUT_TAU[6] (7.ª articulación)\n{16'd0, tau[6]} (int16, 1/256 Nm)", GREEN_SOFT, GREEN_DARK),
    ]
    reg_y = 0.742
    for addr, rw, desc, fc, ec in regs:
        r_rect = Rectangle((0.026, reg_y - 0.050), 0.312, 0.050, facecolor=fc, edgecolor=ec, lw=0.95, zorder=3)
        ax.add_patch(r_rect)
        ax.text(0.032, reg_y - 0.025, f"{addr}", ha="left", va="center", fontsize=6.9,
                fontweight="bold", family="monospace", color=NAVY, zorder=4)
        ax.text(0.095, reg_y - 0.025, f"[{rw}]", ha="left", va="center", fontsize=6.8,
                fontweight="bold", family="monospace", color=ec, zorder=4)
        ax.text(0.128, reg_y - 0.025, desc, ha="left", va="center", fontsize=6.4, color=NAVY,
                linespacing=1.22, zorder=4)
        reg_y -= 0.056

    ax.text(0.182, 0.449,
            "Contador hardware interno mide latencia exacta en ciclos\n(ej. A2 = 544 ciclos = 5.44 µs @ 100 MHz)",
            ha="center", va="center", fontsize=7.0, color=SLATE, style="italic", zorder=4)

    # ---- NIVEL 2 (DERECHA): PANDA_MLP_CORE ----
    p2 = FancyBboxPatch((0.392, 0.432), 0.596, 0.498, boxstyle="round,pad=0.004,rounding_size=0.014",
                        facecolor="#EFF6FF", edgecolor=BLUE_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(p2)
    ax.text(0.690, 0.918, "2. panda_mlp_core.sv — Cascada Parametrizable (arch_params.svh: 2 a 5 capas)",
            ha="center", va="top", fontsize=9.3, fontweight="bold", color=BLUE_DARK, zorder=2)

    # Bloques de capas en cascada (fila superior)
    box(ax, 0.408, 0.678, 0.122, 0.205,
        "u_layer1",
        "Siempre activa\n"
        "IN: 35 × int8\n"
        "OUT: H1 × uint8\n"
        "IS_FIRST = 1\n"
        "W: fc1_w.mem\n"
        "b: fc1_b.mem",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.9)

    box(ax, 0.556, 0.678, 0.136, 0.205,
        "u_layer2 (o salida)",
        "Oculta o Salida(A3)\n"
        "IN: H1 × uint8\n"
        "OUT: H2 u8 / 7 i16\n"
        "HAS_SKIP = 1 (A9)\n"
        "W: fc2_w.mem\n"
        "b: fc2_b.mem",
        fc=TEAL_SOFT, ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.9)

    box(ax, 0.718, 0.678, 0.118, 0.205,
        "u_layer3..4",
        "generate if\n"
        "NUM_LAYERS>=3\n"
        "A1,A2,A9: 3 cap.\n"
        "A10: 4 capas\n"
        "A8: 5 capas",
        fc="white", ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.9)

    box(ax, 0.858, 0.678, 0.108, 0.205,
        "Mux Estático",
        "En compilación:\n"
        "NUM_LAYERS\n"
        "selecciona\n"
        "out_tau[0:6]\n"
        "(7 × int16)\n"
        "+ señal done",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.9)

    # Fila inferior dentro de Panel 2 (y=0.490..0.615), dejando canal limpio en y=0.445..0.482 para retorno verde
    box(ax, 0.408, 0.495, 0.305, 0.128,
        "Atajo Residual Entero (Solo A9: HAS_SKIP = 1)",
        "• Conecta l1_u8 (128 × uint8) directo a skip_vec de u_layer2\n"
        "• Suma entera alineada: clip(y_main + (h1·M0_skip)>>>ns, 0, 255)\n"
        "• En A1–A8 y A10, generate omite esta lógica (0 área extra)",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.7, title_pad=0.012, body_pad=0.036)

    box(ax, 0.735, 0.495, 0.228, 0.128,
        "Sincronización Sin Contención",
        "• Secuencial: done(k) -> start(k+1)\n"
        "• busy = l1_busy | l2_busy | ... | l5_busy\n"
        "• Cero arbitraje de bus: latencia fija\n"
        "  determinista ciclo a ciclo",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.7, title_pad=0.012, body_pad=0.036)

    # Flechas entre Nivel 1 y Nivel 2 (rutas limpias en los canales)
    poly_arrow(ax, [(0.340, 0.605), (0.372, 0.605), (0.372, 0.780), (0.406, 0.780)],
               color=TEAL_DARK, label="in_vec[35]\n+ start", label_xy=(0.372, 0.700), lfs=6.6)
    # Retorno verde limpio por debajo de las cajas inferiores de Panel 2 -> OUT_TAU[0..6]
    poly_arrow(ax, [(0.912, 0.675), (0.912, 0.648), (0.976, 0.648), (0.976, 0.456), (0.372, 0.456), (0.372, 0.525), (0.340, 0.525)],
               color=GREEN_DARK, lw=1.6, label="out_tau[0:6] (7 × int16) + pulso done", label_xy=(0.680, 0.456), lfs=6.9)

    arrow(ax, (0.532, 0.780), (0.554, 0.780), color=BLUE_DARK, label="l1_u8", lpos=(0, 0.022))
    arrow(ax, (0.694, 0.780), (0.716, 0.780), color=BLUE_DARK, label="l2_u8", lpos=(0, 0.022))
    arrow(ax, (0.838, 0.780), (0.856, 0.780), color=PURPLE_DARK)

    # Arco de atajo A9 en canal limpio y=0.625..0.675
    poly_arrow(ax, [(0.543, 0.780), (0.543, 0.650), (0.560, 0.650), (0.560, 0.626)],
               color=AMBER_DARK, label="skip_vec (A9)", label_xy=(0.502, 0.650), lfs=6.6)
    arrow(ax, (0.624, 0.626), (0.624, 0.675), color=AMBER_DARK)

    # ---- NIVEL 3 (INFERIOR): FSM DE 5 ESTADOS DE mlp_layer_mac.sv ----
    p3 = FancyBboxPatch((0.012, 0.018), 0.976, 0.392, boxstyle="round,pad=0.004,rounding_size=0.014",
                        facecolor="#FAF5FF", edgecolor=PURPLE_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(p3)
    ax.text(0.500, 0.398, "3. Máquina de Estados Finita (FSM) Interna de mlp_layer_mac.sv — Ejecución Determinista por Neurona y Bloque de P=16 MACs",
            ha="center", va="top", fontsize=9.3, fontweight="bold", color=PURPLE_DARK, zorder=2)

    st_y, st_h = 0.138, 0.180
    box(ax, 0.028, st_y, 0.156, st_h,
        "ST_IDLE (0)",
        "• Espera pulso start\n"
        "• Al recibir start:\n"
        "  j_idx=0, c_idx=0\n"
        "  Lee w_rom[0] y b_rom[0]\n"
        "  (latencia BRAM 1 ciclo)",
        fc="white", ec=SLATE, tc=NAVY, bfs=6.9)

    box(ax, 0.220, st_y, 0.160, st_h,
        "ST_LOAD (1)",
        "• Precarga acumulador:\n"
        "  acc_reg <= b_reg\n"
        "  (sesgo int32 exacto)\n"
        "• Avanza rom_addr\n"
        "  para chunk siguiente",
        fc=BLUE_SOFT, ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.9)

    box(ax, 0.416, st_y, 0.196, st_h,
        "ST_MAC (2)",
        "• En 1 ciclo calcula P=16:\n"
        "  Σ w_lane(i8) × x_ext(i9)\n"
        "• acc_reg += mac_chunk_sum\n"
        "• Repite c_idx = 0..N_CHUNKS-1\n"
        "  (prefetcheando w_rom)",
        fc=PURPLE_SOFT, ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.9)

    box(ax, 0.648, st_y, 0.180, st_h,
        "ST_RESCALE (3)",
        "• ReLU + (acc·M0+half)>>>n\n"
        "• Suma skip si HAS_SKIP=1\n"
        "• Escribe out_u8[j] o out_i16[j]\n"
        "• Si j < OUT_DIM-1:\n"
        "  j++ y precarga w_rom/b_rom",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.9)

    box(ax, 0.864, st_y, 0.108, st_h,
        "ST_DONE (4)",
        "• Emite pulso\n"
        "  done = 1\n"
        "  (1 ciclo)\n"
        "• Regresa a\n"
        "  ST_IDLE",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.9)

    arrow(ax, (0.186, st_y + st_h / 2), (0.218, st_y + st_h / 2), color=SLATE, label="start", lpos=(0, 0.022))
    arrow(ax, (0.382, st_y + st_h / 2), (0.414, st_y + st_h / 2), color=BLUE_DARK)
    arrow(ax, (0.614, st_y + st_h / 2), (0.646, st_y + st_h / 2), color=PURPLE_DARK, label="último\nchunk", lpos=(0, 0.032), lfs=6.4)
    arrow(ax, (0.830, st_y + st_h / 2), (0.862, st_y + st_h / 2), color=GREEN_DARK, label="última\nneurona", lpos=(0, 0.032), lfs=6.4)

    # Retorno superior limpio ST_DONE -> ST_IDLE en canal y=0.352 (bien debajo del título en 0.398)
    poly_arrow(ax, [(0.918, st_y + st_h + 0.003), (0.918, 0.352), (0.106, 0.352), (0.106, st_y + st_h + 0.003)],
               color=GREEN_DARK, lw=1.6,
               label="fin de capa (dispara siguiente capa o señal done global)",
               label_xy=(0.512, 0.352), lfs=7.0)

    # Bucle propio en ST_MAC (siguiente chunk) a y=0.092
    poly_arrow(ax, [(0.560, st_y - 0.003), (0.560, 0.095), (0.468, 0.095), (0.468, st_y - 0.003)],
               color=PURPLE_DARK, lw=1.5,
               label="c_idx < N_CHUNKS-1 (c_idx++)",
               label_xy=(0.514, 0.095), lfs=6.9)

    # Regreso ST_RESCALE -> ST_LOAD (siguiente neurona j++) a y=0.044 (separación amplia)
    poly_arrow(ax, [(0.738, st_y - 0.003), (0.738, 0.044), (0.300, 0.044), (0.300, st_y - 0.003)],
               color=AMBER_DARK, lw=1.6,
               label="j_idx < OUT_DIM-1 (siguiente neurona j++)",
               label_xy=(0.519, 0.044), lfs=7.0)

    out = FIG_DIR / "arquitectura_rtl_completa_de25_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


# =============================================================================
# FIGURA 6: Estructura Interna de los Archivos .mem con Datos REALES de A2
# =============================================================================
def generate_fig6_mem_file_anatomy():
    fig, ax = plt.subplots(figsize=(15.6, 9.8))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    ax.text(0.5, 0.985,
            "Estructura Interna y Generación de Archivos .mem desde PyTorch hasta BRAM M20K (Ejemplo Real: Capa 1 de A2)",
            ha="center", va="top", fontsize=13.0, fontweight="bold", color=NAVY)
    ax.text(0.5, 0.955,
            "Datos reales extraídos de franka_fpga_ws/fpga/generated/A2/ — Empaquetado de 16 pesos/línea (128 bits), padding 35→48 y complemento a dos",
            ha="center", va="top", fontsize=9.0, color=MUTED, style="italic")

    # ---- PANEL (a) SUPERIOR: MATRIZ W_int8 (64 x 35) -> fc1_w.mem (192 líneas de 128 bits) ----
    pa = FancyBboxPatch((0.015, 0.410), 0.970, 0.520, boxstyle="round,pad=0.004,rounding_size=0.014",
                        facecolor="#EFF6FF", edgecolor=BLUE_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(pa)
    ax.text(0.030, 0.918,
            "(a) Pesos en fc1_w.mem: Transformación de Matriz 2D W_int8 (64 × 35) a Palabras Anchas de 128 bits (P = 16 pesos/lectura BRAM)",
            ha="left", va="top", fontsize=9.7, fontweight="bold", color=BLUE_DARK, zorder=2)

    # Paso 1..3
    box(ax, 0.030, 0.695, 0.245, 0.195,
        "1. Matriz W_int8 en A2_integer_only.npz",
        "• Forma: (OUT_DIM=64, IN_DIM=35)\n"
        "• Cada peso: int8 en [-127, +127]\n"
        "• Total pesos reales: 64 × 35 = 2,240 B\n"
        "• Como P=16 y 35 no es múltiplo de 16:\n"
        "  N_CHUNKS = ceil(35 / 16) = 3 palabras\n"
        "  por neurona -> 64 × 3 = 192 líneas",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=7.1)

    box(ax, 0.308, 0.695, 0.315, 0.195,
        "2. División de Fila j=0 (35 pesos) en 3 Chunks",
        "• Chunk 0 (dir. 0): w[0,  0..15] -> 16 pesos reales\n"
        "• Chunk 1 (dir. 1): w[0, 16..31] -> 16 pesos reales\n"
        "• Chunk 2 (dir. 2): w[0, 32..34] ->  3 pesos reales\n"
        "                    + 13 bytes 0x00 (relleno nulo)\n"
        "• Regla de dirección en ROM para neurona j, chunk c:\n"
        "  rom_addr = j * N_CHUNKS + c  (para j=0..63)",
        fc=BLUE_SOFT, ec=BLUE_DARK, tc=BLUE_DARK, bfs=7.1)

    box(ax, 0.655, 0.695, 0.315, 0.195,
        "3. Codificación Hex Complemento a Dos (Python)",
        "Función pack_weights_wide_hex(W_int8, P=16):\n"
        "• Peso positivo: +55 -> 55 & 0xFF = 0x37\n"
        "• Peso negativo: -30 -> (-30)&0xFF = 226 = 0xE2\n"
        "• Orden en la línea (little-endian por lane):\n"
        "  Izquierda = Lane 15 (MSB, bits [127:120])\n"
        "  Derecha   = Lane  0 (LSB, bits [7:0])",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=7.1)

    arrow(ax, (0.277, 0.792), (0.306, 0.792), color=BLUE_DARK)
    arrow(ax, (0.625, 0.792), (0.653, 0.792), color=AMBER_DARK)

    # Bloque visual de líneas REALES de A2/fc1_w.mem (con espacio amplio y 0 solapamiento)
    mem_box = FancyBboxPatch((0.030, 0.486), 0.940, 0.192, boxstyle="round,pad=0.004,rounding_size=0.010",
                             facecolor="white", edgecolor=NAVY, linewidth=1.2, zorder=3)
    ax.add_patch(mem_box)
    ax.text(0.042, 0.668,
            "Contenido REAL de las primeras 4 líneas de franka_fpga_ws/fpga/generated/A2/fc1_w.mem (32 dígitos hex = 128 bits/línea):",
            ha="left", va="top", fontsize=8.0, fontweight="bold", color=NAVY, zorder=4)

    real_lines = [
        ("dir 0 (j=0, c=0):", "E2  00  E3  FD  FC  E3  0A  08  E7  09  DE  F7  2C  27  37  00", "w[0,15]=-30 ... w[0,4]=-9, w[0,3]=+44, w[0,2]=+39, w[0,1]=+55, w[0,0]=0"),
        ("dir 1 (j=0, c=1):", "01  E1  32  F7  F3  07  E2  17  00  03  E1  01  DC  DC  13  11", "w[0,31]=+1  ... w[0,18]=-36, w[0,17]=+19, w[0,16]=+17"),
        ("dir 2 (j=0, c=2):", "00  00  00  00  00  00  00  00  00  00  00  00  00  27  0C  EE", "13 bytes padding (0x00) | w[0,34]=+39 (27), w[0,33]=+12 (0C), w[0,32]=-18 (EE)"),
        ("dir 3 (j=1, c=0):", "EE  DE  FD  FB  F4  16  0F  FE  1B  FF  F2  00  DD  DC  5E  FC", "Inicia neurona j=1: w[1,15]=-18 ... w[1,1]=+94 (5E), w[1,0]=-4 (FC)"),
    ]
    ry = 0.634
    for idx_r, (addr_lbl, hex_str, note_str) in enumerate(real_lines):
        bg_c = "#FEF3C7" if idx_r == 2 else "#F8FAFC"
        rr = Rectangle((0.040, ry - 0.028), 0.920, 0.030, facecolor=bg_c, edgecolor=BORDER, lw=0.65, zorder=4)
        ax.add_patch(rr)
        ax.text(0.046, ry - 0.013, addr_lbl, ha="left", va="center", fontsize=6.9, fontweight="bold", family="monospace", color=BLUE_DARK, zorder=5)
        ax.text(0.168, ry - 0.013, hex_str, ha="left", va="center", fontsize=6.9, fontweight="bold", family="monospace", color=NAVY, zorder=5)
        ax.text(0.562, ry - 0.013, note_str, ha="left", va="center", fontsize=6.6, color=SLATE, zorder=5)
        ry -= 0.036

    # Banda independiente en morado para el código SystemVerilog (cero solapamiento con dir 3)
    sv_pill = FancyBboxPatch((0.030, 0.424), 0.940, 0.044, boxstyle="round,pad=0.003,rounding_size=0.008",
                             facecolor=PURPLE_SOFT, edgecolor=PURPLE_DARK, linewidth=1.1, zorder=3)
    ax.add_patch(sv_pill)
    ax.text(0.500, 0.446,
            "Lectura en SystemVerilog (mlp_layer_mac.sv):   (* romstyle = \"M20K\" *) logic [127:0] w_rom [0:191];   initial $readmemh(`L1_W_FILE, w_rom);   w_lane = signed'(w_word_reg[p*8 +: 8]);",
            ha="center", va="center", fontsize=7.0, fontweight="bold", family="monospace", color=PURPLE_DARK, zorder=5)

    # ---- PANEL (b) INFERIOR: SESGOS fc1_b.mem + arch_params.svh + VECTORES DORADOS ----
    pb = FancyBboxPatch((0.015, 0.018), 0.970, 0.372, boxstyle="round,pad=0.004,rounding_size=0.014",
                        facecolor="#F8FAFC", edgecolor=TEAL_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(pb)
    ax.text(0.030, 0.378,
            "(b) Los Otros 3 Archivos Complementarios que Cierran el Diseño: fc1_b.mem, arch_params.svh y test_vectors_*.mem",
            ha="left", va="top", fontsize=9.7, fontweight="bold", color=TEAL_DARK, zorder=2)

    box(ax, 0.030, 0.038, 0.295, 0.312,
        "fc1_b.mem — Sesgos int32 (64 líneas)",
        "1 línea = 1 sesgo de 32 bits en hex:\n"
        "  dir 0 (j=0): 00000101  ->  +257\n"
        "  dir 1 (j=1): 000003B6  ->  +950\n"
        "  dir 2 (j=2): FFFFFC3B  ->  -965\n"
        "  dir 3 (j=3): 000010A0  -> +4256\n\n"
        "• Escala exacta: S_acc = S_in · S_w\n"
        "• Se precarga en acc_reg en ST_LOAD\n"
        "  antes de sumar los productos MAC.\n"
        "• Ocupa 64 × 4 B = 256 bytes en BRAM.",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=7.1)

    box(ax, 0.352, 0.038, 0.305, 0.312,
        "arch_params.svh — Parámetros de A2",
        "Generado automáticamente por Python:\n"
        "  ARCH_PARALLEL_P = 16;  NUM_LAYERS = 3;\n"
        "  L1_IN_DIM = 35;   L1_OUT_DIM = 64;\n"
        "  L1_M0     = 21897; L1_SHIFT  = 21;\n"
        "  L2_IN_DIM = 64;   L2_OUT_DIM = 32;\n"
        "  L3_IN_DIM = 32;   L3_OUT_DIM = 7;\n"
        "  L3_IS_OUTPUT = 1; `define L1_W_FILE ...\n\n"
        "• El mismo código RTL sintetiza A1, A2,\n"
        "  A3, A8, A9 y A10 cambiando solo este\n"
        "  archivo y la carpeta de archivos .mem.",
        fc=PURPLE_SOFT, ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=7.0)

    box(ax, 0.684, 0.038, 0.286, 0.312,
        "test_vectors_in / gold.mem (0 LSB)",
        "1,000 líneas (3 bordes + 997 de Test):\n"
        "• test_vectors_in.mem (70 hex/línea):\n"
        "  35 bytes int8 empaquetados (in[34]..in[0])\n"
        "• test_vectors_gold.mem (28 hex/línea):\n"
        "  7 × int16 exactos de Python, ej. vec 0:\n"
        "  0001 0001 FFFE 000C 0016 0018 FFF5\n"
        "  -> J1=-11, J2=+24, ..., J7=+1 (LSB)\n\n"
        "• tb_panda_mlp.sv inyecta cada vector por\n"
        "  Avalon-MM y exige MaxErr == 0 LSB.",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=7.0)

    out = FIG_DIR / "estructura_interna_archivos_mem_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


# =============================================================================
# FIGURA 7: Resultados de Verificación RTL (Latencia Real + Presupuesto 1 kHz)
# =============================================================================
def generate_fig7_rtl_verification():
    df = pd.read_csv(WS_DIR / "fpga" / "generated" / "rtl_verification_report.csv")
    df = df.sort_values("rtl_cycles").reset_index(drop=True)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.4, 5.9), gridspec_kw={"width_ratios": [1.12, 1.0]})
    fig.patch.set_facecolor("white")
    fig.suptitle(
        "Verificación RTL Bit-Exact en Verilator 5.055 (P = 16 MACs/ciclo): Latencia Real y Presupuesto de 1 kHz",
        fontsize=12.8, fontweight="bold", color=NAVY, y=0.975
    )

    # Panel (a): Latencia RTL medida @ 100 MHz y @ 200 MHz
    y = np.arange(len(df))[::-1]
    h = 0.35
    ax1.barh(y + h / 2, df["latency_us_100mhz"], height=h, color=BLUE_DARK, label="Latencia RTL @ 100 MHz [µs]")
    ax1.barh(y - h / 2, df["latency_us_200mhz"], height=h, color=TEAL_DARK, label="Latencia RTL @ 200 MHz [µs]")

    ax1.set_yticks(y)
    ax1.set_yticklabels([f"{r['arch_id']} ({r['rtl_cycles']:,d} cyc)" for _, r in df.iterrows()],
                        fontsize=8.8, fontweight="bold")
    ax1.set_xlim(0, 108)
    ax1.set_xlabel("Tiempo de Inferencia Medido en Simulación RTL [µs]", fontsize=9.2, fontweight="bold")
    ax1.set_title("(a) Latencia Exacta en Silicio (6 Arquitecturas, 0 LSB de error)", fontsize=10.0, fontweight="bold", color=NAVY)
    ax1.grid(True, axis="x", alpha=0.3)

    for yi, (_, r) in zip(y, df.iterrows()):
        ax1.text(r["latency_us_100mhz"] + 1.4, yi + h / 2, f"{r['latency_us_100mhz']:.2f} µs",
                 va="center", ha="left", fontsize=7.8, fontweight="bold", color=BLUE_DARK)
        ax1.text(r["latency_us_200mhz"] + 1.4, yi - h / 2, f"{r['latency_us_200mhz']:.2f} µs",
                 va="center", ha="left", fontsize=7.6, color=TEAL_DARK)
    ax1.legend(loc="upper right", fontsize=8.2, framealpha=0.95)

    # Panel (b): Presupuesto de Tiempo del Ciclo de Control de 1 kHz (Top 5 Pareto)
    cases = [
        ("A1 (2.61 KB)\n@ 100 MHz", 3.20),
        ("A2 (4.83 KB)\n@ 100 MHz", 5.44),
        ("A3 (5.79 KB)\n@ 100 MHz", 7.13),
        ("A9 ResMLP\n@ 100 MHz", 19.94),
        ("A10 (108 KB)\n@ 100 MHz", 82.67),
    ]
    yb = np.arange(len(cases))[::-1]
    pc_overhead = 25.0
    udp_rtt = 120.0

    rtl_vals = np.array([c[1] for c in cases])
    pc_vals = np.full(len(cases), pc_overhead)
    udp_vals = np.full(len(cases), udp_rtt)
    slack_vals = 1000.0 - (pc_vals + udp_vals + rtl_vals)

    ax2.barh(yb, pc_vals, height=0.55, color="#64748B", label="PC C++ (O(35) + Watchdog, est. ~25 µs)")
    ax2.barh(yb, udp_vals, left=pc_vals, height=0.55, color=AMBER_DARK, label="Ethernet Gigabit UDP RTT (ref. ~120 µs)")
    ax2.barh(yb, rtl_vals, left=pc_vals + udp_vals, height=0.55, color=PURPLE_DARK, label="Inferencia RTL medida en Verilator")
    ax2.barh(yb, slack_vals, left=pc_vals + udp_vals + rtl_vals, height=0.55, color="#E2E8F0", edgecolor=BORDER,
             label="Holgura disponible antes del límite de 1 ms")
    ax2.axvline(1000.0, color=RED_DARK, linestyle="--", linewidth=1.8)
    ax2.text(1015, 4.18, "Límite\n1 ms\n(1 kHz)", color=RED_DARK, fontsize=7.6, fontweight="bold", ha="left", va="top")

    ax2.set_yticks(yb)
    ax2.set_yticklabels([c[0] for c in cases], fontsize=8.4, fontweight="bold")
    ax2.set_xlim(0, 1130)
    ax2.set_xlabel("Presupuesto de Periodo de Control a 1 kHz [µs]", fontsize=9.2, fontweight="bold")
    ax2.set_title("(b) Presupuesto Temporal — Top 5 Pareto (1,000 µs)", fontsize=10.0, fontweight="bold", color=NAVY)
    ax2.grid(True, axis="x", alpha=0.3)

    for yi, rtl_v, sl_v in zip(yb, rtl_vals, slack_vals):
        tot = pc_overhead + udp_rtt + rtl_v
        ax2.text(tot + sl_v / 2.0, yi, f"Holgura: {sl_v:.0f} µs ({sl_v/10.0:.1f}%)",
                 va="center", ha="center", fontsize=7.6, fontweight="bold", color=NAVY)

    ax2.legend(loc="upper center", bbox_to_anchor=(0.48, -0.17), ncol=2, fontsize=7.6, framealpha=0.95)

    fig.text(
        0.5, 0.015,
        "Nota: Inferencia RTL medida exactamente en Verilator 5.055 (42,000/42,000 salidas = 0 LSB error); UDP RTT (~120 µs) y C++ (~25 µs) son valores de referencia a medir físicamente en Fase 3/4.",
        ha="center", va="center", fontsize=7.8, color=SLATE, style="italic"
    )
    fig.subplots_adjust(left=0.11, right=0.98, top=0.87, bottom=0.23, wspace=0.24)

    out = FIG_DIR / "verificacion_rtl_latencia_y_0lsb_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


if __name__ == "__main__":
    generate_fig4_script_call_graph()
    generate_fig5_rtl_architecture()
    generate_fig6_mem_file_anatomy()
    generate_fig7_rtl_verification()
