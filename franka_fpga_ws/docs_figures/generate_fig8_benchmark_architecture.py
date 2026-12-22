"""Genera la Figura 8 (200 DPI) para TT2:
   arquitectura_4_escenarios_benchmark_tt2.png

Explica con claridad los 4 escenarios experimentales estandarizados sobre el
Franka Emika Panda físico (1 kHz, misma trayectoria inédita --seed 999):
  - Escenario 1 (OE1): Control Tradicional en C++ (Feedforward + PD espacio de par)
  - Escenario 2 (OE2): ANN FP32 Pura en CPU (UDP 143 B / 31 B, sin cuantización)
  - Escenario 3 (OE3-CPU): QNN INT8 Bit-Exact 0 LSB en CPU (UDP 38 B / 17 B)
  - Escenario 4 (OE3-FPGA): QNN INT8 en Terasic DE25-Nano (Ethernet Gigabit 38 B / 17 B)
Incluye la capa común de seguridad (Homing, Crossfade 3 s, Watchdog, limitRate)
y los puntos de medición de precisión (articular + cartesiana EE) y energía (RAPL vs. Quartus).
"""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

FIG_DIR = Path(__file__).resolve().parent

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


def box(ax, x, y, w, h, title, body="", fc="white", ec=SLATE, tc=NAVY, bc=SLATE,
        lw=1.35, tfs=8.5, bfs=7.0, rad=0.011, title_pad=0.014, body_pad=0.040, linespacing=1.28):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0.004,rounding_size={rad}",
                       facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3)
    ax.add_patch(p)
    if body:
        ax.text(x + w / 2.0, y + h - title_pad, title, ha="center", va="top",
                fontsize=tfs, fontweight="bold", color=tc, zorder=4)
        ax.text(x + 0.009, y + h - body_pad, body, ha="left", va="top", fontsize=bfs,
                color=bc, linespacing=linespacing, zorder=4)
    else:
        ax.text(x + w / 2.0, y + h / 2.0, title, ha="center", va="center",
                fontsize=tfs, fontweight="bold", color=tc, zorder=4)


def poly_arrow(ax, pts, color=SLATE, lw=1.55, style="-|>", label="", label_xy=None, lfs=6.8, bidir=False):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    if len(pts) > 2:
        ax.plot(xs[:-1], ys[:-1], color=color, linewidth=lw, solid_capstyle="round",
                solid_joinstyle="round", zorder=5)
    a = FancyArrowPatch(pts[-2], pts[-1], arrowstyle=style, mutation_scale=12,
                        linewidth=lw, color=color, zorder=5)
    ax.add_patch(a)
    if bidir:
        a_back = FancyArrowPatch(pts[1], pts[0], arrowstyle="-|>", mutation_scale=11,
                                 linewidth=lw, color=color, zorder=5)
        ax.add_patch(a_back)
    if label and label_xy is not None:
        ax.text(label_xy[0], label_xy[1], label, ha="center", va="center",
                fontsize=lfs, fontweight="bold", color=color,
                bbox=dict(boxstyle="round,pad=0.17", fc="white", ec=color, lw=0.7, alpha=0.98),
                zorder=7)


def generate_fig8():
    fig, ax = plt.subplots(figsize=(15.8, 9.6))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    ax.text(0.5, 0.985,
            "Arquitectura Experimental de 4 Escenarios para Evaluación Comparativa en el Franka Emika Panda (TT2)",
            ha="center", va="top", fontsize=13.2, fontweight="bold", color=NAVY)
    ax.text(0.5, 0.955,
            "Misma trayectoria inédita (1 kHz, --seed 999, sin perturbación) y misma capa de seguridad — Mapeo directo a OE1, OE2, OE3, OE4 y OE5",
            ha="center", va="top", fontsize=8.9, color=MUTED, style="italic")

    # =========================================================================
    # BLOQUE IZQUIERDO: PLANTA FÍSICA + CONTROLADOR MAESTRO / CAPA DE SEGURIDAD
    # =========================================================================
    left_panel = FancyBboxPatch((0.014, 0.250), 0.340, 0.678,
                                boxstyle="round,pad=0.004,rounding_size=0.014",
                                facecolor="#F0FDFA", edgecolor=TEAL_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(left_panel)
    ax.text(0.184, 0.916, "Planta Física y Núcleo RT en PC Laboratorio (1 kHz)",
            ha="center", va="top", fontsize=9.2, fontweight="bold", color=TEAL_DARK, zorder=2)

    box(ax, 0.028, 0.742, 0.312, 0.145,
        "Franka Emika Panda (7 GDL — FCI 172.16.0.2)",
        "• Interfaz tiempo real libfranka 0.9.0-1 a 1,000 Hz\n"
        "• Entrega estado real: q, dq, M(q), C(q,dq)dq\n"
        "• Firmware interno compensa gravedad g(q)\n"
        "• Recibe tau_safe [Nm] con franka::limitRate (1000 Nm/s)",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.9)

    box(ax, 0.028, 0.542, 0.312, 0.165,
        "./panda_controller (C++17 — Cero Heap RT)",
        "• Planificador continuo determinista (--seed 999, 2 min)\n"
        "• Filtro antiautocolisión (J2/J4/J6 + dist. brida-hombro)\n"
        "• Ley Maestra Tradicional (OE1 y supervisor):\n"
        "  tau_m = M(q)·ddq_d + C(q,dq)dq + Kp_tau·e + Kd_tau·de\n"
        "• Cuantizador O(35) solo activo en modos INT8",
        fc="white", ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.8)

    box(ax, 0.028, 0.272, 0.312, 0.232,
        "Capa Común de Seguridad + Telemetría Unificada",
        "• Homing automático y seguro bajo control clásico\n"
        "• Crossfade gradual de 3.0 s (alpha: 0.0 -> 1.0)\n"
        "• Software Watchdog activo en cada tick de 1 ms:\n"
        "  |tau_nn - tau_m| > 5.0 Nm (J1-J4) / 2.5 Nm (J5-J7)\n"
        "  o 3 paquetes fallidos -> retorno suave en 0.5 s\n"
        "• Buffer RAM pre-reservado -> CSV unificado:\n"
        "  q, q_d, e, tau_m, tau_fpga, tau_sent, latency_us, crc",
        fc=AMBER_SOFT, ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.8)

    # Flechas verticales dentro del panel izquierdo
    poly_arrow(ax, [(0.115, 0.740), (0.115, 0.710)], color=GREEN_DARK, label="q, dq, M, C", label_xy=(0.072, 0.725), lfs=6.5)
    poly_arrow(ax, [(0.255, 0.710), (0.255, 0.740)], color=TEAL_DARK, label="tau_safe", label_xy=(0.295, 0.725), lfs=6.5)
    poly_arrow(ax, [(0.184, 0.540), (0.184, 0.507)], color=AMBER_DARK, label="supervisión 1 kHz", label_xy=(0.184, 0.523), lfs=6.5)

    # =========================================================================
    # BLOQUE DERECHO: LOS 4 ESCENARIOS EXPERIMENTALES (APILADOS LIMPIAMENTE)
    # =========================================================================
    right_panel = FancyBboxPatch((0.460, 0.250), 0.526, 0.678,
                                 boxstyle="round,pad=0.004,rounding_size=0.014",
                                 facecolor="#F8FAFC", edgecolor=BLUE_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(right_panel)
    ax.text(0.723, 0.916, "4 Escenarios de Control Evaluados sobre el Mismo Robot y Trayectoria",
            ha="center", va="top", fontsize=9.2, fontweight="bold", color=BLUE_DARK, zorder=2)

    sh = 0.132
    sx, sw = 0.476, 0.494

    # Escenario 1: OE1 Tradicional
    y1 = 0.755
    box(ax, sx, y1, sw, sh,
        "Escenario 1 (OE1) — Control Tradicional Analítico en C++ (Línea Base)",
        "• Modo: CLASSIC_COLLECT --excitation 0.0 --seed 999 (sin red neuronal ni socket UDP)\n"
        "• Cómputo local en PC del lab: M(q)·ddq_d + C(q,dq)dq + Kp_tau·e + Kd_tau·de\n"
        "• Referencia ya validada en físico: latencia media 15.1 µs | EE RMSE 8.03 mm (con pert.)",
        fc=BLUE_SOFT, ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.8)

    # Escenario 2: OE2 ANN FP32 Pura
    y2 = 0.595
    box(ax, sx, y2, sw, sh,
        "Escenario 2 (OE2) — ANN FP32 Pura en CPU (2.° Punto de Referencia)",
        "• Modo: FP32_SHADOW -> FP32_CONTROL <-> nn_udp_server --mode fp32 (127.0.0.1:5005)\n"
        "• Carga fp32_model.bin (43.3 KB en A4); normaliza (x-mu)/r y evalúa 100 % en IEEE-754 float32\n"
        "• A4 verificado vs. PyTorch (< 2.2e-6 Nm) | 8.4 µs/inf CPU | Trama: 143 B ida / 31 B vuelta",
        fc=TEAL_SOFT, ec=TEAL_DARK, tc=TEAL_DARK, bfs=6.8)

    # Escenario 3: OE3-CPU QNN INT8 0 LSB
    y3 = 0.435
    box(ax, sx, y3, sw, sh,
        "Escenario 3 (OE3-Pre / Contraste CPU) — QNN INT8 Bit-Exact 0 LSB en CPU",
        "• Modo: SHADOW -> FPGA_CONTROL <-> nn_udp_server --mode int8 (127.0.0.1:5005)\n"
        "• Lee directo arch_params.svh + fc*_w.mem + fc*_b.mem (idéntico bit a bit 0 LSB a la FPGA)\n"
        "• A4: 11.54 KB (-73.4 % vs FP32) | 2.2 µs/inf CPU | Trama compacta: 38 B ida / 17 B vuelta",
        fc=PURPLE_SOFT, ec=PURPLE_DARK, tc=PURPLE_DARK, bfs=6.8)

    # Escenario 4: OE3-FPGA DE25-Nano
    y4 = 0.275
    box(ax, sx, y4, sw, sh,
        "Escenario 4 (OE3 Físico) — QNN INT8 en FPGA Terasic DE25-Nano (Agilex 5)",
        "• Modo: SHADOW -> FPGA_CONTROL --fpga-ip 192.168.10.2 <-> Ethernet Gigabit directo\n"
        "• HPS ARM (fpga_udp_bridge.c) -> Avalon-MM 32-bit -> panda_mlp_core (BRAM M20K + P=16 DSPs)\n"
        "• Verilator 0 LSB (42,000 salidas): A1=3.20 µs, A2=5.44 µs, A3=7.13 µs, A4=14.09 µs @ 100 MHz",
        fc=GREEN_SOFT, ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.8)

    # Flechas de conexión limpias en el canal central (x=0.354..0.460) sin cruzar cajas
    poly_arrow(ax, [(0.342, 0.680), (0.376, 0.680), (0.376, y1 + sh / 2), (sx - 0.003, y1 + sh / 2)],
               color=BLUE_DARK, bidir=True, label="Local C++\n(0 B red)", label_xy=(0.416, y1 + sh / 2), lfs=6.5)
    poly_arrow(ax, [(0.342, 0.635), (0.386, 0.635), (0.386, y2 + sh / 2), (sx - 0.003, y2 + sh / 2)],
               color=TEAL_DARK, bidir=True, label="UDP 0xAA56\n143B ↔ 31B", label_xy=(0.422, y2 + sh / 2), lfs=6.5)
    poly_arrow(ax, [(0.342, 0.590), (0.386, 0.590), (0.386, y3 + sh / 2), (sx - 0.003, y3 + sh / 2)],
               color=PURPLE_DARK, bidir=True, label="UDP 0xAA55\n38B ↔ 17B", label_xy=(0.422, y3 + sh / 2), lfs=6.5)
    poly_arrow(ax, [(0.342, 0.555), (0.376, 0.555), (0.376, y4 + sh / 2), (sx - 0.003, y4 + sh / 2)],
               color=GREEN_DARK, bidir=True, label="GigE 0xAA55\n38B ↔ 17B", label_xy=(0.416, y4 + sh / 2), lfs=6.5)

    # =========================================================================
    # FRANJA INFERIOR: ANÁLISIS COMPARATIVO (OE4 y OE5) — PRECISIÓN + ENERGÍA
    # =========================================================================
    bot_panel = FancyBboxPatch((0.014, 0.018), 0.972, 0.205,
                               boxstyle="round,pad=0.004,rounding_size=0.014",
                               facecolor="#FFFBEB", edgecolor=AMBER_DARK, linewidth=1.5, zorder=1)
    ax.add_patch(bot_panel)
    ax.text(0.500, 0.212, "Estudio Comparativo Integral (OE4 y OE5) — Precisión, Tráfico, Latencia, Energía y Recursos Hardware",
            ha="center", va="top", fontsize=9.2, fontweight="bold", color=AMBER_DARK, zorder=2)

    box(ax, 0.028, 0.036, 0.300, 0.145,
        "1. Precisión Física (evaluate_lab_benchmarks.py)",
        "• RMSE articular global y J1–J7 [mrad]\n"
        "• RMSE cartesiano 3D del efector final [mm]\n"
        "  vía cinemática directa exacta del Panda\n"
        "• Error de par |tau_nn - tau_m| [Nm] y Watchdog",
        fc="white", ec=BLUE_DARK, tc=BLUE_DARK, bfs=6.8)

    box(ax, 0.350, 0.036, 0.305, 0.145,
        "2. Energía CPU (Intel RAPL + energy_microbench)",
        "• Lazo 1 kHz (2 min): energía paquete CPU [J, W]\n"
        "• Micro-benchmark 10^6 inf. (100% 1 núcleo):\n"
        "  dE/inf = (E_activo - P_idle·T) / N [µJ/inf]\n"
        "• Tiempo exacto de CPU de proceso (getrusage)",
        fc="white", ec=AMBER_DARK, tc=AMBER_DARK, bfs=6.8)

    box(ax, 0.677, 0.036, 0.295, 0.145,
        "3. Energía y Recursos FPGA (DE25-Nano)",
        "• Latencia exacta: CYCLE_COUNT en silicio [µs]\n"
        "• Recursos Quartus Prime: ALMs, M20K, DSPs, Fmax\n"
        "• Potencia: Quartus Power Analyzer + banco físico\n"
        "• Ahorro red UDP: 143 B -> 38 B (-73.4 %)",
        fc="white", ec=GREEN_DARK, tc=GREEN_DARK, bfs=6.8)

    # Flechas hacia la franja inferior
    poly_arrow(ax, [(0.184, 0.250), (0.184, 0.225)], color=AMBER_DARK)
    poly_arrow(ax, [(0.502, 0.250), (0.502, 0.225)], color=AMBER_DARK)
    poly_arrow(ax, [(0.824, 0.250), (0.824, 0.225)], color=GREEN_DARK)

    out = FIG_DIR / "arquitectura_4_escenarios_benchmark_tt2.png"
    fig.savefig(out, dpi=200, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print(f"Generada: {out}")


if __name__ == "__main__":
    generate_fig8()
