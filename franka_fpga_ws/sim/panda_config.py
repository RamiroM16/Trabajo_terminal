"""Parámetros físicos, geométricos y de seguridad del Franka Emika Panda (7 GDL).

Fuente única de verdad compartida entre simulación MuJoCo (Python),
entrenamiento QAT y el futuro ejecutable C++ sobre libfranka 0.9.0-1.
"""

from pathlib import Path
import numpy as np

# Rutas del modelo
SIM_DIR = Path(__file__).resolve().parent
PANDA_TORQUE_XML = SIM_DIR / "models" / "panda_torque_scene.xml"

# Número de grados de libertad y frecuencia de control (Pipeline v3.0)
N_JOINTS = 7
CONTROL_HZ = 1000
DT = 1.0 / CONTROL_HZ  # 0.001 s (1 ms)

# Límites mecánicos físicos oficiales del Franka Emika Panda [rad]
Q_MECH_MIN = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973], dtype=np.float64)
Q_MECH_MAX = np.array([+2.8973, +1.7628, +2.8973, -0.0698, +2.8973, +3.7525, +2.8973], dtype=np.float64)

# Rangos seguros de muestreo (Pipeline v3.0, Tabla 6.1) [rad]
Q_SAFE_MIN = np.array([-2.00, -1.20, -2.00, -2.70, -2.20, +0.40, -2.20], dtype=np.float64)
Q_SAFE_MAX = np.array([+2.00, +1.20, +2.00, -0.40, +2.20, +3.20, +2.20], dtype=np.float64)

# Límites de velocidad articular físicos del Panda [rad/s] y techo seguro de muestreo
DQ_MECH_MAX = np.array([2.175, 2.175, 2.175, 2.175, 2.610, 2.610, 2.610], dtype=np.float64)
DQ_SAFE_MAX = np.array([1.20,  1.00,  1.20,  1.20,  1.50,  1.50,  1.80], dtype=np.float64)

# Límites de aceleración articular seguros para generación [rad/s^2]
DDQ_SAFE_MAX = np.array([4.0, 3.5, 4.0, 4.0, 5.5, 5.5, 6.0], dtype=np.float64)

# Límites de par articular [Nm] y tasa máxima de variación [Nm/s] (franka::kMaxTorqueRate)
TAU_MAX = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0], dtype=np.float64)
MAX_TORQUE_RATE = 1000.0  # 1.0 Nm por ciclo de 1 ms

# Umbrales del filtro cinemático anticolisión (Pipeline v3.0, Sección 6.1)
MIN_FLANGE_Z = 0.15       # Altura mínima de la brida sobre la mesa [m]
MIN_RADIAL_DIST = 0.20    # Distancia radial mínima al eje base Z [m]
MIN_LINK_Z = 0.12         # Altura mínima adicional para eslabones link3..link7 [m]

# Frecuencias no múltiplos para Series de Fourier ventaneadas [Hz] (Sección 6.2)
FOURIER_FREQS_HZ = np.array([0.07, 0.19, 0.31, 0.47], dtype=np.float64)
FOURIER_WINDOW_SEC = 3.0  # Ventana suave de 7.° orden al inicio y al final [s]

# 5 posturas centrales seguras (verificadas dentro de Q_SAFE y libres de colisión)
SAFE_CENTER_POSTURES = np.array([
    [ 0.00, -0.35,  0.00, -2.00,  0.00,  1.65,  0.78],  # Central neutra
    [ 0.65, -0.20, -0.40, -1.85,  0.50,  1.90, -0.40],  # Cuadrante derecho alto
    [-0.65, -0.25,  0.40, -1.95, -0.50,  1.80,  0.40],  # Cuadrante izquierdo alto
    [ 0.35,  0.25, -0.30, -1.55,  0.30,  2.15,  0.20],  # Extensión frontal derecha
    [-0.35,  0.20,  0.30, -1.60, -0.30,  2.10, -0.20],  # Extensión frontal izquierda
], dtype=np.float64)

# Ganancias nominales en espacio de aceleración para Par Calculado:
# tau_maestro = M(q) * (ddq_d + Kp * e + Kd * de) + C(q, dq) * dq
# Amortiguamiento crítico: Kd = 2 * sqrt(Kp)
KP_NOMINAL = np.array([120.0, 120.0, 100.0, 100.0, 80.0, 80.0, 60.0], dtype=np.float64)
KD_NOMINAL = 2.0 * np.sqrt(KP_NOMINAL)

# Umbrales de vigilancia del Software Watchdog (Fase 4, Sección 8) [Nm]
WATCHDOG_TAU_DIFF = np.array([5.0, 5.0, 5.0, 5.0, 2.5, 2.5, 2.5], dtype=np.float64)

# Nombres ordenados de las 35 columnas de entrada y 7 salidas para CSV
INPUT_COLUMNS = (
    [f"q_{i}" for i in range(1, 8)]
    + [f"dq_{i}" for i in range(1, 8)]
    + [f"e_{i}" for i in range(1, 8)]
    + [f"de_{i}" for i in range(1, 8)]
    + [f"ddq_d_{i}" for i in range(1, 8)]
)
TARGET_COLUMNS = [f"tau_m_{i}" for i in range(1, 8)]
REF_COLUMNS = (
    [f"q_d_{i}" for i in range(1, 8)]
    + [f"dq_d_{i}" for i in range(1, 8)]
)
