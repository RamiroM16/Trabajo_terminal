# Franka Emika Panda + FPGA (DE25-Nano) — TT2 Workspace

Espacio de trabajo independiente para la fase de **Trabajo Terminal 2 (TT2)**, separado de `ros2_ws/` (línea base UR3e de TT1).

## Estructura del Proyecto

- [`sim/`](sim/): Simulación dinámica del Franka Emika Panda (7 GDL) en **MuJoCo a 1 kHz**, generador híbrido de trayectorias (60% polinomios de 7.° orden + 40% series de Fourier ventaneadas), filtro cinemático anticolisión, ley maestra de par calculado sin gravedad y evaluación en lazo cerrado.
- [`ml_qat/`](ml_qat/): Definición de las 10 arquitecturas (A1–A10), entrenamiento **QAT Integer-Only** (`INT8` pesos, `UINT8` activaciones post-ReLU, `INT32` acumuladores, `INT16` salida simétrica), análisis de curva de Pareto, estudio de suficiencia de datos y exportador *bit-exact* (`.mem` / `.h`).
- [`fpga/`](fpga/): Motor matricial parametrizable en **SystemVerilog** para **Terasic DE25-Nano (Altera Agilex 5 SoC)**, testbenches de verificación *bit-exact* contra Python y puente HPS (Gigabit Ethernet UDP ↔ bus AXI/Avalon).
- [`cpp_libfranka/`](cpp_libfranka/): Ejecutable C++ unificado (`./panda_controller <IP> <MODO>`) compatible con **`libfranka 0.9.0-1`**, 100% memoria estática a 1 kHz, modos `CLASSIC_COLLECT`, `CPU_NN`, `SHADOW`, `FPGA_CONTROL` con *crossfade* y *watchdog*.
- `data/`: Datasets locales `.csv` y particiones por `trajectory_id` (ignorados por Git).

## Protocolo Fijo PC ↔ FPGA

- **PC → FPGA (38 bytes):** `[0xAA] [0x55] [35 × int8: q, dq, e, de, ddq_d] [CRC-8 / XOR]`
- **FPGA → PC (17 bytes):** `[0xAA] [0x55] [7 × int16 little-endian: tau_nn] [CRC-8 / XOR]`
