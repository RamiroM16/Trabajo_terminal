# Flujo de Ejecución, Interacción entre Scripts y Arquitectura de Archivos — TT2

Guía de referencia técnica de `franka_fpga_ws/` que explica **quién llama a quién, qué datos entran y salen en cada etapa, qué archivos genera cada script** y cómo se conecta la fase de simulación/entrenamiento (Python) con la operación física a 1 kHz (C++ `libfranka` + FPGA **Terasic DE25-Nano**).

---

## 1. Mapa Global de Llamadas y Flujo de Datos

```text
FASE A — SIMULACIÓN Y GENERACIÓN DE DATASET (sim/)
  models/panda_torque_scene.xml   (modelo físico Panda 7 GDL, dt = 1 ms, RK4, motores puros)
         ▲
         │ cargan el XML
         ├── panda_config.py         (constantes: límites, ganancias Kp/Kd, frecuencias Fourier)
         ├── trajectory_generator.py (genera q_d, dq_d, ddq_d, pert_tau + filtro anticolisión)
         └── panda_simulator.py      (corre el bucle 1 kHz en MuJoCo: calcula M, C, g y tau)
                 ▲
                 │ invocados por los 4 scripts ejecutables:
                 ├── validate_sim_and_plan.py   ──► sim/diagnostics/*.png (verificación rápida)
                 ├── check_input_quant_error.py ──► mide SQNR int8 (40.9–50.2 dB)
                 ├── visualize_sim.py / compare_visual.py ──► visor 3D interactivo MuJoCo
                 └── generate_dataset.py        ──► data/panda_sim_30min_v2.npz
                                                ──► data/panda_sim_30min_v2_test_segments.pkl
                                                ──► data/panda_sim_30min_v2_meta.json

FASE B — ENTRENAMIENTO QAT INTEGER-ONLY Y EMBUDO PARETO (ml_qat/)
  train_pareto_and_sufficiency.py   (script maestro en GPU RTX 4070 Ti)
    ├── llama a data_utils.py       ──► carga .npz, separa Train/Val/Test y ajusta InputQuantizer
    ├── llama a architectures.py    ──► construye A1..A10 usando capas de quant_ops.py
    ├── llama a quant_ops.py        ──► exporta cada red a IntegerOnlyModel (100% entero)
    ├── llama a panda_simulator.py  ──► evalúa CADA red entera en lazo cerrado MuJoCo @ 1 kHz
    └── genera en ml_qat/results_v2/:
          ├── artifacts/A*_qat.pt               (checkpoint nativo PyTorch)
          ├── artifacts/A*_integer_only.npz     (pesos int8, sesgos int32, M0, shift_n)
          ├── artifacts/input_quantizer.npz     (mu[35], r[35], k[35], compartido por A1–A10)
          ├── data_sufficiency.csv + data_sufficiency_curve.png
          └── pareto_10_architectures.csv + pareto_10_architectures.png + summary_report.json

FASE C — RECOLECCIÓN FÍSICA EN LABORATORIO (cpp_libfranka/)
  ./panda_controller <IP> CLASSIC_COLLECT ──► panda_real_18min.csv
         │ (en casa, PC con RTX 4070 Ti)
         ▼
  ml_qat/csv_to_dataset_npz.py ──► data/panda_real_18min.npz ──► entra directo a FASE B

FASE D — DESPLIEGUE EN HARDWARE FPGA (fpga/ — siguiente etapa)
  ml_qat/results_*/artifacts/{A*_integer_only.npz, input_quantizer.npz}
         │
         ▼
  fpga/export_to_fpga.py
    ├──► input_scaler.txt (70 floats) ──► ./panda_controller (PC Lab C++ @ 1 kHz)
    ├──► fc*_w.mem, fc*_b.mem + arch_params.svh ──► Quartus Prime Pro ──► DE25-Nano (Agilex 5)
    └──► test_vectors.mem (1,000 pruebas) ──► testbench RTL (verificación 0 LSB bit-exact)
```

---

## 2. Etapa 1 — Módulos Base de Simulación (`franka_fpga_ws/sim/`)

Son los **4 módulos librería** que importan todos los scripts de simulación, validación, visualización y evaluación en lazo cerrado:

| Archivo | Rol | Qué recibe / Qué devuelve |
| :--- | :--- | :--- |
| `sim/models/panda_torque_scene.xml` | Definición física del Franka Emika Panda (7 GDL) en MuJoCo. | Define geometrías de colisión/visuales, inercias oficiales (`mujoco_menagerie`), plano de mesa ($z=0$), `flange_site` (`kFlange`), `dt = 0.001 s`, `RK4` y actuadores `<motor>` puros ($\pm 87/\pm 12\text{ Nm}$). |
| `sim/panda_config.py` | Fuente única de constantes físicas y de seguridad. | Exporta `Q_MECH_MIN/MAX`, `Q_SAFE_MIN/MAX` (J4 siempre negativo, J6 siempre positivo), `DQ_SAFE_MAX`, `DDQ_SAFE_MAX`, `TAU_MAX`, `MAX_TORQUE_RATE = 1000 Nm/s`, `MIN_FLANGE_Z = 0.15 m`, `MIN_RADIAL_DIST = 0.20 m`, `FOURIER_FREQS_HZ` y `KP_NOMINAL/KD_NOMINAL`. |
| `sim/trajectory_generator.py` | Generador híbrido continuo (60% séptico + 40% Fourier) + filtro cinemático anticolisión + *homing*. | **Recibe:** duración objetivo, proporción `poly7/fourier`, probabilidad de excitación y postura inicial `q_init`. **Devuelve:** lista continua (cero saltos) de `TrajectorySegment` con `q_d, dq_d, ddq_d, pert_tau, trajectory_id, traj_type, excited_error`. |
| `sim/panda_simulator.py` | Motor del lazo cerrado a **1 kHz** (`PandaTorqueSimulator`). | **Recibe:** segmentos + `controller_fn` opcional. **Devuelve:** `SimulationRunResult` con trayectorias reales, errores, pares, colisiones, `z_min`, `r_min` y tasa máxima $|\dot{\tau}|$. |

### Qué ocurre exactamente dentro de cada milisegundo (`dt = 1 ms`) en `panda_simulator.py`

1. Lee el estado actual del brazo simulado: $q = \text{data.qpos}[:7]$, $\dot{q} = \text{data.qvel}[:7]$.
2. Calcula errores cinemáticos: $e = q_d - q$ y $\dot{e} = \dot{q}_d - \dot{q}$.
3. Extrae dinámica exacta mediante `get_dynamics()`:
   - $M(q)$ vía `mj_fullM`.
   - $g(q)$ evaluando `qfrc_bias` en un `MjData` auxiliar con $\dot{q}=0$.
   - $C(q,\dot{q})\dot{q} = \text{qfrc\_bias} - g(q)$.
4. Calcula el torque deseado (`tau_raw`, **sin gravedad**):
   - **Modo Maestro (`controller_fn=None`):** $\tau_{\text{maestro}} = M(q)(\ddot{q}_d + K_p e + K_d \dot{e}) + C(q,\dot{q})\dot{q}$.
   - **Modo Red Neuronal (`controller_fn != None`):** entrega **únicamente las 35 variables cinemáticas** $[q, \dot{q}, e, \dot{e}, \ddot{q}_d]$ a la red y recibe los 7 pares predichos $\tau_{\text{nn}}$.
5. Aplica `franka_limit_rate(tau_raw, tau_prev, 1000 Nm/s)` $\to$ `tau_safe`.
6. Envía a MuJoCo (`data.ctrl`): `tau_safe + tau_dist + g(q)` (imitando la compensación interna de gravedad del firmware real del Panda) y avanza 1 ms (`mujoco.mj_step`).
7. Registra en memoria las 35 entradas y **únicamente `tau_safe`** (nunca suma $g(q)$ ni `tau_dist` a la etiqueta del dataset).

---

## 3. Etapa 2 — Scripts Ejecutables de Simulación y Visualización (`franka_fpga_ws/sim/`)

| Script | A quién llama | Qué produce | Comando típico |
| :--- | :--- | :--- | :--- |
| `sim/validate_sim_and_plan.py` | `trajectory_generator` + `panda_simulator` | Valida separación exacta de $g(q)$ (`0.00 Nm`), homing automático, rechazo de postura insegura, continuidad sin saltos y guarda 3 gráficas en `sim/diagnostics/`. | `franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/validate_sim_and_plan.py --duration 120` |
| `sim/check_input_quant_error.py` | `trajectory_generator` + `panda_simulator` | Cuantifica SQNR (40.9–50.2 dB) y ruido equivalente de cuantizar las 35 entradas a `int8` con escalado offline. | `franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/check_input_quant_error.py` |
| `sim/generate_dataset.py` | `HybridTrajectoryPlanner` + `PandaTorqueSimulator` | Genera campaña continua a 1 kHz, filtra transiciones, parte 70/15/15 por `trajectory_id` completo y escribe `data/<nombre>.npz`, `*_test_segments.pkl` y `*_meta.json`. | `franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/generate_dataset.py --duration 1800 --name panda_sim_30min_v2` |
| `sim/visualize_sim.py` | `PandaTorqueSimulator` + (opcional) `IntegerOnlyModel` | Abre visor 3D interactivo de MuJoCo con el maestro o con una red `INT8` (`--arch A3`), soportando arranque arbitrario (`--random-init`). | `franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/visualize_sim.py --arch A3 --random-init` |
| `sim/compare_visual.py` | Múltiples `PandaTorqueSimulator` + `IntegerOnlyModel` + `InputQuantizer` | Compara visualmente en 3D al **Maestro Analítico** vs. una red (modo fantasma superpuesto) o varias redes en paralelo (`--side-by-side`) reportando RMSE y error de brida en mm. | `franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/compare_visual.py --archs A2 A9 A10 --side-by-side` |

---

## 4. Etapa 3 — Entrenamiento QAT *Integer-Only* y Embudo Pareto (`franka_fpga_ws/ml_qat/`)

El script ejecutable principal es **`ml_qat/train_pareto_and_sufficiency.py`**, que coordina 3 módulos de librería más el simulador MuJoCo:

1. **`ml_qat/data_utils.py`:**
   - `load_split_dataset()`: carga el `.npz` con las máscaras `Train (0)`, `Val (1)` y `Test (2)` ya separadas por `trajectory_id`.
   - `select_train_subset_by_duration()`: extrae subconjuntos crecientes por trayectorias completas (`2.4, 4.3, 7.2, 11.4, 16.5, 21.1 min`) para el Estudio 1.
   - `InputQuantizer.fit(X_train)`: calcula `mu[35]`, `r[35] = P99.9(|x - mu|)` y `k[35] = 127/r` **solo sobre `Train`**. Es el mismo cuantizador para las 10 redes.
2. **`ml_qat/quant_ops.py`:**
   - Implementa los operadores diferenciables de QAT con *Straight-Through Estimator* (`SymmetricInputQuant`, `QATLinear`, `Uint8ReLUQuant`).
   - Implementa `quantize_multiplier()` (convierte escalas reales a `(M0, shift_n)` enteros de 15 bits) y `arshift_round_int64()` (corrimiento aritmético half-up idéntico a SystemVerilog `>>>`).
   - Define `IntegerOnlyModel`: motor de inferencia **100% entero** (`int8` entrada/pesos, `uint8` post-ReLU, `int32` acumuladores/sesgos, `int16` salida $S_{\text{out}} = 1/256\text{ Nm/LSB}$).
3. **`ml_qat/architectures.py`:**
   - Define las 10 arquitecturas exactas (`A1–A10`, incluyendo la rama residual entera de `A9`), conteos exactos de parámetros, huella real de BRAM y ciclos estimados de FPGA.
   - `QATControllerNet` maneja las 2 fases de entrenamiento (`set_qat(False)` para FP32 $\to$ `calibrate_activations()` $\to$ `set_qat(True)` para QAT) y `export_integer_only()`.
4. **Flujo completo de `train_pareto_and_sufficiency.py`:**
   - **Estudio 1 (Suficiencia de datos):** entrena `A5` sobre los subconjuntos crecientes de `Train`, evalúa en `Test` offline y en lazo cerrado en MuJoCo, y guarda `data_sufficiency.csv` + `data_sufficiency_curve.png`.
   - **Estudio 2 (Embudo Pareto `A1–A10`):** entrena cada arquitectura (60 épocas FP32 + 40 épocas QAT en RTX 4070 Ti), exporta a `IntegerOnlyModel`, verifica paridad PyTorch QAT vs. Entero puro (`< 0.0022 Nm`), evalúa cada red entera en lazo cerrado en MuJoCo sobre las trayectorias `Test` inéditas y guarda:
     - `artifacts/A*_qat.pt` (checkpoint PyTorch)
     - `artifacts/A*_integer_only.npz` (parámetros enteros puros para FPGA)
     - `artifacts/input_quantizer.npz` (constantes de entrada para PC)
     - `pareto_10_architectures.csv`, `pareto_10_architectures.png` y `summary_report.json`.

Comando completo (v2):
```bash
franka_fpga_ws/.venv/bin/python franka_fpga_ws/ml_qat/train_pareto_and_sufficiency.py \
  --dataset franka_fpga_ws/data/panda_sim_30min_v2.npz \
  --test-pkl franka_fpga_ws/data/panda_sim_30min_v2_test_segments.pkl \
  --out-dir franka_fpga_ws/ml_qat/results_v2 \
  --fp32-epochs 60 --qat-epochs 40 --batch-size 4096 --max-cl-test 8 --seed 101
```

---

## 5. Etapa 4 — Equivalente Físico en Laboratorio (`franka_fpga_ws/cpp_libfranka/`)

En el robot físico **Python nunca corre en tiempo real**. El paquete C++17 replica exactamente la Etapa 1 en tiempo real a 1 kHz contra **`libfranka 0.9.0-1`**:

| Archivo C++ | Equivalente en Python | Función |
| :--- | :--- | :--- |
| `include/panda_types.hpp` | `sim/panda_config.py` + `compute_master_torque` | Constantes, arreglos estáticos `std::array<double, 7>`, multiplicación *column-major* de `model.mass(state)` y ley maestra sin $g(q)$. |
| `include/trajectory_planner.hpp` | `sim/trajectory_generator.py` | Validación de `q_init` real (`robot.readOnce()`), *homing* suave, prueba Día 1 (`J7_TEST`) y campaña continua sin saltos validada con `model.pose(kFlange)` y `kJoint4..kJoint7`. |
| `include/protocol_fpga.hpp` | `InputQuantizer` + tramas UDP | Cuantización $O(35)$ con `input_scaler.txt`, empaquetado 38 B / 17 B con CRC-8 y cliente UDP con `select()` POSIX ($350\,\mu\text{s}$ timeout). |
| `include/csv_logger.hpp` | Exportador CSV | Escritura fuera del bucle RT del buffer pre-reservado en RAM. |
| `src/panda_controller.cpp` | `panda_simulator.py` + `generate_dataset.py` | Ejecutable `./panda_controller <IP> <MODO>` (`J7_TEST`, `CLASSIC_COLLECT`, `SHADOW`, `FPGA_CONTROL`) con *crossfade* 3 s, *watchdog* y `franka::limitRate`. |

Al traer el archivo `panda_real_18min.csv` a tu PC con RTX 4070 Ti, **`ml_qat/csv_to_dataset_npz.py`** elimina `homing`/`transition`, particiona 70/15/15 por `trajectory_id` completo y genera `data/panda_real_18min.npz`, que entra **sin modificar una sola línea** al mismo `train_pareto_and_sufficiency.py`.

---

## 6. Etapa 5 — Integración del Siguiente Bloque (`franka_fpga_ws/fpga/`)

El módulo `fpga/` (a construir a continuación para la **Terasic DE25-Nano**) consume exclusivamente los artefactos ya generados en `ml_qat/results_v2/artifacts/` (y luego los de datos físicos reales):

1. **`export_to_fpga.py`**: lee `A*_integer_only.npz` + `input_quantizer.npz` $\to$ genera `input_scaler.txt` (para C++), `fc*_w.mem` / `fc*_b.mem` + `arch_params.svh` (para Quartus/SystemVerilog) y `test_vectors.mem` (1,000 pruebas doradas).
2. **`rtl/*.sv`**: motor matricial parametrizable en SystemVerilog (MACs paralelos $P=16/32$, BRAM M20K, re-escalado `(acc * M0 + 2^(n-1)) >>> n`, soporte `HAS_SKIP` para A9 y salida `int16`).
3. **`tb/tb_mlp_engine.sv`**: *testbench* automático que exige **error = 0 LSB** contra Python en el Top 5 (`A1, A2, A3, A9, A10`) antes de sintetizar en Quartus Prime Pro.
4. **`hps_bridge/`**: puente ligero en C sobre el ARM HPS de la DE25-Nano (UDP 38 B/17 B $\leftrightarrow$ registros AXI/Avalon del acelerador).
