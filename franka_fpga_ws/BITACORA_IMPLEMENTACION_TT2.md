# Bitácora Técnica de Implementación — Trabajo Terminal 2 (TT2)

**Proyecto:** Control de posición de robot manipulador usando redes neuronales cuantizadas  
**Evolución TT1 → TT2:** Desde línea base en simulación sobre UR3e (6 GDL, ROS 2 Jazzy, Dynamic PTQ/ONNX en CPU) hacia implementación física sobre **Franka Emika Panda (7 GDL)** a **1 kHz** (`libfranka 0.9.0-1` C++ puro) con **QAT *Integer-Only*** y aceleración en FPGA **Terasic DE25-Nano (Altera Agilex 5 SoC)**.

Esta bitácora preserva en orden cronológico las decisiones de ingeniería, hallazgos, correcciones y evidencias trazables (gráficas, tablas y código) que alimentarán el capítulo de implementación y resultados de `Documentacion/TT2/TT2.tex`.

---

## Etapa 1 — Decisiones de Arquitectura Hardware/Software (Pipeline v3.0)

1. **Plataforma FPGA seleccionada:** **Terasic DE25-Nano** (Altera Agilex 5 E-Series `A5EB013BB23BE4SR1`, ~138K LEs, **8.42 Mbit ≈ 1,052 KB** de memoria interna M20K, 376 multiplicadores DSP + bloques tensoriales AI, HPS 2× Cortex-A76 + 2× Cortex-A55 con **Gigabit Ethernet RJ45** integrado y licencia gratuita de **Quartus Prime Pro**).
2. **Flujo RTL y relación con `hls4ml`:** Se evaluó `hls4ml` (sugerido como referencia metodológica) y se constató que su backend maduro apunta a AMD/Xilinx Vitis HLS, mientras que en Altera Agilex depende del backend `oneAPI`/SYCL con restricciones actuales (solo estrategia `Resource`, sin *profiling* nativo). Se decidió implementar un **motor matricial parametrizable propio en SystemVerilog** (`$readmemh`) en Quartus Prime Pro —manteniendo `hls4ml` en el estado del arte y matriz comparativa de diseño— y utilizar Ethernet Gigabit UDP síncrono (1 hilo, $<150\,\mu\text{s}$ RTT) vía HPS.
3. **Formulación dinámica y cinemática limpia:**
   - Ley maestra sin gravedad ni fricción (compensadas internamente por el firmware del Panda):
     $$\tau_{\text{maestro}} = M(q)\big(\ddot{q}_d + K_p e + K_d \dot{e}\big) + C(q,\dot{q})\dot{q}$$
   - Vector de entrada puramente cinemático de **35 variables**: $x = [q, \dot{q}, e, \dot{e}, \ddot{q}_d]$ (eliminando $\ddot{q}_{\text{act}}$ y $\tau_{\text{RNEA}}$).
4. **Aritmética *Integer-Only* verificada cuantitativamente:**
   - **Entrada (35 × `int8`, `zp=0`):** Pre-escalado *offline* por percentil $P_{99.9}(|x_i-\mu_i|)$ ajustado solo en `train`, fusionado en $k_i = 127/r_i$ (`0` recálculo en inferencia). Medido en [`sim/check_input_quant_error.py`](sim/check_input_quant_error.py) sobre 152,088 muestras: **SQNR de 40.9 a 50.2 dB** (`RMS_err(e) = 0.11 mrad`, ruido equivalente en $a_{\text{cmd}} = 0.0165\text{ rad/s}^2$).
   - **Pesos:** `int8` simétrico (`[-127, 127]`, `zp=0`).
   - **Activaciones ocultas post-ReLU:** `uint8` (`[0, 255]`, `zp=0`), aprovechando los 8 bits completos sobre $[0, \infty)$ sin términos de corrección de *zero-point*.
   - **Acumuladores y sesgos:** `int32`; re-escalado entero `((max(acc, 0) * M0) + (1 << (n-1))) >> n` con $M_0$ de 15 bits (cabe en DSP 18×19 de Agilex 5).
   - **Salida (7 × `int16`, `zp=0`):** escala fija $S_{\text{out}} = 1/256\text{ Nm/LSB}$ (`3.91 mNm`, rango $\pm 128\text{ Nm}$, entero `0 == 0.0 Nm` exacto).

---

## Etapa 2 — Simulación Dinámica en MuJoCo a 1 kHz y Validación Geométrica

- **Modelo físico:** [`sim/models/panda_torque_scene.xml`](sim/models/panda_torque_scene.xml) basado en el modelo oficial `franka_emika_panda` (DeepMind `mujoco_menagerie`), adaptado a actuadores puros de par (`<motor>` $\pm 87/\pm 12\text{ Nm}$), `dt = 0.001 s` (1 kHz), integrador `RK4`, plano de mesa en $z=0$ y marco `flange_site` (`kFlange`).
- **Generador híbrido continuo y mejoras iterativas descubiertas en el visor 3D:**
  1. **Detección visual de saltos entre segmentos:** Al inspeccionar el visor 3D ([`sim/visualize_sim.py`](sim/visualize_sim.py)), se detectaron teletransportes entre trayectorias independientes. Se refactorizó [`sim/trajectory_generator.py`](sim/trajectory_generator.py) para encadenar toda la campaña de forma **100% continua** insertando puentes polinomiales de 7.° orden (`traj_type = transition`), reduciendo el salto máximo entre segmentos a **`0.000018–0.000036 rad`** y $\max|\dot{\tau}|$ en fronteras a **`0.24 Nm/s`** (límite Panda: `1000 Nm/s`).
  2. **Densificación del filtro anticolisión:** Se incrementó la verificación de 5 a **20 puntos por tramo** con $+2.5\text{ cm}$ de margen de planificación, garantizando en todas las corridas **`0` colisiones**, $z_{\min} > 0.15\text{ m}$ y $r_{\min} > 0.20\text{ m}$.
  3. **Validación única de postura inicial desconocida (`q_init`) + *Homing* automático:** Para proteger el robot físico al arrancar en cualquier postura leída por `robot.readOnce()`, se agregó `validate_and_plan_homing()` que rechaza posturas inseguras antes de aplicar par y genera un *homing* conservador de 7.° orden (verificado con $J_1 = 2.25\text{ rad}$: `9.2 s`, `0.11 Nm/s`, `0` colisiones, `RMSE = 0.005 mrad`).
  4. **Excitación limpia de $(e, \dot{e})$ sin ambigüedad de etiqueta:** Se mantuvieron $(K_p, K_d)$ fijos para $\tau_{\text{maestro}}$ y se inyectó una perturbación suave ventaneada $\tau_{\text{dist}}(t)$ solo sobre el actuador (mecanismo replicable 1:1 en `libfranka`).
- **Evidencia visual guardada:**
  - [`sim/diagnostics/ejemplo_poly7.png`](sim/diagnostics/ejemplo_poly7.png)
  - [`sim/diagnostics/ejemplo_fourier.png`](sim/diagnostics/ejemplo_fourier.png)
  - [`sim/diagnostics/cobertura_dataset_panda.png`](sim/diagnostics/cobertura_dataset_panda.png)
- **Comparador visual 3D implementado:** [`sim/compare_visual.py`](sim/compare_visual.py) (modo fantasma superpuesto Maestro vs. Red `INT8` y modo lado a lado multi-arquitectura).

---

## Etapa 3 — Iteración v1 vs. v2: Suficiencia de Datos y Embudo de Pareto (`A1–A10`)

Entrenamiento ejecutado en **NVIDIA GeForce RTX 4070 Ti (12 GB)** con PyTorch `2.11.0+cu128` y validación **online en lazo cerrado a 1 kHz** sobre trayectorias `Test` inéditas en MuJoCo (cero *data leakage*, partición estricta por `trajectory_id` completo excluyendo `homing`/`transition`).

### Iteración v1 (Dataset 15 min: 40 trayectorias activas, 60 épocas: 35 FP32 + 25 QAT)
- Metadatos: [`data/panda_sim_15min_meta.json`](data/panda_sim_15min_meta.json)
- Tablas y gráficas:
  - [`ml_qat/results/data_sufficiency.csv`](ml_qat/results/data_sufficiency.csv) | [`ml_qat/results/data_sufficiency_curve.png`](ml_qat/results/data_sufficiency_curve.png)
  - [`ml_qat/results/pareto_10_architectures.csv`](ml_qat/results/pareto_10_architectures.csv) | [`ml_qat/results/pareto_10_architectures.png`](ml_qat/results/pareto_10_architectures.png)
  - [`ml_qat/results/summary_report.json`](ml_qat/results/summary_report.json)
- **Hallazgo diagnóstico clave en v1:** Con 28 trayectorias en `train` (10.93 min) y solo 5 centros fijos de Fourier, la curva de suficiencia todavía no mostraba estancamiento claro (`0.347 → 0.308 Nm`) y las redes grandes sobreajustaban (`A10`: brecha `Test/Train = 4.08×`).

### Iteración v2 (Dataset 30 min alta diversidad: 102 trayectorias activas, centros Fourier dinámicos, 50% excitación, 100 épocas: 60 FP32 + 40 QAT)
- Metadatos: [`data/panda_sim_30min_v2_meta.json`](data/panda_sim_30min_v2_meta.json) (`1,822,071` muestras activas, `0` colisiones, $z_{\min}=0.192\text{ m}$, $r_{\min}=0.225\text{ m}$, $\max|\dot{\tau}|=19.97\text{ Nm/s}$).
- Tablas y gráficas:
  - [`ml_qat/results_v2/data_sufficiency.csv`](ml_qat/results_v2/data_sufficiency.csv) | [`ml_qat/results_v2/data_sufficiency_curve.png`](ml_qat/results_v2/data_sufficiency_curve.png)
  - [`ml_qat/results_v2/pareto_10_architectures.csv`](ml_qat/results_v2/pareto_10_architectures.csv) | [`ml_qat/results_v2/pareto_10_architectures.png`](ml_qat/results_v2/pareto_10_architectures.png)
  - [`ml_qat/results_v2/summary_report.json`](ml_qat/results_v2/summary_report.json)
- **Resultados clave v2:**
  - **Estancamiento (*plateau*) demostrado en suficiencia de datos (A5):** el error en lazo cerrado cayó 74% entre `2.40 min` (`32.23 mrad`) y `11.39 min` (`8.39 mrad`), afinó en `16.49 min` (`7.86 mrad`, `55` tray.) y se estabilizó en `21.12 min` (`7.50 mrad`, ganancia marginal de apenas `0.36 mrad` y `0.009 Nm`), validando cuantitativamente **15–20 min** como objetivo óptimo para el robot físico.
  - **Top 5 de la Frontera de Pareto en Lazo Cerrado (0 colisiones, paridad PyTorch vs. Entero `< 0.0022 Nm`):**
    1. **A1** (`32→32`, `2.61 KB`, `1.72 µs` @ 100 MHz $P=16$): mejor RMSE *offline* (`0.2744 Nm`), `7.80 mrad` en lazo cerrado.
    2. **A2** (`64→32`, `4.83 KB`, `3.06 µs`): mejor relación precisión/BRAM (`6.61 mrad`, `0.2785 Nm`).
    3. **A3** (`128`, `5.79 KB`, `3.52 µs`): mínima profundidad (`7.63 mrad`, pico `48.56 mrad`).
    4. **A9** (`128→128 skip`, `22.30 KB`, `13.84 µs`): mejor red mediana gracias al atajo residual (`6.50 mrad`, pico `47.42 mrad`).
    5. **A10** (`256→256→128`, `108.18 KB`, `67.92 µs`): menor error absoluto en lazo cerrado (**`6.09 mrad` ≈ `0.35°`**).
  - **Confirmación de profundidad vs. cuantización:** **A8** (4 capas ocultas, `32.04 KB`) presentó la mayor acumulación de error de paridad (`0.00216 Nm`) y mayor error *offline* (`0.3170 Nm`), validando la hipótesis de la Sección 3.2 del Pipeline v3.0.

---

## Etapa 4 — Preparación del Controlador C++17 para el Robot Físico (`libfranka 0.9.0-1`)

- Implementado en [`cpp_libfranka/`](cpp_libfranka/) con cero asignaciones dinámicas en el lazo de 1 ms, pre-reserva en RAM, `franka::limitRate(franka::kMaxTorqueRate, ...)`, validación de `q_init` + homing, modos `J7_TEST`, `CLASSIC_COLLECT`, `SHADOW` y `FPGA_CONTROL` (*crossfade* 3 s + *software watchdog* + guardado seguro en `Ctrl+C`).
- Verificación previa al laboratorio:
  - 4/4 pruebas unitarias C++ aprobadas con 0 warnings ([`tests/test_offline_logic.cpp`](cpp_libfranka/tests/test_offline_logic.cpp)): dinámica column-major, homing + continuidad + rechazo de postura insegura, trama 38B/17B + CRC-8 + loopback UDP y escritura CSV.
  - Verificación estricta de compilación de [`src/panda_controller.cpp`](cpp_libfranka/src/panda_controller.cpp) contra firmas exactas de `libfranka 0.9.0` (`-Wall -Wextra -Wpedantic`), sin dependencias externas adicionales (cero Eigen/Boost/ROS).
  - Auditoría de portabilidad para Ubuntu 18.04/20.04 (GCC 9 / `ros-noetic-libfranka`): autodetección de `/opt/ros/*` + `RPATH` en `CMakeLists.txt` (`CMake >= 3.10`), uso de `select()` POSIX estándar en lugar de `ppoll()` e inclusión explícita de `<algorithm>`.
- Guía de laboratorio (solo recolección física del `.csv` para traer y procesar en casa en la RTX 4070 Ti) y conversor listos: [`cpp_libfranka/LAB_CHECKLIST.md`](cpp_libfranka/LAB_CHECKLIST.md) y [`ml_qat/csv_to_dataset_npz.py`](ml_qat/csv_to_dataset_npz.py).

---

## Próximas Etapas Pendientes
- [ ] **Etapa 5 (Laboratorio):** Recolección física de 18 min a 1 kHz en el Franka Emika Panda (`CLASSIC_COLLECT`) y re-entrenamiento QAT sobre datos reales.
- [ ] **Etapa 6 (FPGA DE25-Nano):** Motor matricial parametrizable en SystemVerilog, verificación *bit-exact* (0 LSB), síntesis en Quartus Prime Pro (reportes de BRAM/DSP/Fmax/Power Analyzer) y puente UDP en HPS ARM.
- [ ] **Etapa 7 (Despliegue Físico):** Validación en `SHADOW` y control autónomo `FPGA_CONTROL` del Top 4–5 sobre el Panda real.
- [ ] **Etapa 8 (Documentación):** Redacción integral de `Documentacion/TT2/TT2.tex` integrando toda esta trazabilidad y los resultados experimentales físicos.
