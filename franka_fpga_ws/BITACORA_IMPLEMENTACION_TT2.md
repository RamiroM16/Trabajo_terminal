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

## Etapa 5 — Motor Parametrizable SystemVerilog, Verificación *Bit-Exact* (0 LSB) y Puente HPS (DE25-Nano)

- **Exportador automático ([`fpga/export_to_fpga.py`](fpga/export_to_fpga.py)):** convierte cualquier `A*_integer_only.npz` + `input_quantizer.npz` en:
  - `fc*_w.mem` (pesos `int8` empaquetados a $P=16$ lanes/palabra hex para BRAM M20K vía `$readmemh`) y `fc*_b.mem` (sesgos `int32`).
  - `arch_params.svh` (parámetros de compilación RTL: dimensiones, `NUM_LAYERS`, `HAS_SKIP`, `M0`, `SHIFT`).
  - `input_scaler.txt` (70 flotantes para `./panda_controller` en C++).
  - `test_vectors_in.mem` y `test_vectors_gold.mem` (1,000 vectores reales de `Test` incluyendo 3 casos frontera `0`, `+127`, `-127`).
- **RTL Parametrizable SystemVerilog ([`fpga/rtl/`](fpga/rtl/)):**
  - [`mlp_layer_mac.sv`](fpga/rtl/mlp_layer_mac.sv): motor MAC paralelo ($P=16$ multiplicadores `int8 × int9`), ROMs inferidas en `M20K`, acumulador `int32`, ReLU y re-escalado entero `((acc * M0) + (1 <<< (SHIFT-1))) >>> SHIFT`, soporte nativo de atajo residual entero (`HAS_SKIP=1` para `A9`) y salida `uint8` oculta / `int16` final.
  - [`panda_mlp_core.sv`](fpga/rtl/panda_mlp_core.sv): instancia automáticamente de 2 a 5 capas según `arch_params.svh`.
  - [`panda_mlp_avalon_mm.sv`](fpga/rtl/panda_mlp_avalon_mm.sv): esclavo Avalon-MM de 32 bits con contador de ciclos en hardware listo para Platform Designer (Qsys) en la Terasic DE25-Nano.
- **Verificación *Bit-Exact* 0 LSB en Verilator 5.055 ([`fpga/run_all_rtl_verification.py`](fpga/run_all_rtl_verification.py)):**
  - Evaluadas las 5 arquitecturas Top Pareto (`A1, A2, A3, A9, A10`) + contraste profundo (`A8`) sobre **1,000 vectores × 7 salidas = 7,000 pares `int16` cada una (42,000 salidas verificadas en total)**: **Max Abs Error = `0 LSB` en las 6 arquitecturas** (`PASS_BIT_EXACT_0_LSB`).
  - Ciclos exactos medidos en RTL ($P=16$): **A1** `320` (`3.20 µs` @ 100 MHz), **A2** `544` (`5.44 µs`), **A3** `713` (`7.13 µs`), **A9** `1,994` (`19.94 µs`), **A8** `2,786` (`27.86 µs`), **A10** `8,267` (`82.67 µs`).
  - Reporte guardado en [`fpga/generated/rtl_verification_report.csv`](fpga/generated/rtl_verification_report.csv).
- **Puente HPS ARM y Scripts Quartus Prime Pro:**
  - [`fpga/hps_bridge/fpga_udp_bridge.c`](fpga/hps_bridge/fpga_udp_bridge.c): compilado con `-O3 -Wall -Wextra -Wpedantic` (0 warnings) y validado en prueba UDP loopback 38 B $\to$ 17 B + CRC-8.
  - [`fpga/quartus/create_de25_project.tcl`](fpga/quartus/create_de25_project.tcl), [`timing.sdc`](fpga/quartus/timing.sdc) y [`DE25_NANO_SETUP.md`](fpga/quartus/DE25_NANO_SETUP.md) listos para síntesis en Agilex 5 (`A5EB013BB23BE4SR1`).

---

## Etapa 6 — Primera Captura Física Real (`panda_real_18min`), Hallazgo Sim-to-Real, Entrenamiento QAT Real v1 y Mejora de Ley Maestra v2

- **Recolección física exitosa en el Franka Emika Panda del laboratorio (`libfranka 0.9.0-1`, 1 kHz):**
  - Artefactos: [`data/panda_real_18min.csv`](data/panda_real_18min.csv) (`847 MB`, `1,272,740` pasos continuos = 21.21 min totales), convertido mediante [`ml_qat/csv_to_dataset_npz.py`](ml_qat/csv_to_dataset_npz.py) a [`data/panda_real_18min.npz`](data/panda_real_18min.npz) (`1,091,849` muestras activas = 18.20 min en 56 trayectorias: `735,989` Train / `165,284` Val / `190,576` Test, 0 NaN/Inf).
  - **Desempeño real en tiempo real del ejecutable C++17:** latencia del callback de 1 kHz en la PC del laboratorio: **media `15.10 µs`**, **P99 `22.13 µs`**, **P99.9 `35.21 µs`**, **máximo `73.87 µs`** (mejorando la referencia estimada de `~25 µs`).
- **Hallazgo científico Sim-to-Real (Inercia real de muñeca vs. `armature` de MuJoCo):**
  - En MuJoCo Menagerie (`panda_torque_scene.xml`), `armature="0.1"` infla la inercia de la muñeca ($M_{77} \approx 0.102\text{ kg}\cdot\text{m}^2$), mientras que `libfranka::Model::mass()` devuelve la inercia física real sin armatura ($M_{77} \approx 0.0013\text{ kg}\cdot\text{m}^2$).
  - Al multiplicar $M(q) \cdot K_p$ en la ley v1 (`Kp = {120..60}`), la rigidez efectiva en el robot físico resultó muy baja en la muñeca (`J5: 0.63`, `J6: 0.88`, `J7: 0.08 Nm/rad`), provocando que **J7 no venciera su fricción estática real** (recorrido total `0.006 rad`, `e_rms = 1.486 rad`) y que errores grandes en J5–J7 (`±1–3 rad`) generaran aceleraciones comandadas enormes (`±100–200 rad/s²`) acopladas no linealmente sobre J1–J4 a través de los términos fuera de diagonal de $M(q)$.
- **Entrenamiento QAT Integer-Only sobre datos físicos reales v1 ([`ml_qat/results_real_v1/`](ml_qat/results_real_v1/)):**
  - Se añadió soporte `--skip-closed-loop` y métricas por articulación a [`ml_qat/train_pareto_and_sufficiency.py`](ml_qat/train_pareto_and_sufficiency.py).
  - **Estudio de Suficiencia real (`A5`):** meseta clara hacia `10–12 min` de Train (`2.39 min: 0.759 Nm` $\to$ `6.84 min: 0.617 Nm` $\to$ `9.98 min: 0.570 Nm` $\to$ `12.27 min: 0.573 Nm`), validando empíricamente la duración de 18 min físicos.
  - **Embudo Pareto real (`A1–A10`, 60 ép FP32 + 40 ép QAT en RTX 4070 Ti):** las arquitecturas compactas superaron en generalización a `A10` (`108 KB`, `Test = 0.6245 Nm`, `gap = 2.78x`):
    - Frontera de Pareto real: **`A1`** (`2.61 KB`, `INT8 = 0.5882 Nm`, `gap = 1.33x`), **`A3`** (`5.79 KB`, `FP32 = 0.5732` $\to$ `INT8 = 0.5734 Nm`, `gap = 1.48x`, `par = 0.00038 Nm`) y **`A5`** (`13.61 KB`, `INT8 = 0.5726 Nm`, `gap = 1.70x`).
  - **Gráficas reales:** [`ml_qat/results_real_v1/data_sufficiency_curve.png`](ml_qat/results_real_v1/data_sufficiency_curve.png) y [`ml_qat/results_real_v1/pareto_10_architectures.png`](ml_qat/results_real_v1/pareto_10_architectures.png).
- **Verificación RTL *Bit-Exact* `0 LSB` sobre pesos entrenados con datos físicos reales ([`fpga/generated_real_v1/`](fpga/generated_real_v1/)):**
  - Verificadas en Verilator 5.055 las 6 arquitecturas (`A1, A2, A3, A5, A9, A10`) $\times$ 1,000 vectores reales de Test = **42,000 salidas `int16`, `MaxErr = 0 LSB` en todas** (`A1: 3.20 µs`, `A2: 5.44 µs`, `A3: 7.13 µs`, `A5: 13.26 µs`, `A9: 19.94 µs`, `A10: 82.67 µs` @ 100 MHz). Reporte: [`fpga/generated_real_v1/rtl_verification_report.csv`](fpga/generated_real_v1/rtl_verification_report.csv).
- **Actualización de la Ley Maestra C++17 para Captura Física v2 (mejor seguimiento y menor RMSE neuronal):**
  - Se actualizó [`cpp_libfranka/include/panda_types.hpp`](cpp_libfranka/include/panda_types.hpp) a **Feedforward Dinámico + PD directo en espacio de par** ($\tau_{\text{maestro}} = M(q)\ddot{q}_d + C(q,\dot{q})\dot{q} + K_{p,\tau} e + K_{d,\tau}\dot{e}$) con `kKpTorque = {180, 180, 150, 150, 60, 50, 25} Nm/rad` y `kKdTorque = {22, 22, 20, 20, 10, 9, 5} Nm·s/rad`.
  - Validación en MuJoCo con fricción Coulomb simulada (`1.2–0.6 Nm`): error global **`10.38 mrad`** (`J5: 10.0 mrad`, `J6: 11.7 mrad`, `J7: 20.1 mrad`, $\max|\dot{\tau}| = 7.8\text{ Nm/s}$). Pruebas unitarias C++ (`test_offline_logic.cpp`, incluyendo prueba explícita de `M_77 = 0.0013`) aprobadas 4/4 con 0 warnings.
- **Diagnóstico en laboratorio del primer intento de Captura Física v2 y endurecimiento antiautocolisión:**
  - La prueba corta de 2 min completó sin incidentes; en la toma completa (`seed=202`), el brazo se detuvo en el paso `209,434` (`3.49 min`, `traj_id=9`) por reflex de riesgo de autocolisión.
  - El análisis del CSV parcial guardado automáticamente (`panda_real_18min_v2.csv`) confirmó **excelente desempeño de la ley PD v2** (cero vibraciones, $\max|\tau_{\text{sent}}| = 6.33\text{ Nm}$, latencia media `15.25 µs` / máx `55.55 µs`, errores RMS: `J1: 6.34`, `J2: 16.84`, `J3: 8.45`, `J4: 17.37`, `J5: 16.34`, `J6: 14.78`, **`J7: 25.51 mrad`** con recorrido real de `203°`, frente a `1,486 mrad` en v1).
  - **Causa raíz geométrica:** en `step=209,434`, `J4` (`-2.528 rad`) y `J6` (`+0.497 rad`) alcanzaron simultáneamente su mínimo global de toda la corrida mientras seguían cerrándose hacia `kQSafeMin`, plegando antebrazo (`link5`) hacia brazo superior/base y brida (`link7`) hacia el antebrazo (~`18.6 cm`), disparando la protección interna de autocolisión del Panda (fenómeno que en v1 no apareció porque la muñeca casi no se movía).
  - **Corrección aplicada y verificada ([`panda_types.hpp`](cpp_libfranka/include/panda_types.hpp) y [`panda_controller.cpp`](cpp_libfranka/src/panda_controller.cpp)):**
    - Límites de muestreo endurecidos: `J2 ∈ [-1.10, +1.10]`, `J4 ∈ [-2.30, -0.40]` y `J6 ∈ [+0.85, +3.20]`.
    - Nuevos márgenes geométricos en `real_kin_check`: `kMinFlangeZ = 0.18 m`, `kMinRadialDist = 0.25 m`, `kMinLinkZ = 0.14 m`, `kMinWristRadialDist = 0.20 m` (radio mínimo a la base para `J5..J7`) y `kMinFlangeShoulderDist = 0.32 m` (distancia 3D `kFlange ↔ kJoint2`).
    - Verificado con `test_offline_logic` (4/4 OK), compilación estricta de `panda_controller.cpp` (0 warnings) y simulación completa del plan de 18 min (`21.45 min` totales, mínimos garantizados: `fl_z >= 0.22 m`, `fl_r >= 0.29 m`, `wrist_r >= 0.23 m`, `dist(brida, J2) >= 0.42 m`, `J4 >= -2.30 rad`, `J6 >= +0.86 rad`).

---

## Etapa 6b — Captura Física Real v2 Completa Sin Paros (`panda_real_18min_v2`), QAT Real v2 y Verificación RTL `0 LSB`

- **Captura física oficial v2 completada al 100 % sin ningún paro ni reflex de autocolisión (`seed=202`, `libfranka 0.9.0-1`, 1 kHz):**
  - Artefactos: [`data/panda_real_18min_v2.csv`](data/panda_real_18min_v2.csv) (`858 MB`, `1,289,022` pasos continuos = `21.48 min` totales) y [`data/panda_real_18min_v2.npz`](data/panda_real_18min_v2.npz) (`1,121,335` muestras activas = `18.69 min` en 59 trayectorias: `772,967` Train / `164,857` Val / `183,511` Test, 0 NaN/Inf).
  - **Desempeño físico comprobado (v1 $\to$ v2):**
    - Latencia callback C++ real: **`15.11 µs` media** (`84.70 µs` máxima).
    - Error máximo global en 1.12M muestras: `3,296.22 mrad` $\to$ **`44.62 mrad`** (**74× menor**).
    - Errores RMS reales por articulación: `J1: 6.74`, `J2: 6.45`, `J3: 5.54`, `J4: 8.48`, `J5: 14.15`, `J6: 10.33`, **`J7: 23.47 mrad`** (con recorrido real completo de **`4.12 rad` = `236°`** en J7, frente a `0.34°` en v1).
    - `InputQuantizer (P99.9)`: `q` `49.98 dB`, `e` `44.63 dB` (`r ∈ [0.015, 0.039] rad`), `de` `31.21 dB`, `ddq_d` `30.11 dB`.
- **Entrenamiento QAT Integer-Only sobre datos físicos reales v2 ([`ml_qat/results_real_v2/`](ml_qat/results_real_v2/)):**
  - **Estudio de Suficiencia real v2 (`A5`):** `2.42 min: 0.282 Nm` $\to$ `6.93 min: 0.217 Nm` $\to$ `9.86 min: 0.213 Nm` $\to$ `12.88 min: 0.210 Nm` (meseta clara a partir de `~10 min` de Train).
  - **Embudo Pareto real v2 (`A1–A10`, 60 ép FP32 + 40 ép QAT en RTX 4070 Ti):** caída de **3× en RMSE real** frente a v1 (`0.573` $\to$ **`0.1888 Nm`**). La frontera de Pareto quedó dominada al 100 % por arquitecturas compactas FPGA (**`['A1', 'A2', 'A3', 'A4']`**):
    - **`A1`** (`32→32`, `2.61 KB`): `INT8 = 0.2211 Nm` (`gap = 2.24×`, `par = 0.00084 Nm`).
    - **`A2`** (`64→32`, `4.83 KB`): `FP32 = 0.1992` $\to$ **`INT8 = 0.1987 Nm`** (`gap = 2.67×`, J5–J7: `0.041 / 0.044 / 0.018 Nm`).
    - **`A3`** (`128`, `5.79 KB`, 2 capas): `FP32 = 0.1927` $\to$ **`INT8 = 0.1958 Nm`** (`gap = 3.09×`, `par = 0.00056 Nm`).
    - **`A4`** (`256`, `11.54 KB`, 2 capas — **#1 global INT8**): `FP32 = 0.1880` $\to$ **`INT8 = 0.1888 Nm`** (`par = 0.00034 Nm`), superando a **`A10`** (`108.18 KB`, `0.1895 Nm`, `gap = 10.37×`) con **9.4× menos BRAM**.
  - **Gráficas reales v2:** [`ml_qat/results_real_v2/data_sufficiency_curve.png`](ml_qat/results_real_v2/data_sufficiency_curve.png) y [`ml_qat/results_real_v2/pareto_10_architectures.png`](ml_qat/results_real_v2/pareto_10_architectures.png).
- **Verificación RTL *Bit-Exact* `0 LSB` sobre pesos físicos reales v2 ([`fpga/generated_real_v2/`](fpga/generated_real_v2/)):**
  - Verificadas en Verilator 5.055 las 6 arquitecturas (`A1, A2, A3, A4, A9, A10`) $\times$ 1,000 vectores reales de Test v2 = **42,000 salidas `int16` con `MaxErr = 0 LSB` exacto**:
    - `A1`: `320 cyc` (`3.20 µs` @ 100 MHz), `A2`: `544 cyc` (`5.44 µs`), `A3`: `713 cyc` (`7.13 µs`), **`A4`: `1,409 cyc` (`14.09 µs`)**, `A9`: `1,994 cyc` (`19.94 µs`), `A10`: `8,267 cyc` (`82.67 µs`).
  - Reporte: [`fpga/generated_real_v2/rtl_verification_report.csv`](fpga/generated_real_v2/rtl_verification_report.csv).

---

## Etapa 6c — Infraestructura Experimental de 4 Escenarios (OE1–OE5), Servidor Dual FP32/INT8 (`0 LSB`), Evaluador Cartesiano y RAPL

- **Exportación FP32 pura ([`fpga/export_fp32_to_cpp.py`](fpga/export_fp32_to_cpp.py)):** generados `fp32_model.bin` + 1,000 vectores dorados en [`fpga/generated_real_v2/{A1,A2,A3,A4,A9,A10}/`](fpga/generated_real_v2/) para el 2.° *benchmark* de OE2 (`A4`: `43.33 KB` FP32 vs. `11.54 KB` INT8, `-73.4 %` en almacenamiento).
- **Extensión de protocolo y controlador físico ([`protocol_fpga.hpp`](cpp_libfranka/include/protocol_fpga.hpp), [`panda_controller.cpp`](cpp_libfranka/src/panda_controller.cpp)):**
  - Añadido protocolo paralelo `0xAA 0x56` (`143 B` ida / `31 B` vuelta + CRC-8) para modos `FP32_SHADOW` y `FP32_CONTROL` con la misma capa de seguridad (*homing*, *crossfade* 3 s, *Watchdog*, `limitRate`) y lectura opcional de Intel RAPL (`energy_uj`) fuera del lazo de 1 kHz.
  - Verificado sintácticamente contra `libfranka 0.9.0` (`-Wall -Wextra -Wpedantic`, 0 warnings) y 4/4 pruebas unitarias en [`test_offline_logic.cpp`](cpp_libfranka/tests/test_offline_logic.cpp).
- **Motor dual y micro-benchmark C++17 ([`nn_inference_engine.hpp`](cpp_libfranka/include/nn_inference_engine.hpp), [`nn_udp_server.cpp`](cpp_libfranka/src/nn_udp_server.cpp), [`energy_microbench.cpp`](cpp_libfranka/src/energy_microbench.cpp)):**
  - Auto-verificación en las 6 arquitecturas reales v2 (`A1, A2, A3, A4, A9, A10`): **100 % `PASS_0_LSB` en INT8** (`42,000` salidas, `0 LSB`) y **`< 3.2e-6 Nm` en FP32** contra PyTorch.
  - Desempeño medido en CPU para `A4`: `ANN FP32 = 8.43 µs/inf`, `QNN INT8 (0 LSB) = 2.24 µs/inf` (`3.76×` aceleración), loopback UDP verificado (`58.8 µs` INT8 / `135.3 µs` FP32 desde cliente Python).
- **Evaluador físico articular + efector final 3D ([`ml_qat/evaluate_lab_benchmarks.py`](ml_qat/evaluate_lab_benchmarks.py)):** calcula RMSE articular (`mrad`), **RMSE cartesiano 3D de la brida (`mm`)** vía FK exacta del Panda, latencia (`media/P99/máx`), CRC y Watchdog, generando automáticamente **6 gráficas comparativas superpuestas** (incluyendo $q_d$ vs $q$, error $e(t)$, coordenadas `X/Y/Z` + curva 3D, ECDF y pares) más **carpetas `individual/`** con escala propia por corrida. Probado sobre v1 vs. v2 reales ([`ml_qat/lab_benchmarks_v1_vs_v2/`](ml_qat/lab_benchmarks_v1_vs_v2/)): el error del efector final bajó de `87.62 mm` (P95 `162.52 mm`) a **`8.03 mm` (P95 `14.03 mm`, incluso con perturbaciones al 50 %)**.
- **Instrumentación de recursos del sistema y FLOPs vs. INT-OPs (retroalimentación de asesor):**
  - Añadido [`sys_metrics.hpp`](cpp_libfranka/include/sys_metrics.hpp) e instrumentados `panda_controller.cpp`, `nn_udp_server.cpp` y `energy_microbench.cpp` para registrar automáticamente (en consola, `.stats.json` y CSV) **memoria pico (`MaxRSS/VmRSS` KB), hilos activos (`Threads`), `%CPU`, energía Intel RAPL y conteo exacto de FLOPs vs. INT-OPs**.
  - Resultados registrados en [`ml_qat/results_real_v2/cpu_microbench_local.csv`](ml_qat/results_real_v2/cpu_microbench_local.csv): en **`A4`**, la red pasa de **`21,830 FLOPs`** (ANN FP32) a **`0 FLOPs`** en el núcleo INT8/FPGA (**`-100 %`**) y **`112 FLOPs`** totales incluyendo frontera de cuantización en PC (**`-99.49 %` de reducción total de FLOPs**), con `-73.34 %` en tamaño de modelo (`43.30 → 11.54 KB`) y aceleración CPU de `2.5–6.3×`.
  - Añadido [`cpp_libfranka/measure_hw_flops_perf.sh`](cpp_libfranka/measure_hw_flops_perf.sh) para medición directa en contadores hardware PMU (`perf stat`) en la PC del laboratorio (incluyendo FLOPs internos de `libfranka`).
- **Figura 8 generada y verificada ([`docs_figures/arquitectura_4_escenarios_benchmark_tt2.png`](docs_figures/arquitectura_4_escenarios_benchmark_tt2.png)):** diagrama completo de los 4 escenarios experimentales y flujo de datos/energía mapeado a OE1–OE5.

---

## Próximas Etapas Pendientes
- [ ] **Etapa 7 (Quartus + Tarjeta DE25-Nano):** Síntesis en Quartus Prime Pro de las candidatas reales v2 (`A1, A2, A3, A4` y contraste `A9/A10`, usando [`fpga/generated_real_v2/`](fpga/generated_real_v2/)), reportes reales de ALMs, M20K, DSPs, $F_{\max}$ y Power Analyzer, carga del *bitstream* y validación física en `SHADOW` $\to$ `FPGA_CONTROL`.
- [ ] **Etapa 8 (Documentación):** Redacción integral de `Documentacion/TT2/TT2.tex` integrando toda esta trazabilidad y los resultados experimentales físicos.
