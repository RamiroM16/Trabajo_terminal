# Diario de Contexto y Sincronización Multi-Máquina — Trabajo Terminal (TT2)

> **Propósito:** Mantener unificado el entorno de trabajo y el contexto de decisiones entre la **Laptop**, la **PC de Escritorio (RTX 4070 Ti / Quartus / FPGA)** y la **PC del Laboratorio (Intel NUC + Franka Emika Panda)**.  
> **Regla obligatoria (ver `AGENTS.md` §5 y `.agents/skills/sincronizacion-multi-maquina/SKILL.md`):** Todo agente debe leer este archivo al iniciar una sesión o tras un `git pull`, y actualizarlo con hallazgos, acuerdos técnicos y siguientes pasos antes de hacer `git push`.

---

## 1. Snapshot del Estado Actual

- **Rama activa:** `analyze_current_project` (`origin`: `https://github.com/RamiroM16/Trabajo_terminal.git`)
- **Identidad Git del proyecto:** `RamiroM16 <rmd161297@gmail.com>`
- **Estado de Objetivos Específicos TT2 (`Documentacion/TT2/TT2.tex`):**
  - **OE1–OE5:** **100 % cubiertos** con evidencia física real sobre el manipulador **Franka Emika Panda (7 GDL @ 1 kHz)**, mediciones energéticas reales **Intel RAPL** contra `libfranka::Model`, perfiles de recursos y verificación *bit-exact* **`0 LSB`** en Verilator RTL para **18 modelos** (`6 × INT8`, `6 × INT6`, `6 × INT4`).
  - **OE6 (Redacción de `Documentacion/TT2/TT2.tex`):** Pendiente de iniciar — **pausado intencionalmente** hasta terminar de discutir resultados y decidir/ejecutar la evaluación en FPGA (**DE25-Nano**).
- **Paquetes maestros de referencia ya versionados en el repositorio:**
  - Cierre multiprecisión final (`Tradicional`, `FP32`, `INT8`, `INT6`, `INT4` + Energía Nivel 1 + Shadow vs. Lazo Cerrado): `franka_fpga_ws/ml_qat/lab_benchmarks_s999_final_multiprecision/`
    - `RESUMEN_EXPERIMENTAL_FINAL_TT2.md`
    - `master_multiprecision_tt2.csv`, `shadow_int6_int4_summary.csv`
    - `tablas_latex_multiprecision_tt2.tex` (4 tablas `booktabs` listas para `TT2.tex`)
    - 8 figuras maestras (200 DPI) + 28 individuales + respaldos ligeros en `lab_stats/`
  - Cierre previo `INT8 v3`: `franka_fpga_ws/ml_qat/lab_benchmarks_s999_int8_v3/`
  - Baseline `OE1`/`OE2` (`Tradicional` + `FP32`): `franka_fpga_ws/ml_qat/lab_benchmarks_s999_oe1_oe2/`
  - RTL verificados a `0 LSB` listos para Quartus Prime Pro:
    - `franka_fpga_ws/fpga/generated_real_v3/` (`INT8`)
    - `franka_fpga_ws/fpga/generated_real_v3_int6/` (`INT6`)
    - `franka_fpga_ws/fpga/generated_real_v3_int4/` (`INT4`)
  - Bitácora técnica completa (Etapas 1 a 6h): `franka_fpga_ws/BITACORA_IMPLEMENTACION_TT2.md`
  - **Nota sobre archivos pesados:** Los `.csv` crudos (`data/Data_completa/`, `data/Paso_6/`, etc.) están en `.gitignore` y viven localmente (no subirlos a git). Todos los `.stats.json` y resúmenes ligeros sí están respaldados en `lab_stats/`.

---

## 2. Acuerdos, Discusiones y Puntos Obligatorios para Redactar en `TT2.tex`

> **IMPORTANTE para la redacción de `TT2.tex`:** Todos los puntos de esta sección han sido discutidos y acordados con el usuario y **deben verse reflejados explícitamente** en los capítulos de Resultados, Discusión y/o Trabajo Futuro de `Documentacion/TT2/TT2.tex`.

### 2.1. Latencia RTT del lazo cerrado vs. Latencia pura de inferencia
- **Aclaración clave:** En los benchmarks físicos del robot, el control tradicional (`5.9 µs`) corre *in-process* dentro de `panda_controller`, mientras que las redes neuronales (`31–82 µs` RTT) corren en un proceso separado (`nn_udp_server`) comunicado por **socket UDP loopback + CRC-16 + cambio de contexto del kernel Linux** (diseño *drop-in* para sustituir el servidor CPU por una FPGA vía Ethernet sin modificar el cliente).
- La **inferencia pura en CPU** (sin UDP) es únicamente `0.86–15.7 µs` (`lab_energy_nivel1_completo.csv`) / `1.6–19.0 µs` dentro del servidor (`nn_server_runs.csv`). El ~80–90 % del RTT en lazo cerrado corresponde al transporte UDP/OS, no al cómputo neuronal.

### 2.2. Por qué `libfranka` y `FP32` son tan rápidos en x86-64 y por qué `INT8 ≈ INT6 ≈ INT4` en CPU
- **FPUs vectoriales AVX2/FMA en la Intel NUC:** Una CPU x86-64 moderna ejecuta 8 operaciones `FP32` o 4 `FP64` por ciclo en unidades vectoriales de 256 bits, y `libfranka::Model` emplea ecuaciones simbólicas cerradas y factorizadas específicas del Panda que caben en caché L1 (`1.15 µs/ciclo`, `34.87 µJ/ciclo`).
- **Aun así, `A1` cuantizada vence al controlador analítico real en CPU:** `A1 INT8` (`2.61 KB`, `0.863 µs`, **`20.74 µJ`**) y `A1 INT6` (`2.04 KB`, `0.862 µs`, **`21.27 µJ`**) superan a `libfranka::Model` en velocidad (**`1.33–1.34×`**) y en energía RAPL (**`-40.44 %` y `-38.92 %`**), completando los `168.59 s` en el Panda con `WD = 0` y `0 FLOPs` en núcleo.
- **Granularidad mínima de byte en x86-64:** Las CPUs x86-64 carecen de ALUs nativas de 6 bits y 4 bits (los pesos se cargan como `int8_t` y se acumulan en `int32_t`). Por ello `INT8 ≈ INT6 ≈ INT4` en tiempo y energía sobre PC, obteniéndose el ahorro energético del salto `FP32 → Entero` en redes grandes (`A9`: `-54.6 %`, `2.44×`; `A10`: `-73.3 %`, `4.50×`), mientras `INT6`/`INT4` reducen progresivamente el almacenamiento empaquetado (`-73.3 % → -79.4 % → -85.5 %` en `A4`, hasta `-87.0 %` en `A10`).
- **Transparencia de microarquitectura en `A3`/`A4` (`Paso_6`):** El `std::clamp` paramétrico dentro del lazo interno de la capa 1 del motor multi-bit inhibió la auto-vectorización SIMD en redes de 1 sola capa oculta (`A4 INT8`: `5.07 µs / 134.6 µJ` frente a `2.13 µs / 61.0 µJ`, `-53.1 %` vs. `FP32`, medido en el motor INT8 dedicado previo). Documentar este hallazgo demuestra rigor de análisis de software de bajo nivel.

### 2.3. Frontera de nivel de sistema (Franka) y proyección hacia sistemas embebidos reales (STM32 CORDIC/NPU vs. FPGA)
- **Nivel de sistema del Franka Emika Panda:** Explicitar en `TT2.tex` que en el Panda la compensación de gravedad $g(\bm{q})$ y los lazos de corriente corren embebidos en la caja FCI, mientras la dinámica inercial/Coriolis (`libfranka::Model`) se evalúa en una PC huésped x86-64 (`34–35 W` de paquete CPU), la cual representa un **techo de cómputo de propósito general**, no un entorno embebido real.
- **Piso real de comparación en sistemas embebidos (previsión / discusión técnica):**
  - En un sistema embebido autónomo sin PC huésped, un microcontrolador tradicional con FPU + acelerador trigonométrico CORDIC (ej. **STM32G4 / STM32H7**) tendría que calcular la dinámica del robot (14 evaluaciones `sin`/`cos` + álgebra matricial `FP32`/`FP64` en serie), incurriendo en mayor latencia y consumo energético.
  - Alternativamente, los MCUs modernos con NPU embebida (ej. **STM32N6** con aceleración nativa `INT8`/`INT4`) y las **FPGAs dedicadas (DE25-Nano)** constituyen los competidores directos en embebidos: una QNN `INT8`/`INT6` ocupa apenas `2.0–8.9 KB` (cabe entera en SRAM/TCM o BRAM `M20K` on-chip), requiere **`0 FLOPs`** en núcleo y solo lee estados para ejecutar la inferencia directamente en hardware paralelo sin OS ni stack UDP.
  - **Regla de rigor:** Separar claramente las mediciones experimentales directas de la discusión/proyección embebida, y respaldar cualquier mención a familias comerciales (STM32G4/H7/N6) con hojas de datos o referencias reales.

### 2.4. Frontera empírica de estabilidad a 4 bits (`INT4`: Shadow vs. Lazo Cerrado) y `INT6` como punto dulce
- **`INT6` (`W6/A6/X6`):** **6/6 arquitecturas** estables durante los `168.59 s` (`WD = 0`). **`A4 INT6` (`8.92 KB`, `-79.4 %` vs. `FP32`)** alcanzó **`7.18 mm`** en EE 3D (`+0.05 mm` vs. Tradicional `7.13 mm` y mejor que `A4 FP32` de `43.30 KB`).
- **`INT4` (`W4/A4/X4`):** **4/6 arquitecturas (`A3, A4, A9, A10`)** completaron `168.59 s` con `WD = 0`. En cambio **`A1 INT4` (`1.46 KB`)** y **`A2 INT4` (`2.63 KB`)** dispararon el Watchdog de forma reproducible (`t_act = 5.92 s` en `J1 = -5.10 Nm`; `t_act = 6.17 s` en `J5 = +2.50 Nm`) pese a `CRC = 100.000 %` y **`0` violaciones en modo Shadow**. Esto prueba experimentalmente el **corrimiento de distribución en lazo cerrado (*closed-loop covariate shift*)** y fija un umbral mínimo empírico de capacidad ($\ge 128$ neuronas ocultas / `3.17 KB`) para control dinámico estable a 4 bits en 7 GDL.

### 2.5. Determinismo en Tiempo Real (Linux `powersave` vs. `performance + SCHED_FIFO` vs. FPGA)
- Bajo `powersave` + `SCHED_OTHER`, Linux produjo bloqueos de hasta `11 ms` (disparando el Watchdog por timeout UDP en `A9`) y picos RTT de `~400 µs` en `A2`/`A4`.
- Al aplicar `performance` + `chrt -f 50` (`SCHED_FIFO`), desaparecieron los paquetes perdidos (`100.000 %` CRC) y los picos RTT cayeron a la mitad (`92.9 µs` en `A9`, `202.6 µs` en `A2`, `191.1 µs` en `A4`). Esto fundamenta directamente el valor del determinismo en silicio (`0 ns` de jitter) en una FPGA.

### 2.6. Interés activo en probar/sintetizar en FPGA (DE25-Nano)
- El usuario expresó interés específico en evaluar la **FPGA (DE25-Nano)** para demostrar menor consumo energético frente a la PC/microprocesadores tradicionales (piso real de comparación embebida):
  - **Nivel A (en PC de escritorio con Quartus Prime Pro):** Síntesis post-fit + Timing Analyzer ($F_{\max}$, latencia `0 ns` jitter) + Power Analyzer (mW y µJ/inferencia) de `A1`, `A4` y `A9` en `INT8`, `INT6` e `INT4`, evidenciando la caída real de área (ALMs/DSPs/M20K) y potencia dinámica entre 8, 6 y 4 bits.
  - **Nivel B (tarjeta física DE25-Nano):** Cargar bitstream, validar `0 LSB` en hardware real con los vectores `s999` del Panda y medir potencia física real de la tarjeta frente a la NUC/PC.
- **Pendiente de confirmar por el usuario:** disponibilidad de Quartus Prime Pro en la PC de escritorio, disponibilidad física de la DE25-Nano y plazo de entrega del borrador de `TT2.tex`.

---

## 3. Roles de cada Máquina en el Flujo de Trabajo

| Máquina | Rol Principal | Qué hace habitualmente |
| :--- | :--- | :--- |
| **Laptop** | Análisis, documentación, seguimiento de laboratorio, edición ligera | Diagnóstico de CSVs locales (`Paso_6/`, `Data_completa/`), generación de gráficas/tablas, discusión técnica y redacción de `TT2.tex`. |
| **PC de Escritorio (RTX 4070 Ti)** | Entrenamiento QAT pesado, Verilator RTL y **Quartus Prime Pro / FPGA** | Entrenamiento PyTorch GPU, exportación RTL, simulación masiva Verilator, síntesis/Timing/Power en Quartus y pruebas con la DE25-Nano. |
| **PC del Laboratorio (Intel NUC)** | Ejecución física en tiempo real sobre el Franka Emika Panda (`1 kHz`) | Compilación `cpp_libfranka`, corridas `SHADOW`/`FPGA_CONTROL` (`performance` + `chrt -f 50`), micro-benchmarks Intel RAPL (`energy_microbench`). |

---

## 4. Registro Cronológico de Sesiones

### Sesión 2026-12-23 (Laptop) — Cierre experimental `Paso_6`, discusión arquitectura CPU/embebidos/FPGA y creación de sincronización multi-máquina
- **Commits:** `788e863` (cierre multiprecisión Paso 6 + Etapa 6h) + commit actual (creación de `CONTEXTO_SESIONES.md`, skill `sincronizacion-multi-maquina` y actualización de `AGENTS.md` §5).
- **Qué se hizo:**
  1. Se analizaron las 14 corridas físicas de lazo cerrado (`6×INT6`, `6×INT4`, `2×INT8_perf`), las 12 corridas Shadow y `lab_energy_nivel1_completo.csv` en `franka_fpga_ws/data/Paso_6/`.
  2. Se generó y verificó visualmente el paquete maestro `franka_fpga_ws/ml_qat/lab_benchmarks_s999_final_multiprecision/` (8 figuras maestras, 28 individuales, 4 tablas LaTeX `booktabs`, CSVs maestros, `RESUMEN_EXPERIMENTAL_FINAL_TT2.md` y respaldos `lab_stats/`).
  3. Se actualizó `franka_fpga_ws/BITACORA_IMPLEMENTACION_TT2.md` con la Etapa 6h.
  4. Se discutió con el usuario:
     - Por qué la latencia RTT (`31–82 µs`) incluye overhead UDP/OS y por qué `libfranka` (`1.15 µs`) aprovecha AVX2/FMA en la NUC mientras `INT8 ≈ INT6 ≈ INT4` en x86-64.
     - Cómo reflejar en `TT2.tex` la frontera del nivel de sistema del Panda y la proyección/comparación frente a sistemas embebidos reales (STM32 con CORDIC / NPU y FPGA dedicada).
     - El deseo de evaluar/probar la FPGA (DE25-Nano) para demostrar consumo energético inferior al de una PC/microprocesador tradicional.
  5. Se instauró este archivo (`CONTEXTO_SESIONES.md`) y la skill `.agents/skills/sincronizacion-multi-maquina/SKILL.md` para unificar Laptop y PC de escritorio.
- **Siguiente paso sugerido (en Laptop o PC de escritorio):**
  - Continuar la plática sobre dudas pendientes de resultados y confirmar si en la **PC de escritorio** se ejecutará **Quartus Prime Pro (Nivel A: síntesis + Timing + Power Analyzer para `A1/A4/A9` en `INT8/INT6/INT4`)** y/o pruebas físicas en la **DE25-Nano (Nivel B)** antes de redactar `Documentacion/TT2/TT2.tex`.

---

<!-- PLANTILLA PARA NUEVAS SESIONES (copiar y agregar arriba o al final cronológicamente):
### Sesión YYYY-MM-DD (Laptop / PC de Escritorio / NUC Lab) — Título breve
- **Commits:** `<sha>`
- **Qué se hizo:**
  1. ...
- **Decisiones / Notas nuevas para `TT2.tex`:**
  - ...
- **Siguiente paso para la otra máquina:**
  - ...
-->
