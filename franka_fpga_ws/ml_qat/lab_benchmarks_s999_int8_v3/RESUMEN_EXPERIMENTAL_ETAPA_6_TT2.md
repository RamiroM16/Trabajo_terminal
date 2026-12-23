# Síntesis Experimental Consolidada — Etapa 6 (TT2: Franka Emika Panda a 1 kHz)

Documento maestro de respaldo técnico para la redacción de los capítulos de **Implementación del sistema** y **Análisis de resultados** de `Documentacion/TT2/TT2.tex` y defensa ante el comité de UPIITA-IPN.

Consolida la evidencia completa de las campañas físicas en el manipulador **Franka Emika Panda (7 GDL)** a **1 kHz** (`libfranka 0.9.0-1`), abarcando **OE1 (Controlador Dinámico Analítico Tradicional)**, **OE2 (Redes Neuronales FP32 en CPU)** y el puente **QNN `INT8 v3` (*Integer-Only*, bit-exacto `0 LSB` respecto al RTL SystemVerilog de la Terasic DE25-Nano)** sobre la trayectoria inédita estándar `--seed 999` (`168.59 s` activos = `168,588` pasos continuos a `1 kHz` por corrida, `1,011,528` pasos acumulados en `INT8 v3`).

---

## 1. Registro Completo de Hallazgos Científicos y de Ingeniería (Etapas 6a – 6f)

Estos cinco hallazgos experimentales —descubiertos y resueltos sobre el robot físico real— constituyen contribuciones técnicas de alto valor para la discusión de resultados en `TT2.tex`:

1. **Brecha Sim-to-Real en la inercia de la muñeca ($M_{77}$ vs. `armature` de MuJoCo — Etapa 6a $\to$ 6b):**
   * En simulación (`panda_torque_scene.xml`, Menagerie), el parámetro `armature="0.1"` eleva artificialmente la inercia de la muñeca ($M_{77} \approx 0.102\text{ kg}\cdot\text{m}^2$), mientras que `libfranka::Model::mass()` entrega la inercia física real sin armatura ($M_{77} \approx 0.0013\text{ kg}\cdot\text{m}^2$, **78× menor**).
   * Con la ley v1 en espacio de aceleración ($\tau = M(q)(\ddot{q}_d + K_p e + K_d \dot{e}) + C\dot{q}$), la rigidez efectiva en muñeca cayó a `0.08–0.88 Nm/rad`, impidiendo que `J7` venciera su fricción estática real (recorrido `0.34°`, `e_rms = 1,486 mrad`, error máximo global `3,296 mrad`).
   * Al migrar a **Feedforward Dinámico + PD directo en espacio de par** ($\tau = M(q)\ddot{q}_d + C(q,\dot{q})\dot{q} + K_{p,\tau} e + K_{d,\tau}\dot{e}$, `Kp_tau = {180,180,150,150,60,50,25} Nm/rad`, `Kd_tau = {22,22,20,20,10,9,5} Nm·s/rad`), el error máximo global en 1.12M muestras cayó **74×** (`3,296 → 44.62 mrad`), `J7` recorrió **`236°`** con `23.47 mrad` RMS, el error del efector final bajó de `87.62 mm` a **`8.03 mm`** (con perturbaciones al 50 %) y el RMSE offline de las redes QAT cayó **3×** (`0.573 → 0.1888 Nm`).

2. **Autocolisión geométrica oculta al recuperar el seguimiento de la muñeca (Etapa 6a $\to$ 6b):**
   * En el primer intento de captura v2 (`seed=202`), al seguir fielmente las 7 articulaciones, `J4` (`-2.528 rad`) y `J6` (`+0.497 rad`) alcanzaron simultáneamente su mínimo global en el paso `209,434` (`3.49 min`), plegando `link5` hacia el brazo superior y `link7` hacia `link5` (~`18.6 cm`), disparando el reflex interno de autocolisión del Panda.
   * Al endurecer los rangos seguros (`J2 ∈ [-1.10, +1.10]`, `J4 ∈ [-2.30, -0.40]`, `J6 ∈ [+0.85, +3.20]`) y añadir verificación 3D `kFlange ↔ kJoint2` (`>= 0.32 m`) y radio mínimo de `J5..J7` a la base (`>= 0.20 m`) en `real_kin_check`, la captura oficial v2 (`21.48 min`, `1,289,022` pasos) completó al **100 % sin un solo paro ni reflex**.

3. **Saturación de cuantización de entrada en lazo cerrado sobre `J7` y corrección por holgura dinámica `2.5×` (Etapa 6d $\to$ 6e $\to$ 6f):**
   * En los primeros ensayos autónomos `INT8 v2` sobre `--seed 999`, la cuantización `P99.9` sin holgura fijó el techo de `e_7` en `±38.65 mrad`. Al presentarse errores físicos de `40–53 mrad` en la muñeca a los `17.5 s`, el canal `q_in[20]` se saturó en `+127`, congelando el par neuronal en `~1.05–1.15 Nm` (borde de fricción seca de `J7`) y disparando el *Software Watchdog* (`|τ_nn - τ_m| > 2.5 Nm`) a los `21.9 s` con rollback suave de `0.5 s` y **cero paros físicos** (demostrando en físico la eficacia de la salvaguarda).
   * Al introducir factores de holgura (*headroom*) en `InputQuantizer.fit` (`dq × 1.3`, `e × 2.5`, `de × 2.5`, `ddq_d × 1.6`, llevando `e_7` a `±96.63 mrad` con resolución `0.76 mrad/LSB`) sin alterar protocolo ni RTL, la saturación en los 35 canales cayó de `17.35 %` en `e_7` a **`0.0000 %` exacto (`0` de `1,011,528` muestras en las 6 corridas físicas v3)**, y el RMSE offline bajó hasta **`0.1800 Nm` (`A4`)**.

4. **Paridad y superioridad práctica de `QNN INT8 v3 (0 LSB)` frente a `ANN FP32` en el manipulador físico (Etapa 6f):**
   * Sobre la misma trayectoria inédita `--seed 999`, **las 6 redes `INT8 v3` completaron `168.59 s` autónomos con `Watchdog = 0` y `Sat = 0`**.
   * **`INT8 v3` superó a `FP32` en precisión articular en 5 de las 6 arquitecturas** (`A2: -0.61`, `A3: -0.31`, `A4: -0.69`, `A9: -0.86`, `A10: -0.67 mrad`), atribuible a la regularización implícita del entrenamiento QAT + calibración con holgura que redujo el error en la muñeca `J7` de `26.7–28.6 mrad` (FP32) a **`24.75–26.04 mrad`** (INT8 v3).
   * Las arquitecturas compactas dominan la frontera de Pareto física: **`A4` (`11.54 KB`)** logró el mejor RMSE articular (**`12.94 mrad`**, `+0.53 mrad ≈ 0.03°` respecto al analítico `12.41 mrad`); **`A9` (`22.30 KB`)** logró el mejor RMSE cartesiano 3D (**`7.26 mm`**, solo **`+0.13 mm`** respecto al analítico `7.13 mm`); e incluso **`A2` (`4.83 KB`)** y **`A1` (`2.61 KB`)** superaron a **`A10` (`108.18 KB`)** con `22.4×` a `41.4×` menos memoria BRAM.

5. **Evidencia experimental de no-determinismo de CPU Linux vs. necesidad de aceleración FPGA (Etapa 6f):**
   * Antes de fijar prioridad tiempo real (`SCHED_FIFO`) y gobernador `performance` en la NUC, el servidor `nn_udp_server` corriendo en `SCHED_OTHER` sufrió una pausa del planificador Linux de **`11 ms`** (`steps 113435–113445` en `A9`) pese a tener un tiempo medio de inferencia de apenas `17 µs`, además de variar su velocidad `3.7×` según el estado energético (`powersave` vs. `performance`).
   * Al activar `performance` + `chrt -f 50`, `A9` cayó a **`4.73 µs` de inferencia (`31.1 µs` RTT medio, `92.9 µs` máx, `100.000 %` CRC)** y `A10` completó con `0` paquetes perdidos (`193.6 µs` máx). Este fenómeno demuestra empíricamente por qué una CPU de propósito general bajo un SO convencional requiere mitigaciones críticas para tiempo real duro a `1 kHz`, mientras que el acelerador RTL en la **Terasic DE25-Nano** garantiza latencia determinista de **`3.20–19.94 µs` (`A1–A9`) con `0 µs` de jitter**.

---

## 2. Tabla Maestra Consolidada (OE1 vs. OE2 FP32 vs. QNN INT8 v3 0-LSB vs. FPGA RTL)

Fuente CSV: [`master_comparison_oe1_oe2_int8v3.csv`](master_comparison_oe1_oe2_int8v3.csv)

| Modelo | Ocultas | Params | Mem. `FP32→INT8` (`Δ%`) | FLOPs `FP32→INT8` (`Δ%`) | Energía RAPL `FP32→INT8` (`Δ%`) | RMSE Art. `FP32→INT8` [mrad] | EE 3D `FP32→INT8` [mm] | P95 EE `INT8` [mm] | `τ_nn vs τ_m` [Nm] | RTL `@100 / @200 MHz` [µs] | Err. RTL |
| :--- | :---: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| **Tradicional (OE1)** | Analítico | — | — | `140` (alg.) | `0.11 µJ` (alg.) | **`12.41`** | **`7.13`** | `11.22` | — | — | — |
| **A1** | `32→32` | `2,439` | `9.80→2.61 KB` (`-73.3%`) | `4,870→0/112` (`-97.70%`) | `26.18→14.52 µJ` (`-44.5%`) | `12.68 → 13.16` | `7.22 → 7.48` | `11.94` | `0.2042` | **`3.20 / 1.60`** | `0 LSB` |
| **A2** | `64→32` | `4,615` | `18.30→4.83 KB` (`-73.6%`) | `9,190→0/112` (`-98.78%`) | `52.45→23.57 µJ` (`-55.1%`) | `13.60 → `**`12.99`** | `7.55 → 7.43` | `11.74` | `0.1874` | **`5.44 / 2.72`** | `0 LSB` |
| **A3** | `128` | `5,511` | `21.80→5.79 KB` (`-73.4%`) | `10,950→0/112` (`-98.98%`) | `61.34→30.22 µJ` (`-50.7%`) | `13.40 → `**`13.10`** | `7.35 → 7.40` | `11.82` | `0.1843` | **`7.13 / 3.56`** | `0 LSB` |
| **A4** | `256` | `11,015` | `43.30→11.54 KB` (`-73.3%`) | `21,830→0/112` (`-99.49%`) | `130.19→61.01 µJ` (`-53.1%`) | `13.63 → `**`12.94`** | `7.26 → 7.30` | **`11.46`** | `0.1953` | **`14.09 / 7.04`** | `0 LSB` |
| **A9** | `128→128 skip` | `22,023` | `86.30→22.30 KB` (`-74.2%`) | `43,974→0/112` (`-99.75%`) | `306.96→94.84 µJ` (`-69.1%`) | `13.82 → `**`12.96`** | `7.43 → `**`7.26`** | `11.58` | `0.2172` | **`19.94 / 9.97`** | `0 LSB` |
| **A10** | `256→256→128` | `108,807` | `425.3→108.18 KB` (`-74.6%`) | `217,030→0/112` (`-99.95%`) | `1,841→387.8 µJ` (`-78.9%`) | `13.95 → `**`13.28`** | `7.15 → 7.54` | `12.13` | `0.1859` | `82.67 / 41.34` | `0 LSB` |

> *Nota metodológica sobre FLOPs:* `0/112` indica **0 FLOPs** dentro del núcleo entero de la red neuronal (`INT8`/FPGA) y `112 FLOPs` en la frontera de cuantización/descuantización de PC (`35` entradas + `7` salidas). Todas las corridas `INT8 v3` completaron `168.59 s` (`168,588` pasos) con `Watchdog = 0` y `Sat = 0`.

---

## 3. Tablas Individuales Detalladas por Arquitectura (`INT8 v3`, 7 Articulaciones)

Cada arquitectura cuenta además con sus 5 figuras individuales en escala propia dentro de [`individual/`](individual/).

### 3.1. Resumen Comparativo por Articulación `J1–J7` (RMSE [mrad])

| Controlador | J1 | J2 | J3 | J4 | J5 | J6 | J7 | Global [mrad] | EE 3D [mm] |
| :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| **Tradicional (OE1)** | 6.51 | 6.11 | 5.95 | 8.67 | 14.62 | 10.82 | **23.62** | **12.41** | **7.13** |
| **FP32 A1** | 6.61 | 6.60 | 5.98 | 9.09 | 14.60 | 10.94 | 24.23 | 12.68 | 7.22 |
| **INT8 v3 A1 (2.6 KB)** | 7.21 | 6.50 | 6.58 | **8.45** | 14.97 | 12.59 | **24.93** | 13.16 | 7.48 |
| **FP32 A2** | 6.67 | 6.47 | 6.01 | 9.14 | 14.69 | 10.95 | 27.43 | 13.60 | 7.55 |
| **INT8 v3 A2 (4.8 KB)** | 7.13 | 6.58 | 6.15 | 8.72 | 14.83 | 11.86 | **24.75** | **12.99** | 7.43 |
| **FP32 A3** | 6.46 | 6.57 | 6.17 | 9.18 | 14.82 | 10.93 | 26.66 | 13.40 | 7.35 |
| **INT8 v3 A3 (5.8 KB)** | 6.85 | 6.39 | 6.21 | 8.79 | 14.96 | 11.77 | **25.19** | **13.10** | 7.40 |
| **FP32 A4** | 6.63 | 6.58 | 5.86 | 9.01 | 14.84 | 10.78 | 27.58 | 13.63 | 7.26 |
| **INT8 v3 A4 (11.5 KB)** | 6.85 | 6.59 | 6.11 | **8.63** | **14.66** | 11.30 | **25.04** | **12.94** | 7.30 |
| **FP32 A9** | 6.62 | 6.35 | 5.98 | 9.34 | 14.59 | 10.81 | 28.30 | 13.82 | 7.43 |
| **INT8 v3 A9 (22.3 KB)** | 6.72 | **6.36** | **5.92** | 8.85 | 14.92 | **11.06** | **25.15** | **12.96** | **7.26** |
| **FP32 A10** | 6.57 | 6.27 | 5.71 | 9.11 | 15.07 | 10.85 | 28.62 | 13.95 | 7.15 |
| **INT8 v3 A10 (108 KB)** | 6.78 | 6.61 | **5.80** | 9.09 | 15.04 | 11.11 | **26.04** | **13.28** | 7.54 |

### 3.2. Fichas Individuales de Error y Discrepancia de Par por Junta (`INT8 v3`)

* **`A1` (`32→32`, `2.61 KB`, `320` ciclos = `3.20 µs` @ 100 MHz):** `CRC 100.000%`, `WD=0`, `Sat=0`, latencia PC `63.4 / 119.8 / 213.9 µs` (`srv 0.96 µs`), `EE = 7.48 mm` (`P95 11.94`, `máx 25.30`). Discrepancia máx `|τ_nn - τ_m|` por junta: `[2.17, 1.94, 1.18, 1.45, 0.44, 0.49, 0.17] Nm` (en J7 máx `0.173 Nm`, **14× por debajo** del límite Watchdog `2.5 Nm`). Carpeta: [`individual/int8_v3_a1_2_6kb/`](individual/int8_v3_a1_2_6kb/).
* **`A2` (`64→32`, `4.83 KB`, `544` ciclos = `5.44 µs` @ 100 MHz):** `CRC 99.999%`, `WD=0`, `Sat=0`, latencia PC `77.3 / 226.2 / 398.4 µs`, `EE = 7.43 mm` (`P95 11.74`, `máx 23.16`), mejor `J7` de toda la familia (`24.75 mrad`). Discrepancia máx `|τ_nn - τ_m|`: `[1.70, 3.03, 0.95, 1.51, 0.43, 0.73, 0.49] Nm`. Carpeta: [`individual/int8_v3_a2_4_8kb/`](individual/int8_v3_a2_4_8kb/).
* **`A3` (`128`, `5.79 KB`, `713` ciclos = `7.13 µs` @ 100 MHz, 2 capas):** `CRC 100.000%`, `WD=0`, `Sat=0`, latencia PC `74.4 / 194.6 / 380.5 µs` (`srv 1.92 µs`), menor error máximo EE 3D (`19.66 mm`, empatando al tradicional `19.62 mm`) y menor `τ_nn vs τ_m` global (`0.1843 Nm`). Discrepancia máx `|τ_nn - τ_m|`: `[1.34, 1.49, 0.94, 1.52, 0.36, 0.35, 0.24] Nm`. Carpeta: [`individual/int8_v3_a3_5_8kb/`](individual/int8_v3_a3_5_8kb/).
* **`A4` (`256`, `11.54 KB`, `1,409` ciclos = `14.09 µs` @ 100 MHz, 2 capas — #1 Articular):** `CRC 99.999%`, `WD=0`, `Sat=0`, mejor RMSE articular global (**`12.94 mrad`**), mejor `P95 EE` (**`11.46 mm`**) y mejor RMSE offline (`0.1800 Nm`). Discrepancia máx `|τ_nn - τ_m|`: `[1.71, 1.62, 1.19, 1.75, 0.35, 0.41, 0.26] Nm`. Carpeta: [`individual/int8_v3_a4_11_5kb/`](individual/int8_v3_a4_11_5kb/).
* **`A9` (`128→128 skip`, `22.30 KB`, `1,994` ciclos = `19.94 µs` @ 100 MHz — #1 Cartesiano 3D y Determinismo CPU):** `CRC 100.000%`, `WD=0`, `Sat=0`, mejor RMSE EE 3D (**`7.26 mm`**, `+0.13 mm` vs. OE1), `12.96 mrad` articular, y con `performance + chrt -f 50` logró la menor latencia en tiempo real (**`31.1 / 69.8 / 92.9 µs`**, `srv 4.73 µs`). Discrepancia máx `|τ_nn - τ_m|`: `[1.89, 2.15, 1.40, 1.61, 0.56, 0.65, 0.33] Nm`. Carpeta: [`individual/int8_v3_a9_22_3kb/`](individual/int8_v3_a9_22_3kb/).
* **`A10` (`256→256→128`, `108.18 KB`, `8,267` ciclos = `82.67 µs` @ 100 MHz — Techo de Capacidad):** `CRC 100.000%`, `WD=0`, `Sat=0`, latencia PC `77.0 / 127.0 / 193.6 µs` (`srv 15.44 µs`, `0` paquetes fallidos con `performance + chrt -f 50`), `13.28 mrad` articular, `7.54 mm` EE 3D. Demuestra empíricamente el rendimiento decreciente de sobredimensionar la red en hardware embebido (`9.4×` más BRAM que `A4` con `+0.34 mrad` y `+0.24 mm` de error). Carpeta: [`individual/int8_v3_a10_108kb/`](individual/int8_v3_a10_108kb/).

---

## 4. Tablas LaTeX (`booktabs`) Listas para Copiar en `Documentacion/TT2/TT2.tex`

### Tabla A — Comparativa Física Consolidada (OE1 vs. OE2 FP32 vs. QNN INT8 v3 0-LSB)
```latex
\begin{table}[htbp]
\centering
\caption{Evaluación experimental en el manipulador físico Franka Emika Panda a $1\text{ kHz}$ sobre la trayectoria inédita de prueba (\texttt{seed=999}, $168.59\text{ s}$ activos por controlador): controlador analítico tradicional (OE1), redes neuronales \texttt{FP32} (OE2) y redes cuantizadas \texttt{INT8 v3} (\textit{Integer-Only}, verificación RTL $0\text{ LSB}$).}
\label{tab:benchmark_fisico_maestro_tt2}
\small
\begin{tabular}{@{}lccccccc@{}}
\toprule
\textbf{Controlador} & \textbf{BRAM} & \multicolumn{2}{c}{\textbf{RMSE Articular [mrad]}} & \multicolumn{2}{c}{\textbf{RMSE EE 3D [mm]}} & \textbf{P95 EE} & \textbf{RTL @ 100 MHz} \\
\cmidrule(lr){3-4} \cmidrule(lr){5-6}
 & \textbf{INT8 [KB]} & \textbf{FP32} & \textbf{INT8 v3} & \textbf{FP32} & \textbf{INT8 v3} & \textbf{INT8 [mm]} & \textbf{[$\mu\text{s}$ / ciclos]} \\
\midrule
Tradicional (OE1) & --- & 12.41 & --- & 7.13 & --- & 11.22\textsuperscript{*} & --- \\
\midrule
A1 ($32\to32$) & 2.61 & 12.68 & 13.16 & 7.22 & 7.48 & 11.94 & 3.20 (320) \\
A2 ($64\to32$) & 4.83 & 13.60 & \textbf{12.99} & 7.55 & 7.43 & 11.74 & 5.44 (544) \\
A3 ($128$) & 5.79 & 13.40 & \textbf{13.10} & 7.35 & 7.40 & 11.82 & 7.13 (713) \\
A4 ($256$) & 11.54 & 13.63 & \textbf{12.94} & 7.26 & 7.30 & \textbf{11.46} & 14.09 (1,409) \\
A9 ($128\to128$ skip) & 22.30 & 13.82 & \textbf{12.96} & 7.43 & \textbf{7.26} & 11.58 & 19.94 (1,994) \\
A10 ($256\to256\to128$) & 108.18 & 13.95 & \textbf{13.28} & 7.15 & 7.54 & 12.13 & 82.67 (8,267) \\
\bottomrule
\multicolumn{8}{l}{\footnotesize \textsuperscript{*}Valor P95 correspondiente al controlador tradicional (OE1). Todas las corridas \texttt{INT8 v3} registraron \texttt{Watchdog=0} y $0\%$ de saturación.}
\end{tabular}
\end{table}
```

### Tabla B — Eficiencia Computacional, Memoria, FLOPs y Energía Real (Intel RAPL)
```latex
\begin{table}[htbp]
\centering
\caption{Reducción de memoria, operaciones en punto flotante (FLOPs) y consumo energético dinámico por inferencia (Intel RAPL, $500{,}000$ inferencias/modelo en la PC del laboratorio) entre \texttt{FP32} e \texttt{INT8} (\textit{Integer-Only}, $0\text{ LSB}$).}
\label{tab:eficiencia_flops_rapl_tt2}
\small
\begin{tabular}{@{}lccccccc@{}}
\toprule
\textbf{Arq.} & \textbf{Tam. FP32 / INT8} & \textbf{$\Delta$ Mem.} & \textbf{FLOPs FP32} & \textbf{INT-OPs} & \textbf{$\Delta$ FLOPs\textsuperscript{*}} & \textbf{RAPL FP32 / INT8} & \textbf{$\Delta$ Energía} \\
 & \textbf{[KB]} & \textbf{[\%]} & \textbf{[op/inf]} & \textbf{[op/inf]} & \textbf{[\%]} & \textbf{[$\mu\text{J}$/inf]} & \textbf{[\%]} \\
\midrule
A1  & 9.80 / 2.61   & $-73.34$ & 4,870   & 4,949   & $-97.70$ & 26.18 / 14.52   & $-44.52$ \\
A2  & 18.30 / 4.83  & $-73.60$ & 9,190   & 9,333   & $-98.78$ & 52.45 / 23.57   & $-55.06$ \\
A3  & 21.80 / 5.79  & $-73.43$ & 10,950  & 11,157  & $-98.98$ & 61.34 / 30.22   & $-50.74$ \\
A4  & 43.30 / 11.54 & $-73.34$ & 21,830  & 22,293  & $-99.49$ & 130.19 / 61.01  & $-53.14$ \\
A9  & 86.30 / 22.30 & $-74.16$ & 43,974  & 44,821  & $-99.75$ & 306.96 / 94.84  & $-69.10$ \\
A10 & 425.30 / 108.18 & $-74.56$ & 217,030 & 218,261 & $-99.95$ & 1,841.31 / 387.75 & $-78.94$ \\
\bottomrule
\multicolumn{8}{l}{\footnotesize \textsuperscript{*}Reducción total incluyendo los $112\text{ FLOPs}$ de frontera (cuantización de $35$ entradas y descuantización de $7$ pares); en el núcleo neuronal la reducción es de $100.00\%$.}
\end{tabular}
\end{table}
```

### Tabla C — RMSE Articular por Junta (`J1–J7`) en el Manipulador Físico (`--seed 999`)
```latex
\begin{table}[htbp]
\centering
\caption{Error cuadrático medio (RMSE) por articulación en milirradianes sobre la trayectoria física de prueba (\texttt{seed=999}, $1\text{ kHz}$).}
\label{tab:rmse_por_junta_tt2}
\small
\begin{tabular}{@{}lcccccccc@{}}
\toprule
\textbf{Controlador} & \textbf{J1} & \textbf{J2} & \textbf{J3} & \textbf{J4} & \textbf{J5} & \textbf{J6} & \textbf{J7} & \textbf{Global} \\
\midrule
Tradicional (OE1) & 6.51 & 6.11 & 5.95 & 8.67 & 14.62 & 10.82 & 23.62 & \textbf{12.41} \\
\midrule
INT8 v3 A1 (2.6 KB) & 7.21 & 6.50 & 6.58 & 8.45 & 14.97 & 12.59 & 24.93 & 13.16 \\
INT8 v3 A2 (4.8 KB) & 7.13 & 6.58 & 6.15 & 8.72 & 14.83 & 11.86 & \textbf{24.75} & 12.99 \\
INT8 v3 A3 (5.8 KB) & 6.85 & 6.39 & 6.21 & 8.79 & 14.96 & 11.77 & 25.19 & 13.10 \\
INT8 v3 A4 (11.5 KB) & 6.85 & 6.59 & 6.11 & 8.63 & \textbf{14.66} & 11.30 & 25.04 & \textbf{12.94} \\
INT8 v3 A9 (22.3 KB) & 6.72 & \textbf{6.36} & 5.92 & 8.85 & 14.92 & \textbf{11.06} & 25.15 & 12.96 \\
INT8 v3 A10 (108 KB) & 6.78 & 6.61 & \textbf{5.80} & 9.09 & 15.04 & 11.11 & 26.04 & 13.28 \\
\bottomrule
\end{tabular}
\end{table}
```

---

## 5. Índice de Figuras Generadas en `lab_benchmarks_s999_int8_v3/`

* **Figuras Maestras Consolidadas (ideales para `TT2.tex`):**
  1. [`comparativa_maestra_oe1_fp32_int8v3.png`](comparativa_maestra_oe1_fp32_int8v3.png) — 4 paneles: RMSE Articular, EE 3D, Muñeca `J7` y Frontera de Pareto Física (`BRAM vs. RMSE & Latencia RTL`).
  2. [`comparativa_juntas_y_determinismo_v3.png`](comparativa_juntas_y_determinismo_v3.png) — 3 paneles: Perfil `J1–J7`, Ahorro RAPL & FLOPs, y Latencia CPU vs. RTL determinista (`0 jitter`).
* **Figuras Superpuestas de las 6 Redes `INT8 v3`:**
  3. [`benchmark_comparison.png`](benchmark_comparison.png)
  4. [`overlay_tracking_error_7joints.png`](overlay_tracking_error_7joints.png)
  5. [`overlay_q_vs_qd_7joints.png`](overlay_q_vs_qd_7joints.png)
  6. [`overlay_ee_error_and_distribution.png`](overlay_ee_error_and_distribution.png)
  7. [`overlay_cartesian_pos_3d.png`](overlay_cartesian_pos_3d.png)
  8. [`overlay_torques_7joints.png`](overlay_torques_7joints.png)
* **Carpetas Individuales (5 figuras en escala propia + `metrics.json` c/u):**
  * [`individual/int8_v3_a1_2_6kb/`](individual/int8_v3_a1_2_6kb/), [`individual/int8_v3_a2_4_8kb/`](individual/int8_v3_a2_4_8kb/), [`individual/int8_v3_a3_5_8kb/`](individual/int8_v3_a3_5_8kb/), [`individual/int8_v3_a4_11_5kb/`](individual/int8_v3_a4_11_5kb/), [`individual/int8_v3_a9_22_3kb/`](individual/int8_v3_a9_22_3kb/), [`individual/int8_v3_a10_108kb/`](individual/int8_v3_a10_108kb/).
* **Respaldos JSON/CSV ligeros (versionables en Git):**
  * [`lab_stats/`](lab_stats/) (`.stats.json` de cliente + servidor de todas las corridas limpias v3 + `nn_server_runs.csv`).
  * [`benchmark_summary.csv`](benchmark_summary.csv), [`benchmark_summary.md`](benchmark_summary.md) y [`master_comparison_oe1_oe2_int8v3.csv`](master_comparison_oe1_oe2_int8v3.csv).
