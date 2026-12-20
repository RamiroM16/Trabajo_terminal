# Explicación Gráfica Completa del Pipeline TT2: Scripts, Arquitectura RTL y Anatomía de Archivos `.mem`

**Proyecto:** Control de posición de robot manipulador usando redes neuronales cuantizadas (TT2 — UPIITA, IPN)  
**Plataforma objetivo:** Franka Emika Panda (7 GDL, `libfranka 0.9.0-1` a 1 kHz) + **Terasic DE25-Nano** (Altera Agilex 5 SoC `A5EB013BB23BE4SR1`)  
**Objetivo de este documento:** Brindar una explicación amplia, visual y didáctica de todo el flujo de software y hardware —desde la simulación en MuJoCo y el entrenamiento QAT hasta la estructura byte a byte de los archivos `.mem`, la máquina de estados en SystemVerilog y la verificación bit-exact `0 LSB`— lista para consulta directa, redacción de `Documentacion/TT2/TT2.tex` y defensa ante jurado.

---

## 0. Catálogo Maestro de las 7 Figuras Técnicas en `docs_figures/`

Todas las figuras se generan de manera 100 % reproducible a partir de datos reales del repositorio (200 DPI) mediante:
- `franka_fpga_ws/docs_figures/generate_tt2_architecture_figures.py` (Figuras 1–3)
- `franka_fpga_ws/docs_figures/generate_tt2_rtl_and_flow_figures.py` (Figuras 4–7)

| # | Archivo PNG | Qué explica en concreto | Uso recomendado en `TT2.tex` |
| :-: | :--- | :--- | :--- |
| **1** | `arquitectura_exportacion_python_fpga_tt2.png` | Cómo se separan las responsabilidades entre entrenamiento (`PyTorch`), cuantización de entrada (`C++` en PC) e inferencia entera (`SystemVerilog` en FPGA) | Capítulo de Diseño del Sistema / Pipeline QAT $\to$ FPGA |
| **2** | `estructura_entera_capa_fpga_tt2.png` | Aritmética entera exacta de una capa (`int8/uint8 × int8 -> int32 -> (acc·M0 + half)>>>n -> uint8/int16`) sin punto flotante | Capítulo de Marco Teórico / Implementación de Cuantización |
| **3** | `matriz_arquitecturas_y_bram_tt2.png` | Embudo de Pareto de las 10 arquitecturas (`A1–A10`): parámetros, ocupación BRAM y selección del Top 5 (`A1, A2, A3, A9, A10`) | Capítulo de Diseño de Redes y Selección de Candidatas |
| **4** | `flujo_llamadas_scripts_tt2.png` | Mapa completo de llamadas entre scripts (`sim/`, `ml_qat/`, `fpga/`, `cpp_libfranka/`), entradas, salidas y lazo de reentrenamiento con datos reales | Capítulo de Arquitectura de Software y Metodología |
| **5** | `arquitectura_rtl_completa_de25_tt2.png` | Jerarquía RTL completa en la DE25-Nano: mapa de registros Avalon-MM, cascada `panda_mlp_core.sv` (con atajo `A9`) y FSM de 5 estados de `mlp_layer_mac.sv` | Capítulo de Diseño Hardware en FPGA (SystemVerilog) |
| **6** | `estructura_interna_archivos_mem_tt2.png` | Anatomía interna con datos **reales** de `A2`: matriz `64×35` $\to$ palabras de 128 bits (`P=16`), *padding* `35→48`, complemento a dos, `fc1_b.mem`, `arch_params.svh` y `test_vectors_*.mem` | Capítulo de Implementación RTL / Mapeo a BRAM M20K |
| **7** | `verificacion_rtl_latencia_y_0lsb_tt2.png` | Resultados reales de Verilator 5.055 (`0 LSB` en 42,000 salidas): latencia exacta en microsegundos @ 100/200 MHz y presupuesto temporal del ciclo de 1 kHz (1,000 µs) | Capítulo de Pruebas, Verificación RTL y Resultados |

---

## 1. Cómo se Llaman los Scripts entre Sí y Cómo Fluyen los Datos

![Mapa Completo de Llamadas entre Scripts](flujo_llamadas_scripts_tt2.png)

El espacio de trabajo `franka_fpga_ws/` se organiza en **4 etapas desacopladas** que se comunican únicamente mediante archivos versionados (`.npz`, `.pkl`, `.mem`, `.svh`, `.txt`, `.csv`). Ningún script depende de rutas ocultas ni de estados globales en memoria; cada etapa se puede auditar y repetir por separado:

### Etapa A — Simulación física a 1 kHz y generación de dataset (`sim/`)
1. **Librerías base (importadas, no se ejecutan solas):**
   - `sim/models/panda_torque_scene.xml`: modelo dinámico oficial del Franka Emika Panda (7 GDL) en MuJoCo 4.1.0, configurado con actuadores de torque puro (`±87 Nm` en J1–J4, `±12 Nm` en J5–J7) e integrador RK4 a paso fijo `dt = 1 ms`.
   - `sim/panda_config.py`: concentra en un solo sitio límites articulares, velocidades, ganancias del controlador maestro `Kp`/`Kd` y la zona geométrica segura (mesa $z_{\min} \ge 0.16\text{ m}$ y pedestal $r_{\min} \ge 0.18\text{ m}$).
   - `sim/trajectory_generator.py`: genera campañas 100 % continuas sin saltos de posición/velocidad combinando **60 % polinomios de 7.º orden** y **40 % series de Fourier suavizadas con ventanas de Tukey** en múltiples centros aleatorios, unidos por segmentos `transition` suaves y validados en 20 puntos intermedios contra colisiones. También incluye `validate_and_plan_homing()` para recibir cualquier postura inicial real del robot.
2. **Motor de lazo cerrado (`sim/panda_simulator.py`):**
   - Recibe una lista de segmentos y una función `controller_fn(q, dq, q_d, dq_d, ddq_d)`.
   - En cada paso de `1 ms`, extrae de MuJoCo $M(q)$, $C(q,\dot{q})\dot{q}$ y $g(q)$; calcula $\tau_{\text{maestro}} = M(q)\ddot{q}_d + C(q,\dot{q})\dot{q} + K_p e + K_d \dot{e}$ (**sin gravedad**, replicando exactamente el comportamiento del firmware interno del Franka real); aplica $\tau_{\text{safe}} + g(q)$ a MuJoCo y graba en el dataset únicamente $\tau_{\text{maestro}}$.
3. **Scripts ejecutables de `sim/`:**
   - `generate_dataset.py`: invoca a `trajectory_generator.py` y `panda_simulator.py` para producir `data/panda_sim_30min_v2.npz` (tensor de entrada `X[N, 35]` y etiquetas `Y[N, 7]`, ya partidos 70/15/15 por trayectoria completa sin fuga de datos) y `data/panda_sim_30min_v2_test_segments.pkl` (las 16 trayectorias de prueba intactas para evaluar en lazo cerrado).
   - `validate_sim_and_plan.py`, `visualize_sim.py`, `compare_visual.py` y `check_input_quant_error.py`: scripts de auditoría visual, comparación en 3D con "fantasma" de referencia y medición del SQNR (`40.9–50.2 dB`) del escalador de entrada.

### Etapa B — Entrenamiento QAT Integer-Only y Embudo de Pareto (`ml_qat/`)
1. **`data_utils.py`**: carga el `.npz`, extrae subconjuntos crecientes (`2..21 min`) para la curva de suficiencia de datos y ajusta un **único `InputQuantizer`** usando **solo `X_train`** (`mu[35]`, `r[35] = P99.9(|X_train - mu|)`, `k[35] = 127 / r`). Ese único escalador sirve para las 10 redes (`A1–A10`).
2. **`architectures.py` + `quant_ops.py`**: definen la familia `A1–A10` (`QATControllerNet`) con capas lineales cuantizadas a `int8` simétrico (`QATLinear`) y activaciones post-ReLU a `uint8` asimétrico `[0, 255]` (`Uint8ReLUQuant`). Entrenan en dos fases:
   - **Fase 1 (60 épocas en FP32):** aprende la dinámica limpia y luego calibra escalas de activación en el percentil `P99.95`.
   - **Fase 2 (40 épocas con QAT):** inserta *fake quantization* con estimador STE (*Straight-Through Estimator*) para adaptar pesos y sesgos al error de redondeo. Al finalizar, `export_integer_only()` congela todos los pesos a `int8`, los sesgos a `int32` y calcula las constantes enteras `(M0, shift)` en punto fijo de 16 bits, empaquetando un `IntegerOnlyModel` que corre únicamente con multiplicaciones y desplazamientos de bits `((acc * M0 + half) >>> n)`.
3. **`train_pareto_and_sufficiency.py` (script maestro en GPU RTX 4070 Ti):**
   - Ejecuta primero el estudio de suficiencia (6 puntos de duración) y luego el embudo completo `A1–A10`.
   - Para cada red mide: (i) RMSE offline en `Nm` (FP32 vs. QAT vs. Integer-Only) sobre el 15 % de Test nunca visto, y (ii) **llama de vuelta a `sim/panda_simulator.py`** (flecha ámbar *"evalúa en lazo cerrado"*) para controlar al robot simulado sobre las 16 trayectorias de `*_test_segments.pkl` y medir el RMSE real de posición articular (`mrad`) y colisiones (`0`).
   - Guarda en `ml_qat/results_v2/artifacts/` tres artefactos clave: `A*_qat.pt` (checkpoint PyTorch), `A*_integer_only.npz` (modelo entero puro) e `input_quantizer.npz`.

### Etapa C — Exportación a SystemVerilog y Verificación Bit-Exact (`fpga/`)
1. **`fpga/export_to_fpga.py`**: lee `A*_integer_only.npz`, `input_quantizer.npz` y el split de Test del dataset; produce la carpeta `fpga/generated/<ARCH>/` con los archivos `.mem` de pesos y sesgos, la cabecera parametrizada `arch_params.svh`, el archivo `input_scaler.txt` (para el programa C++ del laboratorio) y 1,000 vectores dorados (`test_vectors_in.mem` y `test_vectors_gold.mem`).
2. **RTL SystemVerilog (`fpga/rtl/`)**: tres archivos parametrizables (`mlp_layer_mac.sv`, `panda_mlp_core.sv`, `panda_mlp_avalon_mm.sv`) que leen `arch_params.svh` y cargan los `.mem` mediante `$readmemh`.
3. **`fpga/run_all_rtl_verification.py`**: automatiza todo para las 6 arquitecturas (`A1, A2, A3, A8, A9, A10`): invoca `export_to_fpga.py`, compila el RTL + `tb_panda_mlp.sv` en **Verilator 5.055**, ejecuta las 1,000 inferencias por arquitectura exigiendo `MaxErr == 0 LSB`, verifica la sintetizabilidad en **Yosys + Slang** (`0 warnings`, `0 latches`) y consolida `fpga/generated/rtl_verification_report.csv`.

### Etapa D — Operación Física en Laboratorio (`cpp_libfranka/` + DE25-Nano)
1. **Recolección de datos reales (`./panda_controller` en modo `CLASSIC_COLLECT`):** ejecuta las trayectorias seguras a 1 kHz con `libfranka 0.9.0-1` en el robot real y graba `panda_real_18min.csv`.
2. **Re-entrada automática al entrenamiento (`ml_qat/csv_to_dataset_npz.py`):** filtra `homing` y `transition`, divide 70/15/15 por `trajectory_id` y genera `panda_real_18min.npz`, que **re-entra directamente a `data_utils.py` en la Etapa B** (flecha verde del canal izquierdo). El resto del pipeline (QAT $\to$ Export $\to$ Verilator $\to$ Quartus) se ejecuta **sin cambiar una sola línea de código**.
3. **Inferencia en tiempo real (`SHADOW` y `FPGA_CONTROL`):** `./panda_controller` lee `input_scaler.txt`, cuantiza el vector de 35 variables en el PC en $O(35)$ (~1 µs), envía un paquete Ethernet UDP de **38 bytes** (`0xAA 0x55 + 35 int8 + CRC-8`) al puente `fpga/hps_bridge/fpga_udp_bridge.c` en el ARM Linux de la DE25-Nano, que escribe en `panda_mlp_avalon_mm` vía `/dev/mem`, dispara el acelerador hardware y devuelve **17 bytes** (`0xAA 0x55 + 7 int16 + CRC-8`) al PC para aplicar el torque protegido por *watchdog*, *crossfade* de 3 s y `franka::limitRate(1000 Nm/s)`.

---

## 2. Separación de Responsabilidades y Aritmética Entera Exacta (Figuras 1–3)

Antes de entrar al detalle del silicio, las Figuras 1, 2 y 3 resumen **por qué** el acelerador FPGA no tiene ni una sola unidad de punto flotante y **por qué** se eligió el Top 5 del embudo de Pareto:

| Figura 1: Frontera Python $\to$ PC C++ $\to$ FPGA | Figura 2: Aritmética entera de una capa |
| :---: | :---: |
| ![Exportación Python a FPGA](arquitectura_exportacion_python_fpga_tt2.png) | ![Aritmética entera de una capa](estructura_entera_capa_fpga_tt2.png) |

- **Por qué el escalador de entrada (`input_scaler.txt`) vive en el PC C++ y no en la FPGA:** cuantizar 35 entradas cuesta solo 35 multiplicaciones escalares ($< 1\text{ µs}$ en la CPU del PC) y permite reducir el paquete de red de `140 bytes` (`35 × float32`) a **`35 bytes` (`35 × int8`)**, eliminando por completo la lógica de punto flotante dentro de la FPGA.
- **Cómo se evita la división en hardware (`M0` y `shift`):** el factor de reescalado real de cada capa es un número flotante pequeño $S_{\text{eff}} = \frac{S_{\text{in}} \cdot S_w}{S_{\text{out}}} \in (0, 1)$. En Python, al terminar el entrenamiento, se aproxima de forma exacta como una fracción diádica:
  $$S_{\text{eff}} \approx \frac{M_0}{2^n}, \qquad M_0 \in [2^{14}, 2^{15}-1] \text{ (entero sin signo de 15–16 bits)}$$
  Así, en SystemVerilog cada neurona calcula únicamente una multiplicación entera por `M0` y un desplazamiento aritmético de bits a la derecha (`>>> n`) con redondeo al entero más cercano (`+ (1 << (n-1))`).

![Matriz de las 10 arquitecturas y BRAM](matriz_arquitecturas_y_bram_tt2.png)

De las 10 arquitecturas entrenadas (`A1–A10`, desde `2.61 KB` hasta `108.18 KB` de BRAM), todas caben holgadamente dentro de los ~11.7 Mb (~1,460 KB) de BRAM M20K del Agilex 5 de la DE25-Nano, y el embudo seleccionó el **Top 5 de Pareto** para implementación y comparación física: **`A1` (ultra-compacta), `A2` (mejor balance eficiencia/error), `A3` (2 capas planas), `A9` (ResMLP con atajo residual entero) y `A10` (máxima capacidad de referencia)**.

---

## 3. Arquitectura RTL Completa en SystemVerilog (Terasic DE25-Nano)

![Arquitectura RTL Completa del Acelerador Neuronal](arquitectura_rtl_completa_de25_tt2.png)

El diseño hardware en `franka_fpga_ws/fpga/rtl/` es **100 % parametrizable** y está dividido en tres niveles jerárquicos limpios:

### Nivel 1: Interfaz HPS $\leftrightarrow$ FPGA (`panda_mlp_avalon_mm.sv`)
Actúa como periférico esclavo en el **Lightweight HPS-to-FPGA Bridge (32 bits)** del SoC Agilex 5. El programa Linux `fpga_udp_bridge.c` en el ARM accede al acelerador como si fueran simples variables en memoria (`mmap` de `/dev/mem`), mediante solo **5 grupos de registros de 32 bits**:

| Dirección (palabra) | Acceso | Registro | Qué contiene |
| :---: | :---: | :--- | :--- |
| `0x00` | `RW` | `CTRL / STATUS` | Al escribir bit `0 = 1` dispara un pulso `start` de 1 ciclo; al leer, bit `0 = busy` y bit `1 = done` (latched hasta el siguiente `start`). |
| `0x01` | `R` | `CYCLE_COUNT` | Contador interno de 32 bits que se limpia en `start` y se incrementa cada ciclo mientras `busy = 1`. Permite medir la latencia **real en silicio** (p. ej., `A2 = 544` ciclos exactos). |
| `0x02 .. 0x0A` | `RW` | `IN_VEC_PACKED` | 9 palabras de 32 bits (`36 bytes`) donde el ARM empaqueta los `35 bytes int8` de entrada (4 bytes por palabra, *little-endian*: `word 0` lleva `in[3..0]`, ..., `word 8` lleva `in[34..32]`). |
| `0x10 .. 0x12` | `R` | `OUT_TAU[0..5]` | 3 palabras de 32 bits con 2 torques `int16` por palabra: `{tau[1], tau[0]}`, `{tau[3], tau[2]}`, `{tau[5], tau[4]}`. |
| `0x13` | `R` | `OUT_TAU[6]` | Palabra final con el 7.º torque `{16'd0, tau[6]}` en formato `int16` con resolución exacta de `1 LSB = 1/256 Nm`. |

### Nivel 2: Cascada Parametrizable (`panda_mlp_core.sv`)
- Lee `arch_params.svh` en tiempo de compilación/síntesis y, mediante bloques `generate if (NUM_LAYERS >= k)`, instancia **únicamente las capas necesarias** (2 capas para `A3`; 3 capas para `A1, A2, A9`; 4 capas para `A10`; 5 capas para `A8`).
- **Encadenamiento secuencial sin contención:** las capas se disparan en cascada (`done` de capa $k$ conectado directamente a `start` de capa $k+1$). Cada capa almacena su vector de salida en un banco de registros propio (`l1_u8`, `l2_u8`, ...), eliminando arbitraje de buses y garantizando una latencia 100 % determinista ciclo a ciclo.
- **Atajo residual entero para `A9` (`HAS_SKIP = 1`):** cuando se compila `A9`, la salida de la Capa 1 (`l1_u8`, 128 activaciones `uint8`) se cablea directamente al puerto `skip_vec` de la Capa 2 (`u_layer2`), que realiza en el estado `ST_RESCALE` la suma entera alineada:
  $$y_{\text{res}}[j] = \operatorname{clip}\!\left(y_{\text{main}}[j] + \left\lfloor \frac{h_1[j]\cdot M_{0,\text{skip}} + 2^{n_s-1}}{2^{n_s}} \right\rfloor,\ 0,\ 255\right)$$
  En las arquitecturas sin atajo (`A1–A8`, `A10`), `HAS_SKIP = 0` hace que el sintetizador elimine por completo esa lógica (`0` ALMs y `0` DSPs de costo).

### Nivel 3: Máquina de Estados Finita (FSM) de `mlp_layer_mac.sv`
Cada capa ejecuta una FSM determinista de **5 estados** que recorre neurona por neurona (`j_idx = 0 .. OUT_DIM - 1`) y bloque de $P=16$ entradas por bloque (`c_idx = 0 .. N_CHUNKS - 1`):

1. **`ST_IDLE (0)`:** espera el pulso `start`. En el mismo ciclo en que llega `start`, reinicia `j_idx = 0, c_idx = 0` y solicita a las memorias BRAM síncronas `w_rom[0]` y `b_rom[0]` (latencia registrada de 1 ciclo).
2. **`ST_LOAD (1)` (1 ciclo por neurona):** carga el sesgo entero exacto en el acumulador (`acc_reg <= b_reg`) y adelanta la dirección de lectura `w_rom` al siguiente bloque (`chunk 1`) si `N_CHUNKS > 1` (*prefetch* ocultando la latencia de la BRAM).
3. **`ST_MAC (2)` (`N_CHUNKS` ciclos por neurona):** en **1 solo ciclo de reloj**, 16 multiplicadores en paralelo (`P = 16` bloques DSP) calculan el producto punto parcial de 16 pesos (`int8`) por 16 entradas extendidas a 9 bits con signo (`{x[7], x}` si `IS_FIRST=1` para `int8`, o `{1'b0, x}` si `IS_FIRST=0` para `uint8`):
   $$\text{mac\_chunk\_sum} = \sum_{p=0}^{15} w_{\text{lane}}[p]\,(\text{int8}) \times x_{\text{ext}}[p]\,(\text{int9}) \quad \Longrightarrow \quad \text{acc\_reg} \mathrel{+}= \text{mac\_chunk\_sum}$$
   Mientras suma el chunk actual `c_idx`, la BRAM ya está entregando `w_rom` para `c_idx + 1`, logrando **throughput de 16 MACs por ciclo sin burbujas**.
4. **`ST_RESCALE (3)` (1 ciclo por neurona):**
   - Si es **capa oculta (`IS_OUTPUT = 0`)**: aplica ReLU (`acc < 0 ? 0 : acc`), multiplica por `M0`, suma `half = 1 << (SHIFT-1)`, desplaza `>>> SHIFT`, suma el atajo residual si `HAS_SKIP = 1` y satura a `[0, 255]` (`uint8`).
   - Si es **capa de salida (`IS_OUTPUT = 1`)**: omite ReLU, realiza `((acc * M0) + half) >>> SHIFT` con aritmética con signo de 64 bits (idéntica a `>>` sobre `int64` de Python) y satura a `[-32768, +32767]` (`int16`).
   - Escribe el resultado en `out_u8[j_idx]` (o `out_i16[j_idx]`). Si quedan neuronas (`j_idx < OUT_DIM - 1`), incrementa `j_idx++`, solicita `w_rom[j_next * N_CHUNKS]` y `b_rom[j_next]` y regresa a `ST_LOAD`.
5. **`ST_DONE (4)` (1 ciclo por capa):** emite el pulso `done = 1` para disparar la capa siguiente (o señalizar fin global al registro `STATUS` de Avalon-MM) y vuelve a `ST_IDLE`.

#### Fórmula exacta de ciclos de reloj por capa (verificada 100 % en Verilator)
$$\text{Ciclos}_{\text{capa}} = 1_{\text{start}} + \text{OUT\_DIM} \times \bigl(1_{\text{LOAD}} + \lceil \text{IN\_DIM} / P \rceil_{\text{MAC}} + 1_{\text{RESCALE}}\bigr) + 1_{\text{DONE}}$$

**Comprobación real para `A2` (`35 -> 64 -> 32 -> 7`, con $P = 16$):**
- Capa 1 (`35 -> 64`, `N_CHUNKS = ceil(35/16) = 3`): $1 + 64 \times (1 + 3 + 1) + 1 = \mathbf{322}$ ciclos.
- Capa 2 (`64 -> 32`, `N_CHUNKS = ceil(64/16) = 4`): $1 + 32 \times (1 + 4 + 1) + 1 = \mathbf{194}$ ciclos.
- Capa 3 (`32 -> 7`, `N_CHUNKS = ceil(32/16) = 2`): $1 + 7 \times (1 + 2 + 1) + 1 = \mathbf{30}$ ciclos.
- Descontando 2 ciclos de solapamiento de pulso `done -> start` entre las 3 capas: $322 + 194 + 30 - 2 = \mathbf{544\text{ ciclos exactos}}$ (lo que equivale a **$5.44\text{ µs}$ @ 100 MHz** o **$2.72\text{ µs}$ @ 200 MHz**), coincidiendo al ciclo exacto con el registro `CYCLE_COUNT` leído en Verilator.

---

## 4. Anatomía Interna y Generación de los Archivos `.mem` (Ejemplo Real de `A2`)

![Estructura Interna de los Archivos .mem](estructura_interna_archivos_mem_tt2.png)

Una de las preguntas técnicas más frecuentes ante jurado es: ***"¿Cómo pasa exactamente una matriz de pesos de PyTorch a la memoria física BRAM de la FPGA?"***. La Figura 6 lo desglosa con **datos reales** tomados de `franka_fpga_ws/fpga/generated/A2/`:

### 4.1. Pesos en `fc1_w.mem`: de matriz `64 × 35` a palabras anchas de 128 bits
En `A2_integer_only.npz`, los pesos de la Capa 1 forman una matriz 2D `W_int8` de dimensión `(64, 35)` (64 neuronas de salida $\times$ 35 entradas, cada elemento un `int8` en `[-127, +127]`).

Si guardáramos 1 peso por línea en la memoria, necesitaríamos 35 lecturas por neurona y no podríamos alimentar a los 16 multiplicadores DSP al mismo tiempo. Por eso, `export_to_fpga.py` ejecuta la función `pack_weights_wide_hex(W_int8, P=16)` siguiendo 3 reglas exactas:

1. **División en *chunks* de $P=16$ y relleno (*padding*) `35 -> 48`:**
   - Como `35` no es múltiplo de `16`, cada fila de neurona se divide en `N_CHUNKS = ceil(35 / 16) = 3` palabras anchas:
     - `chunk 0`: pesos `w[j, 0..15]` (16 pesos reales).
     - `chunk 1`: pesos `w[j, 16..31]` (16 pesos reales).
     - `chunk 2`: pesos `w[j, 32..34]` (3 pesos reales) + **13 bytes `0x00` de relleno** (correspondientes a los carriles 3..15 que no tienen entrada; multiplicar por `0` garantiza contribución nula al acumulador sin necesitar muxes extra).
   - Total de líneas en `fc1_w.mem`: $64 \text{ neuronas} \times 3 \text{ chunks} = \mathbf{192\text{ líneas}}$.
   - Dirección lineal en ROM para cualquier neurona `j` y bloque `c`: `rom_addr = j * 3 + c`.
2. **Conversión a hexadecimal en complemento a dos (8 bits):**
   - Cada peso entero `val` se convierte con `val & 0xFF` a 2 dígitos hexadecimales:
     - Ejemplo positivo (`w[0,1] = +55`): `55 & 0xFF = 0x37`.
     - Ejemplo negativo (`w[0,15] = -30`): `(-30) & 0xFF = 226 = 0xE2`.
3. **Empaquetado *little-endian* por carril (`lane 15` a la izquierda, `lane 0` a la derecha):**
   - Cada línea tiene **32 dígitos hexadecimales = 128 bits** (`16 bytes`).
   - En Verilog, el carril `p` (`p = 0..15`) se extrae limpiamente con `w_word_reg[p*8 +: 8]`. Por eso el carril `15` (bits `[127:120]`) aparece en el extremo izquierdo de la línea de texto y el carril `0` (bits `[7:0]`) en el extremo derecho.
   - **Verificación visual directa en `A2/fc1_w.mem`:**
     - `dir 0 (j=0, c=0)`: `E2 00 E3 FD FC E3 0A 08 E7 09 DE F7 2C 27 37 00` $\rightarrow$ `w[0,15]=-30`, ..., `w[0,2]=+39 (0x27)`, `w[0,1]=+55 (0x37)`, `w[0,0]=0 (0x00)`.
     - `dir 2 (j=0, c=2)`: `00 00 00 00 00 00 00 00 00 00 00 00 00 27 0C EE` $\rightarrow$ 13 bytes de *padding* `0x00` a la izquierda, seguidos de `w[0,34]=+39 (0x27)`, `w[0,33]=+12 (0x0C)` y `w[0,32]=-18 (0xEE)`.
     - `dir 3 (j=1, c=0)`: `EE DE FD FB F4 16 0F FE 1B FF F2 00 DD DC 5E FC` $\rightarrow$ comienza la neurona `j=1`.
4. **Carga directa a BRAM M20K sin intervención de CPU:**
   - En `mlp_layer_mac.sv`, la línea:
     ```systemverilog
     (* romstyle = "M20K" *) logic [P*8-1:0] w_rom [0:ROM_DEPTH-1];
     initial $readmemh(W_FILE, w_rom);
     ```
     indica tanto a Verilator (en simulación) como a Intel/Altera Quartus Prime (en síntesis para Agilex 5) que inicialice el contenido binario de los bloques físicos **BRAM M20K** directamente dentro del *bitstream* (`.sof`/`.rbf`). Cuando la tarjeta DE25-Nano enciende, todos los pesos ya están cargados en la FPGA desde el primer nanosegundo.

### 4.2. Los otros 3 archivos que cierran el diseño
- **`fc1_b.mem` (Sesgos `int32`):** 1 línea = 1 sesgo de 32 bits en complemento a dos (8 dígitos hex). En `A2`: `dir 0 = 00000101 (+257)`, `dir 1 = 000003B6 (+950)`, `dir 2 = FFFFFC3B (-965)`, `dir 3 = 000010A0 (+4256)`. Ocupa apenas `64 × 4 = 256 bytes` en BRAM.
- **`arch_params.svh` (Parámetros de compilación):** generado automáticamente por `export_to_fpga.py` con `ARCH_PARALLEL_P`, `NUM_LAYERS`, dimensiones `L*_IN_DIM / OUT_DIM`, factores enteros `L*_M0 / SHIFT`, banderas `L*_IS_OUTPUT / HAS_SKIP` y rutas `` `define L*_W_FILE ``. Gracias a este archivo, **el mismo código RTL sintetiza A1, A2, A3, A8, A9 y A10 sin editar un solo archivo `.sv`**.
- **`test_vectors_in.mem` y `test_vectors_gold.mem` (1,000 vectores dorados):** 3 vectores extremos de borde (todo cero, todo `-127`, todo `+127` para probar saturación y signos) + 997 muestras reales del conjunto de Test. `tb_panda_mlp.sv` inyecta los 35 bytes de `test_vectors_in.mem` por el bus Avalon-MM, dispara la FPGA simulada y compara los 7 torques `int16` devueltos contra `test_vectors_gold.mem`, exigiendo **exactamente `0 LSB` de diferencia**.

---

## 5. Resultados de Verificación RTL (`0 LSB`) y Presupuesto Temporal de 1 kHz

![Verificación RTL Latencia y Presupuesto de 1 kHz](verificacion_rtl_latencia_y_0lsb_tt2.png)

### 5.1. Resultados exactos medidos en Verilator 5.055 + Yosys-Slang

| Arquitectura | Topología | Capas | BRAM pesos+sesgos | Ciclos RTL ($P=16$) | Latencia @ 100 MHz | Latencia @ 200 MHz | Vectores / Salidas probadas | Error máximo RTL vs. Python | Lint / Yosys |
| :--- | :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| **`A1`** *(Top 5)* | `35-32-32-7` | 3 | 2.61 KB | **320** | **3.20 µs** | **1.60 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **`A2`** *(Top 5)* | `35-64-32-7` | 3 | 4.83 KB | **544** | **5.44 µs** | **2.72 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **`A3`** *(Top 5)* | `35-128-7` | 2 | 5.79 KB | **713** | **7.13 µs** | **3.56 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **`A9`** *(Top 5)* | `35-128-128-7` (ResMLP) | 3 | 22.30 KB | **1,994** | **19.94 µs** | **9.97 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **`A8`** *(Stress 5L)* | `35-64-128-128-64-7` | 5 | 36.17 KB | **2,786** | **27.86 µs** | **13.93 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **`A10`** *(Top 5)* | `35-256-256-128-7` | 4 | 108.18 KB | **8,267** | **82.67 µs** | **41.34 µs** | 1,000 / 7,000 | **0 LSB** | 0 warn |
| **Total verificado** | **6 arquitecturas** | **2–5** | **2.6–108.2 KB** | — | **3.2–82.7 µs** | **1.6–41.3 µs** | **6,000 / 42,000** | **0 LSB exacto** | **PASS** |

### 5.2. Presupuesto temporal de lazo cerrado a 1 kHz (`1,000 µs` límite)
En el Panel (b) de la Figura 7 se observa cómo encaja la inferencia RTL dentro del presupuesto estricto de `1,000 µs` que exige `libfranka`:
- **Medido exactamente (Verilator 5.055 @ 100 MHz):** la inferencia en silicio consume entre **`3.20 µs` (`A1`, 0.32 % del ciclo)** y **`82.67 µs` (`A10`, 8.27 % del ciclo)**.
- **Valores de referencia a medir físicamente en laboratorio (Fase 3/4):** el pre/post-procesamiento C++ en el PC (`O(35)` cuantización + watchdog + `limitRate`, estimado en `~25 µs`) y el ida y vuelta Ethernet Gigabit UDP (`~120 µs` de referencia del Pipeline v3.0).
- **Holgura proyectada:** incluso trabajando a una frecuencia conservadora de **100 MHz** en la DE25-Nano, todas las candidatas del Top 5 conservan entre **`772 µs` (77.2 % en `A10`)** y **`852 µs` (85.2 % en `A1`)** de margen libre antes del límite de `1 ms`.

---

## 6. Guía Rápida de Defensa ante Jurado (Preguntas Clave)

1. **¿Por qué diseñaron su propio RTL en SystemVerilog en lugar de usar únicamente `hls4ml`?**
   - Nuestro controlador emplea cuantización entera exacta con escalado diádico `((acc * M0 + half) >>> n)`, activación asimétrica post-ReLU `uint8` y soporte parametrizable de 2 a 5 capas (incluyendo atajo residual `A9`) con verificación `0 LSB` en Verilator y Yosys-Slang sobre **Altera Agilex 5 (Quartus)**, donde `hls4ml` tiene menor soporte maduro frente a AMD/Xilinx Vivado. El RTL propio ocupa solo ~480 líneas auditables, garantiza latencia determinista ciclo a ciclo e infiere directamente BRAM M20K y bloques DSP sin cajas negras.
2. **¿Cómo garantizan que la FPGA calcula exactamente lo mismo que Python?**
   - Mediante verificación bit-exact en Verilator 5.055 sobre **6,000 vectores (42,000 salidas `int16`)** a través de 6 arquitecturas (`A1, A2, A3, A8, A9, A10`), incluyendo vectores de saturación extrema (`0`, `-127`, `+127`), logrando **`MaxErr = 0 LSB`** en todas las salidas.
3. **¿Qué pasa con los 13 bytes de *padding* en `fc1_w.mem` (porque 35 no es múltiplo de 16)?**
   - `export_to_fpga.py` rellena con `0x00` las posiciones `35..47` del tercer bloque de cada neurona y el hardware rellena igualmente con `0` las entradas fuera de rango (`idx >= IN_DIM`). Así, el producto en los 13 carriles sobrantes es `0 × 0 = 0`, preservando el resultado matemático exacto mientras se mantiene un bus de lectura uniforme de 128 bits (`P=16` MACs/ciclo) sin lógica de control irregular.
4. **¿Tendrán que reescribir el código Verilog cuando saquen el dataset real del robot Panda en el laboratorio?**
   - **No.** Al ejecutar `csv_to_dataset_npz.py` $\to$ `train_pareto_and_sufficiency.py` $\to$ `run_all_rtl_verification.py`, solo se regeneran los archivos `.mem`, `arch_params.svh` e `input_scaler.txt`. El código SystemVerilog (`fpga/rtl/*.sv`), el puente ARM (`fpga_udp_bridge.c`) y el controlador C++ (`panda_controller.cpp`) permanecen intactos.
