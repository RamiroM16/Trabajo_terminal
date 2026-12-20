# Guía de Artefactos, Tipos de Archivo y Argumentación para Defensa — TT2

Documento de apoyo para la redacción de `Documentacion/TT2/TT2.tex` y la defensa ante el comité de UPIITA-IPN. Detalla exactamente qué papel cumple cada archivo en el flujo **Python (offline) $\to$ C++ (`libfranka`) + FPGA (`Terasic DE25-Nano`)** y cómo justificar cada decisión técnica.

---

## 1. Mapa Completo de Archivos y su Interacción

| Archivo / Extensión | Generado por | Consumido por | Contenido exacto | Justificación técnica para el jurado |
| :--- | :--- | :--- | :--- | :--- |
| **`panda_real_18min.csv`** | `./panda_controller` (C++ en PC del Lab) | `csv_to_dataset_npz.py` (Python) | Muestras reales a 1 kHz: 35 entradas cinemáticas, 7 pares $\tau_{\text{maestro}}$ sin $g(q)$, `trajectory_id`, `traj_type`, `excited_error`, latencia. | Formato legible, auditable e independiente de ROS; conserva la etiqueta por trayectoria completa para eliminar *data leakage*. |
| **`*.npz` (dataset)** | `csv_to_dataset_npz.py` / `generate_dataset.py` | `train_pareto_and_sufficiency.py` | Tensores `float32` compactos y máscaras disjuntas `Train` (70%), `Val` (15%) y `Test` (15%) por `trajectory_id`, excluyendo `homing`/`transition`. | Carga en $<0.3\text{ s}$ y garantiza evaluación justa sobre trayectorias inéditas. |
| **`A*_qat.pt`** | PyTorch (GPU RTX 4070 Ti) | PyTorch (auditoría / re-entrenamiento) | `state_dict` nativo de PyTorch (pesos `float32` + parámetros `log_scale` aprendidos durante QAT). | Respaldo reproducible del modelo entrenado en software; nunca se despliega en el lazo de 1 kHz. |
| **`A*_integer_only.npz`** | `export_integer_only()` (Python) | `IntegerOnlyModel` (MuJoCo) y `export_to_fpga.py` | **Solo enteros puros:** `W` (`int8`), `b` (`int32`), `(M0, shift_n)` por capa (más `M0_skip, shift_skip` en A9). Sin PyTorch ni `float`. | Evita ONNX (que introduce operadores flotantes/dinámicos innecesarios para RTL) y fija una verdad numérica única *bit-exact* para FPGA. |
| **`input_quantizer.npz`** | `InputQuantizer.fit(X_train)` | Simulación MuJoCo y exportador a `input_scaler.txt` | Vectores `mu[35]`, `r[35] = P99.9(|x-mu|)` y `k[35] = 127/r` ajustados **solo sobre `Train`**. | Un **único** escalador es válido para las 10 redes (`A1–A10`); obtiene SQNR de 40.9–50.2 dB sin recalcular escalas en inferencia. |
| **`input_scaler.txt`** | `export_to_fpga.py` | `./panda_controller` (C++17 en PC del Lab) | Archivo plano con **70 flotantes** (`35 mu + 35 k`). | Se lee una sola vez al arrancar C++. Permite cambiar de *bitstream* en la FPGA sin recompilar C++ ni cambiar el escalador. |
| **`fc*_w.mem` / `fc*_b.mem`** | `export_to_fpga.py` | Quartus Prime Pro (`$readmemh`) | Pesos `int8` (2 dígitos hex, complemento a 2) y sesgos `int32` (8 dígitos hex). | Inicializa directamente la memoria interna **BRAM M20K** de la Agilex 5 (cero DDR externa, latencia determinista). |
| **`arch_params.svh`** | `export_to_fpga.py` | Motor parametrizable SystemVerilog (`*.sv`) | `localparam` con dimensiones (`35 -> H1 -> ... -> 7`), `HAS_SKIP`, y constantes `(M0, SHIFT)` por capa. | Permite sintetizar cualquiera del Top 5 (`A1, A2, A3, A9, A10`) con el **mismo código RTL**, cambiando únicamente los parámetros y `.mem`. |
| **`test_vectors.mem`** | `export_to_fpga.py` | Testbench RTL (`tb_mlp_engine.sv`) | 1,000 entradas `int8` reales de `Test` y sus 1,000 salidas exactas `int16` calculadas por Python. | Verificación automática *bit-exact* (**0 LSB de error**) en simulación RTL antes de generar el *bitstream* en Quartus. |

---

## 2. Figuras Generadas para `TT2.tex` y Presentación de Defensa

1. **[`arquitectura_exportacion_python_fpga_tt2.png`](arquitectura_exportacion_python_fpga_tt2.png):** Muestra el desacoplamiento completo en 3 zonas (*Entrenamiento Offline en Python* $\to$ *Artefactos Exportados* $\to$ *Ejecución en Tiempo Real a 1 kHz en C++ + DE25-Nano*). Ideal para explicar al jurado por qué Python no interviene en tiempo real y cómo interactúa cada archivo.
2. **[`estructura_entera_capa_fpga_tt2.png`](estructura_entera_capa_fpga_tt2.png):** Detalla el datapath bit-a-bit de una capa *Integer-Only* (matriz `W` en BRAM, sesgos `int32`, acumulador `int32` libre de *overflow*, re-escalado entero `(acc * M0 + 2^(n-1)) >>> n` a `uint8` post-ReLU, bloque residual entero de `A9` y salida simétrica `int16` con $S_{\text{out}} = 2^{-8}\text{ Nm/LSB}$) junto con el formato byte a byte de las tramas UDP de **38 B** y **17 B** con CRC-8.
3. **[`matriz_arquitecturas_y_bram_tt2.png`](matriz_arquitecturas_y_bram_tt2.png):** Presenta las 10 arquitecturas (`A1–A10`), el desglose real de memoria BRAM (`pesos int8` + `sesgos int32`) frente a los `1,052 KB` internos de la **Terasic DE25-Nano**, el seguimiento en lazo cerrado (`6.09–8.01 mrad`) y la latencia estimada ($P=16$ @ 100 MHz), resaltando el **Top 5 de Pareto (`A1, A2, A3, A9, A10`)**.

---

## 3. Respuestas Cortas a Preguntas Típicas del Jurado

- **¿Por qué no exportaron a ONNX como en TT1?**  
  En TT1 la red corría en CPU sobre ONNX Runtime; en TT2 corre en lógica digital (SystemVerilog) sobre FPGA. Una FPGA no interpreta grafos `.onnx`, sino tablas hexadecimales en BRAM (`.mem`) y constantes de corrimiento de bits. Exportar directo desde QAT a `.mem`/`.svh` elimina capas intermedias y garantiza exactitud de **0 LSB** contra Python.
- **¿Por qué activaciones ocultas en `uint8` y salida final en `int16`?**  
  Tras `ReLU`, todas las activaciones son $\ge 0$; usar `uint8` (`[0, 255]`, `zp=0`) duplica la resolución frente a `int8` con signo (`[0, 127]`) sin introducir términos de corrección por punto cero en los DSPs. En la salida final, `int16` simétrico (`zp=0`, $S_{\text{out}} = 1/256\text{ Nm/LSB}$) entrega resolución fina de $3.91\text{ mNm}$ (sin *chattering*) y asegura que el entero `0` produzca exactamente `0.0 Nm` en reposo.
- **¿Por qué entrenaron 60% en FP32 y luego 40% en QAT?**  
  El *warm-up* en FP32 permite converger sin ruido de redondeo y calibrar con precisión los rangos reales de las activaciones `ReLU` (`P99.95`); después, el ajuste fino QAT (con *learning rate* reducido y STE) adapta los pesos a la aritmética de 8 bits, logrando que `Integer-Only INT8` iguale o mejore a `FP32`.
