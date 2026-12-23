# Checklist de Operación Física en Laboratorio — Franka Emika Panda (`libfranka 0.9.0-1`)

Guía paso a paso para compilar y ejecutar `./panda_controller` de forma segura en la PC del laboratorio y recolectar el dataset físico a **1 kHz** para TT2.

---

## 1. Compilación en la PC del laboratorio (sin tocar ROS 1 ni instalar librerías extra)

El código únicamente depende de `g++` (C++17), `cmake >= 3.10`, `make` y `libfranka 0.9.0-1` (no requiere Eigen, Boost, ONNX ni activar ROS 1). `CMakeLists.txt` detecta automáticamente `libfranka` en `/opt/ros/noetic`, `/opt/ros/melodic`, `/opt/ros/humble`, `/opt/ros/jazzy`, `/usr/local` y `/usr`, y embebe el `RPATH` en el binario.

Copia la carpeta `franka_fpga_ws/cpp_libfranka/` a tu directorio de usuario en la PC del laboratorio y compila:

```bash
cd cpp_libfranka
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

> **Respaldo si `libfranka` estuviera compilada manualmente en una carpeta local (p. ej. `~/libfranka/build`):**
> ```bash
> FRANKA_DIR=$(dirname $(find /opt /usr ~ -name "FrankaConfig.cmake" 2>/dev/null | head -n 1))
> cmake -DFranka_DIR="$FRANKA_DIR" ..
> make -j$(nproc)
> ```

Verifica que se generaron **dos ejecutables** sin errores:
1. `./test_offline_logic` (pruebas unitarias)
2. `./panda_controller` (enlazado contra `libfranka 0.9.0-1`)

Corre primero las pruebas unitarias:
```bash
./test_offline_logic
```

---

## 2. Protocolo de Seguridad Pre-Vuelo (Antes de mover el brazo)

1. **Botón físico de paro en mano (*External Activation Device*)** durante toda la sesión.
2. En el navegador de la PC del lab, abrir **Franka Desk** (`https://172.16.0.2`), **desbloquear articulaciones** y activar **FCI (*Franka Control Interface*)**.
3. Despejar la mesa alrededor de la base del Panda (al menos $0.85\text{ m}$ de radio libre y sin obstáculos en $z > 0.15\text{ m}$).
4. Comprobar conexión de red hacia `172.16.0.2` (`ping -c 5 172.16.0.2`, RTT $< 0.5\text{ ms}$).

---

## 3. Secuencia Progresiva de Pruebas (4 pasos obligatorios)

### Paso A — Validación sin movimiento (`--plan-only`)
Lee la postura real `q_init` del robot (`robot.readOnce()`) y valida todo el plan de 18 min contra el modelo real `franka::Model::pose(kFlange)` **sin aplicar par ni mover el brazo**:
```bash
./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 1080 --plan-only
```
- **Criterio para avanzar:** debe imprimir `Plan continuo validado` y `Salto max entre ticks < 0.002 rad`. Si reporta `Postura inicial insegura`, presiona el botón de *Guiding Mode* en el brazo, colócalo despejado sobre la mesa y repite.

### Paso B — Prueba del Día 1 en 1 sola articulación (`J7_TEST`)
Mueve únicamente la muñeca **J7** ($\pm 10^\circ$) durante ~10 s con Par Calculado y `franka::limitRate`:
```bash
./panda_controller 172.16.0.2 J7_TEST --j7-deg 10 --out dia1_j7_test.csv
```
- **Criterio para avanzar:** movimiento ultrasuave solo en J7, `Min command_success_rate >= 0.98`, latencia callback `< 200 us` y cero excepciones de `libfranka`.

### Paso C — Prueba corta multi-eje (2 min sin perturbación)
Valida el *homing* automático suave y el encadenamiento `Poly7` + `Fourier` en todo el espacio seguro durante 2 minutos:
```bash
./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 120 --excitation 0.0 --out prueba_2min_sin_pert.csv
```
- **Criterio para avanzar:** cero paros por comunicación o discontinuidad de par; visualmente el brazo mantiene holgura clara respecto a la mesa y la columna base.

### Paso D — Recolección Física Oficial del Dataset v2 (18 min @ 1 kHz, Ley Maestra PD en Espacio de Par + Filtro Antiautocolisión)
Tras la primera captura física (`panda_real_18min.csv`), se actualizó [`panda_types.hpp`](include/panda_types.hpp) a la ley **Feedforward Dinámico + PD directo en espacio de par** (`tau_maestro = M(q)*ddq_d + C(q,dq)*dq + Kp_tau*e + Kd_tau*de`, con `Kp_tau = {180, 180, 150, 150, 60, 50, 25} Nm/rad` y `Kd_tau = {22, 22, 20, 20, 10, 9, 5} Nm·s/rad`), reduciendo el error RMS en las 7 articulaciones a `6.3–25.5 mrad` (incluyendo J7).

Adicionalmente, tras detectar un paro por reflex de autocolisión al plegarse simultáneamente codo y muñeca (`J4 = -2.53 rad` + `J6 = +0.50 rad`), se endurecieron los márgenes antiautocolisión en [`panda_types.hpp`](include/panda_types.hpp) (`J2 ∈ [-1.10, +1.10]`, `J4 ∈ [-2.30, -0.40]`, `J6 ∈ [+0.85, +3.20]`, `kMinFlangeZ = 0.18 m`, `kMinRadialDist = 0.25 m`, `kMinWristRadialDist = 0.20 m`, `kMinFlangeShoulderDist = 0.32 m`) y en `real_kin_check` de [`panda_controller.cpp`](src/panda_controller.cpp) (distancia 3D `kFlange ↔ kJoint2` y holgura radial a la base de `J5..J7`).

**Antes de correr la captura v2**, actualiza el repositorio (`git pull`), recompila y valida el plan completo sin movimiento:
```bash
cd cpp_libfranka/build && make -j$(nproc) && ./test_offline_logic
./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 1080 --seed 202 --plan-only
```
Con el plan validado (y tras resetear cualquier reflex previo en Franka Desk), lanza la recolección completa:
```bash
./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 1080 --excitation 1.0 --seed 202 --out panda_real_18min_v2.csv
```
- *Nota de seguridad:* si en cualquier momento quieres detener la grabación antes de tiempo, presiona **`Ctrl+C`** una sola vez; el programa finalizará el movimiento suavemente y **guardará en el CSV todo lo grabado hasta ese segundo**.
- *Si `excitation 1.0` se siente ligeramente brioso en físico*, puedes bajar a `--excitation 0.7` (sigue excitando $(e, \dot{e})$ limpiamente).

---

## 4. De vuelta en tu PC con RTX 4070 Ti

Copia `panda_real_18min_v2.csv` a `franka_fpga_ws/data/` y conviértelo al formato `.npz` limpio (sin `homing`/`transition`, partición 70/15/15 por `trajectory_id` completo):
```bash
franka_fpga_ws/.venv/bin/python franka_fpga_ws/ml_qat/csv_to_dataset_npz.py \
    --csv franka_fpga_ws/data/panda_real_18min_v2.csv \
    --out franka_fpga_ws/data/panda_real_18min_v2.npz
```
A partir de ahí entrenaremos directamente las 10 arquitecturas QAT (`A1–A10`) sobre tus **datos físicos reales** y pasaremos el Top 4–5 directo a **SystemVerilog en la Terasic DE25-Nano**.

---

## 5. Sesión de Benchmarks Físicos Estandarizados (`--seed 999`, 2 min) — Cierre de OE1, OE2 y Prueba Física QNN INT8 (`0 LSB`)

Con el repositorio actualizado (`git pull`) y recompilado (`cd cpp_libfranka/build && cmake .. && make -j$(nproc)`), se generan **cuatro ejecutables**:
- `./panda_controller` (ahora incluye `FP32_SHADOW` y `FP32_CONTROL` además de `CLASSIC_COLLECT`, `SHADOW` y `FPGA_CONTROL`, más lectura automática de Intel RAPL si se corre con `sudo` o permisos en `/sys/class/powercap/intel-rapl:0/energy_uj`).
- `./nn_udp_server` (servidor UDP dual `--mode fp32` y `--mode int8` verificado `0 LSB` directo desde `.mem`).
- `./energy_microbench` (micro-benchmark aislado de $500{,}000$–$1{,}000{,}000$ inferencias con calibración de $P_{\text{idle}}$ en Intel RAPL).
- `./test_offline_logic` (pruebas unitarias).

### Paso 5.1 — Escenario 1 (OE1): Benchmark Control Tradicional (2 min sin perturbación)
```bash
./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 120 --excitation 0.0 --seed 999 --out bench_classic_s999.csv
```

### Paso 5.2 — Escenario 2 (OE2): ANN FP32 Pura en el Robot Real (ejemplo con `A4`)
En **Terminal 1** (servidor ANN FP32 puro en `127.0.0.1:5005`, auto-verificado al arrancar):
```bash
./nn_udp_server --mode fp32 --arch-dir ../../fpga/generated_real_v2/A4 --port 5005
```
En **Terminal 2**, primero 1 corrida rápida en modo sombra (`FP32_SHADOW`, 30 s) y luego control autónomo (`FP32_CONTROL`, 2 min con *crossfade* 3 s + *Watchdog*):
```bash
./panda_controller 172.16.0.2 FP32_SHADOW  --duration 30  --seed 999 --fpga-ip 127.0.0.1 --out shadow_fp32_A4.csv
./panda_controller 172.16.0.2 FP32_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 --out bench_fp32_A4_s999.csv
```

### Paso 5.3 — Escenario 3 (OE3-Pre / Contraste CPU): QNN INT8 Bit-Exact `0 LSB` en el Robot Real
En **Terminal 1** (lee los mismos `.mem` que la FPGA y verifica `PASS_0_LSB` al arrancar):
```bash
./nn_udp_server --mode int8 --arch-dir ../../fpga/generated_real_v2/A4 --port 5005
```
En **Terminal 2**, primero `SHADOW` (30 s) y luego `FPGA_CONTROL` (2 min sobre la misma `--seed 999`):
```bash
./panda_controller 172.16.0.2 SHADOW       --duration 30  --seed 999 --fpga-ip 127.0.0.1 --scaler ../../fpga/generated_real_v2/A4/input_scaler.txt --out shadow_int8_A4.csv
./panda_controller 172.16.0.2 FPGA_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 --scaler ../../fpga/generated_real_v2/A4/input_scaler.txt --out bench_int8_cpu_A4_s999.csv
```
*(Puedes repetir los Pasos 5.2 y 5.3 cambiando `A4` por `A2`, `A3` o `A1` en menos de 5 min cada una.)*

### Paso 5.4 — Micro-Benchmark Energético, FLOPs y Recursos CPU (Intel RAPL + `perf stat` PMU)
Cada corrida de `./panda_controller` y `./nn_udp_server` ya guarda automáticamente su `.stats.json` con **memoria (`MaxRSS/VmRSS`), hilos (`Threads`), `%CPU`, energía Intel RAPL y FLOPs/INT-OPs**. Adicionalmente, corre el micro-benchmark aislado y el conteo hardware de FLOPs retirados por la CPU:
```bash
# 1. Tabla CSV con tamaños FP32 vs INT8, FLOPs vs INT-OPs, latencia, RAM, hilos, %CPU y RAPL:
for a in A1 A2 A3 A4 A9 A10; do
  sudo ./energy_microbench --arch-dir ../../fpga/generated_real_v2/$a --iters 500000 --idle-sec 5 --csv lab_cpu_microbench.csv
done

# 2. Medición en contadores hardware PMU (FLOPs reales retirados por la CPU con perf stat):
sudo bash ../measure_hw_flops_perf.sh A4 500000
```

### Paso 5.5 — Evaluación Automática (RMSE Articular + Efector Final 3D en mm + Gráficas)
De vuelta en tu PC principal:
```bash
MPLCONFIGDIR=/tmp/mpl franka_fpga_ws/.venv/bin/python franka_fpga_ws/ml_qat/evaluate_lab_benchmarks.py \
    --runs "Tradicional (OE1)=bench_classic_s999.csv" \
           "ANN FP32 CPU (OE2)=bench_fp32_A4_s999.csv" \
           "QNN INT8 CPU (0 LSB)=bench_int8_cpu_A4_s999.csv" \
    --out-dir franka_fpga_ws/ml_qat/lab_benchmarks
```

---

## 6. Sesión Final de Laboratorio — Plan Ordenado Completo (Nivel 1 + `INT6` + `INT4` + Opcional `INT8 A4/A2`)

Cumple al **100 %** el estudio multinivel y energético de OE1–OE5 (**Tradicional Completo `libfranka::Model` vs. `FP32` vs. `INT8` vs. `INT6` vs. `INT4`**, `0 LSB` en Verilator y C++). Sigue los pasos **en este orden exacto** para no olvidar nada y aprovechar al máximo el tiempo en el laboratorio.

### Paso 6.0 — Preparación obligatoria en la NUC (Determinismo RT — hallazgo Etapa 6f)
1. Actualizar repositorio y recompilar **todos** los binarios (incluye soporte nativo `--mode int6`, `--mode int4` y `energy_microbench` enlazado con `libfranka::Model`):
```bash
git pull origin analyze_current_project
cd franka_fpga_ws/cpp_libfranka/build
cmake .. && make -j$(nproc)
./test_offline_logic
```
*(Verifica que CMake imprima `compilando panda_controller y energy_microbench (con modelo dinamico real)`.)*

2. **Fijar gobernador de CPU en `performance`** (evita el *throttling* `powersave` y el bloqueo de `11 ms` detectado en Etapa 6f):
```bash
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
```
3. **Regla crítica de consistencia:** `--mode`, `--arch-dir` y `--scaler` **SIEMPRE deben corresponder a la misma carpeta y precisión** (`generated_real_v3` con `--mode int8`, `generated_real_v3_int6` con `--mode int6`, y `generated_real_v3_int4` con `--mode int4`), ya que `input_scaler.txt` lleva el factor `k = q_max / r` (`q_max = 127 / 31 / 7`).

---

### Paso 6.1 — [PRIORIDAD 1] Micro-Benchmark Energético Nivel 1 (~90 s, SIN mover el brazo)
Con el Panda encendido y FCI accesible en `172.16.0.2` (**solo lectura `loadModel() + readOnce()`, cero movimiento del brazo**), corre el script unificado que fija `performance` y mide bajo la **misma $P_{\text{idle}}$ en Intel RAPL** el costo real completo del **Control Tradicional (`model.mass + model.coriolis + PD`)** frente a **`FP32`, `INT8`, `INT6` e `INT4`** en las 6 arquitecturas:
```bash
sudo bash ../run_lab_energy_sweep.sh 172.16.0.2
```
- **Salida generada:** `lab_energy_nivel1_completo.csv` y `lab_cpu_microbench_v3_full.csv`.
- **Verificación rápida:** confirma que en pantalla aparezca `[libfranka] Modelo dinamico real cargado` y `RAPL` con valores en `W` y `uJ` (no `RAPL=N/A`).

---

### Paso 6.2 — [PRIORIDAD 2] Corridas Físicas `INT6` (`W6/A6/X6`, `0.0000 %` saturación en `s999`, ~25 min)
**Orden recomendado:** primero **`A4`** y **`A1`** (frontera de Pareto INT6: `8.92 KB` y `2.04 KB`), luego **`A9`, `A2`, `A3`, `A10`**.

Para cada arquitectura `A` (`A4`, `A1`, `A9`, `A2`, `A3`, `A10`):

**Terminal 1 (Servidor UDP en tiempo real `SCHED_FIFO`):**
```bash
sudo chrt -f 50 ./nn_udp_server --mode int6 --arch-dir ../../fpga/generated_real_v3_int6/A4 --port 5005
```
*(Verifica que imprima `[SELF-TEST INT6 (W6/A6/X6)] ... MaxErr=0 LSB | PASS_0_LSB` antes de lanzar Terminal 2.)*

**Terminal 2 (Controlador físico en el Franka Panda):**
- Primera corrida de verificación (`A4` en modo sombra 30 s, opcional para confirmar UDP sano):
```bash
./panda_controller 172.16.0.2 SHADOW --duration 30 --seed 999 --fpga-ip 127.0.0.1 \
  --scaler ../../fpga/generated_real_v3_int6/A4/input_scaler.txt \
  --out shadow_int6_A4_v3.csv
```
- Control autónomo oficial (2 min, `--seed 999`, repetir cambiando `A4` por `A1`, `A9`, `A2`, `A3`, `A10`):
```bash
./panda_controller 172.16.0.2 FPGA_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 \
  --scaler ../../fpga/generated_real_v3_int6/A4/input_scaler.txt \
  --out bench_int6_cpu_A4_s999_v3.csv
```
*(Al terminar cada corrida, detén Terminal 1 con `Ctrl+C` para que guarde automáticamente su `nn_server_int6_<ARCH>_<TS>.stats.json` y registre la fila en `nn_server_runs.csv`.)*

---

### Paso 6.3 — [PRIORIDAD 2] Corridas Físicas `INT4` (`W4/A4/X4`, codo de degradación en 4 bits, ~8 min)
> **Nota de seguridad (verificado offline sobre `s999`):** en `INT4` (`q_max = 7`, sólo 15 niveles por canal), **`A4` (`6.29 KB`)** es la más precisa (`0.352 Nm`, sólo 3 pasos rozan `2.63 Nm`), mientras que `A1` y `A9` exceden `2.5 Nm` en 32–134 pasos y probablemente dispararán el Watchdog en autónomo (lo cual es evidencia experimental directa y segura del umbral físico de quiebre de 4 bits). **Corre SIEMPRE `SHADOW` primero y empieza por `A4`.**

**Terminal 1 (Servidor UDP RT en modo `int4`):**
```bash
sudo chrt -f 50 ./nn_udp_server --mode int4 --arch-dir ../../fpga/generated_real_v3_int4/A4 --port 5005
```

**Terminal 2 (Primero `SHADOW` 30 s, luego `FPGA_CONTROL` en `A4` con botón de paro en mano):**
```bash
./panda_controller 172.16.0.2 SHADOW --duration 30 --seed 999 --fpga-ip 127.0.0.1 \
  --scaler ../../fpga/generated_real_v3_int4/A4/input_scaler.txt \
  --out shadow_int4_A4_v3.csv

./panda_controller 172.16.0.2 FPGA_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 \
  --scaler ../../fpga/generated_real_v3_int4/A4/input_scaler.txt \
  --out bench_int4_cpu_A4_s999_v3.csv
```
*(Si `A4` completa sin Watchdog o con rescate limpio, repite con `A9` y `A1` para documentar experimentalmente el límite de 4 bits frente a la estabilidad total de 6 y 8 bits.)*

---

### Paso 6.4 — [OPCIONAL SI SOBRAN ~8 MIN] Limpieza de Latencia en `INT8 v3` (`A4` y `A2` únicamente)
No hace falta repetir `Tradicional`, `FP32` ni `INT8 A1/A3/A9/A10`. Solo **`INT8 v3 A4` y `A2`** corrieron antes de fijar `performance` (tuvieron `lat_max ~400 µs` y `1` paquete perdido de `168,588`). Si te sobran 8 minutos, repítelas con `performance + chrt -f 50` para dejar toda la tabla `INT8 v3` con `CRC = 100.000 %` y latencias `< 120 µs`:

**Para `A4` (y luego repetir cambiando `A4` por `A2`):**
```bash
# Terminal 1:
sudo chrt -f 50 ./nn_udp_server --mode int8 --arch-dir ../../fpga/generated_real_v3/A4 --port 5005

# Terminal 2:
./panda_controller 172.16.0.2 FPGA_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 \
  --scaler ../../fpga/generated_real_v3/A4/input_scaler.txt \
  --out bench_int8_cpu_A4_s999_v3_perf.csv
```

---

### Paso 6.5 — Checklist Final de Archivos a Respaldar antes de Salir del Laboratorio
Verifica que llevas contigo (en USB o en `franka_fpga_ws/data/`):
- [ ] `lab_energy_nivel1_completo.csv` y `lab_cpu_microbench_v3_full.csv` (Paso 6.1 — **¡la más importante para la comparativa energética contra Tradicional!**)
- [ ] `bench_int6_cpu_{A1,A2,A3,A4,A9,A10}_s999_v3.csv` + sus `.stats.json` (Paso 6.2)
- [ ] `shadow_int4_*.csv` y `bench_int4_cpu_*_s999_v3.csv` + sus `.stats.json` (Paso 6.3)
- [ ] `nn_server_runs.csv` + todos los `nn_server_int6_*.stats.json` y `nn_server_int4_*.stats.json`
- [ ] *(Si corriste el Paso 6.4)* `bench_int8_cpu_{A4,A2}_s999_v3_perf.csv` + `.stats.json` + sus `nn_server_int8_*.stats.json`
