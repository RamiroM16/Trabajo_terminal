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
