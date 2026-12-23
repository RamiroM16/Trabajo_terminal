# Cierre Experimental Multiprecisión TT2 (Etapa 6h)

Paquete consolidado con la totalidad de pruebas físicas en lazo cerrado (1 kHz, `--seed 999`) sobre el manipulador **Franka Emika Panda (7 GDL)**, incluyendo **Control Tradicional (`libfranka`)**, **ANN `FP32`**, **QNN `INT8`**, **QNN `INT6`**, **QNN `INT4`**, trazas **Shadow (lazo abierto)**, verificación **Verilator RTL `0 LSB`** (18/18 modelos) y **comparativa energética Nivel 1 (`Intel RAPL`)**.

## 1. Tabla Maestra en Lazo Cerrado (`Tradicional` vs. `FP32` vs. `INT8` vs. `INT6` vs. `INT4`)

| Arq. | Precisión | Memoria (KB) | Red. vs FP32 | Dur. (s) | RMSE Art. (mrad) | RMSE EE 3D (mm) | P95 EE (mm) | Error Par (Nm) | RTT med/P99/max (µs) | CRC (%) | WD |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :---: |
| **Trad.** | `libfranka` | — | — | 171.56 | **12.41** | **7.13** | **11.22** | 0.000 | 5.9/27.0/85.7 | 100.000 | 0 |
| A1 | `FP32` | 9.80 | +0.0% | 168.59 | 12.68 | 7.22 | 11.31 | 0.2186 | 34.3/113.7/367.8 | 99.999 | 0 |
| A1 | `INT8` | 2.61 | -73.4% | 168.59 | 13.16 | 7.48 | 11.94 | 0.2042 | 63.4/119.8/213.9 | 100.000 | 0 |
| A1 | `INT6` | 2.04 | -79.2% | 168.59 | 13.14 | 7.71 | 12.40 | 0.2423 | 33.6/81.4/368.3 | 99.999 | 0 |
| A1 | `INT4` | 1.46 | -85.1% | 2.95* | 15.51* | 7.57* | 15.37* | 0.6078* | 60.5/138.3/175.2 | 100.000 | **Disp.** |
| A2 | `FP32` | 18.30 | +0.0% | 168.59 | 13.60 | 7.55 | 11.45 | 0.2075 | 43.6/120.0/364.7 | 99.999 | 0 |
| A2 | `INT8` | 4.83 | -73.6% | 168.59 | 13.34 | 7.46 | 11.57 | 0.1817 | 65.3/116.6/202.6 | 100.000 | 0 |
| A2 | `INT6` | 3.73 | -79.6% | 168.59 | 13.11 | 7.67 | 12.78 | 0.2273 | 67.0/113.3/183.8 | 100.000 | 0 |
| A2 | `INT4` | 2.63 | -85.6% | 3.21* | 22.16* | 10.51* | 23.56* | 0.8264* | 63.0/112.1/137.4 | 100.000 | **Disp.** |
| A3 | `FP32` | 21.80 | +0.0% | 168.59 | 13.40 | 7.35 | 11.16 | 0.1756 | 78.8/145.0/337.6 | 100.000 | 0 |
| A3 | `INT8` | 5.79 | -73.4% | 168.59 | 13.10 | 7.40 | 11.82 | 0.1843 | 74.4/194.6/380.5 | 100.000 | 0 |
| A3 | `INT6` | 4.48 | -79.5% | 168.59 | 13.38 | 7.25 | 11.60 | 0.2043 | 67.3/110.4/191.9 | 100.000 | 0 |
| A3 | `INT4` | 3.17 | -85.5% | 168.59 | 14.22 | 8.69 | 14.43 | 0.4755 | 66.0/113.1/206.7 | 100.000 | 0 |
| A4 | `FP32` | 43.30 | +0.0% | 168.59 | 13.63 | 7.26 | 11.34 | 0.1842 | 75.1/147.2/364.8 | 99.999 | 0 |
| A4 | `INT8` | 11.54 | -73.3% | 168.59 | 13.15 | 7.30 | 11.39 | 0.1880 | 76.0/110.3/191.1 | 100.000 | 0 |
| A4 | `INT6` | 8.92 | -79.4% | 168.59 | 13.26 | 7.18 | 11.54 | 0.2053 | 69.1/133.5/268.3 | 100.000 | 0 |
| A4 | `INT4` | 6.29 | -85.5% | 168.59 | 14.11 | 8.04 | 13.08 | 0.4276 | 77.1/110.3/212.8 | 100.000 | 0 |
| A9 | `FP32` | 86.30 | +0.0% | 168.59 | 13.82 | 7.43 | 11.72 | 0.2002 | 57.1/138.9/370.7 | 99.999 | 0 |
| A9 | `INT8` | 22.30 | -74.2% | 168.59 | 12.96 | 7.26 | 11.58 | 0.2172 | 31.1/69.8/92.9 | 100.000 | 0 |
| A9 | `INT6` | 16.99 | -80.3% | 168.59 | 13.61 | 7.47 | 11.86 | 0.2158 | 56.0/105.1/188.2 | 100.000 | 0 |
| A9 | `INT4` | 11.68 | -86.5% | 168.59 | 14.53 | 8.66 | 14.45 | 0.4758 | 67.1/116.5/194.7 | 100.000 | 0 |
| A10 | `FP32` | 425.30 | +0.0% | 168.59 | 13.95 | 7.15 | 11.22 | 0.1706 | 80.3/211.2/442.1 | 99.999 | 0 |
| A10 | `INT8` | 108.18 | -74.6% | 168.59 | 13.28 | 7.54 | 12.13 | 0.1859 | 77.0/127.0/193.6 | 100.000 | 0 |
| A10 | `INT6` | 81.78 | -80.8% | 168.59 | 13.38 | 7.43 | 11.93 | 0.2187 | 82.1/131.5/223.2 | 100.000 | 0 |
| A10 | `INT4` | 55.37 | -87.0% | 168.59 | 14.48 | 8.99 | 15.11 | 0.4961 | 59.3/127.3/360.7 | 99.999 | 0 |

*Nota: Para `A2 INT8` y `A4 INT8` se reportan las re-corridas deterministas (`performance` + `chrt -f 50`) de `Paso_6/` (`100.000%` CRC).*

## 2. Comparativa Energética Nivel 1 (`Intel RAPL`, 500,000 ciclos, `libfranka::Model` real)

| Arq. | Trad. (µs / µJ) | FP32 (µs / µJ) | INT8 (µs / µJ) | INT6 (µs / µJ) | INT4 (µs / µJ) | INT8 vs Trad. | INT8 vs FP32 |
| :--- | :---: | :---: | :---: | :---: | :---: | ---: | ---: |
| **A1** | 1.15 / 34.83 | 0.95 / 23.04 | 0.86 / 20.74 | 0.86 / 21.27 | 0.86 / 22.03 | -40.44% | -9.97% |
| **A2** | 1.14 / 35.41 | 1.99 / 49.35 | 1.55 / 40.59 | 1.55 / 40.98 | 1.55 / 40.90 | +14.63% | -17.74% |
| **A3** | 1.14 / 33.40 | 2.27 / 52.17 | 2.51 / 62.00 | 2.51 / 62.99 | 2.51 / 62.89 | +85.66% | +18.85% |
| **A4** | 1.16 / 35.56 | 4.85 / 118.81 | 5.07 / 134.63 | 5.07 / 134.58 | 5.05 / 132.56 | +278.61% | +13.31% |
| **A9** | 1.15 / 35.12 | 11.25 / 284.62 | 4.61 / 129.36 | 4.62 / 130.00 | 4.62 / 129.85 | +268.34% | -54.55% |
| **A10** | 1.14 / 34.88 | 70.69 / 1675.95 | 15.71 / 448.20 | 15.76 / 452.67 | 15.81 / 453.43 | +1184.80% | -73.26% |

## 3. Hallazgos Clave y Conclusiones Experimentales

1. **`INT6` (`W6/A6/X6`) es la frontera óptima de compresión sin pérdida de estabilidad ni precisión:** Las 6 arquitecturas completaron los 168.59 s activos con `WD = 0`. **`A4 INT6` (8.92 KB, -79.4 % vs FP32)** alcanzó **7.18 mm** en EE 3D (`+0.05 mm` sobre el controlador analítico real y superior a `A4 FP32` de 43.3 KB).
2. **Frontera empírica de estabilidad a 4 bits (`INT4`) demostrada con Shadow vs. Lazo Cerrado:** 4 de 6 redes (`A3, A4, A9, A10`, $\ge 128$ neuronas ocultas, 3.17–55.37 KB) completaron los 168.59 s con `WD = 0`. En cambio, **`A1 INT4` (1.46 KB)** y **`A2 INT4` (2.63 KB)** dispararon el Watchdog de forma reproducible (`t = 5.92 s` en `J1 = -5.10 Nm` y `t = 6.17 s` en `J5 = +2.50 Nm`) pese a tener `CRC = 100.000%` y **0 violaciones en modo Shadow** (`RMSE = 0.376 / 0.340 Nm`). Esto valida experimentalmente la amplificación por *closed-loop covariate shift* cuando la capacidad neuronal es insuficiente para amortiguar el ruido de cuantización de 15 niveles.
3. **Superación energética y temporal del control analítico real (`A1`):** El modelo analítico real `libfranka::Model` consume **`34.87 µJ/ciclo`** y **`1.15 µs/ciclo`** promedio. **`A1 INT8` (20.74 µJ, 0.86 µs)** y **`A1 INT6` (21.27 µJ, 0.86 µs)** consumen **-40.44 % y -38.92 % menos energía RAPL** y corren **1.33–1.34× más rápido** que el controlador tradicional completo, manteniendo operación estable en los 168.59 s con `0 FLOPs` en núcleo.
4. **Granularidad x86-64 vs. Hardware Dedicado (RTL):** En CPU x86-64 la energía de `INT8 ≈ INT6 ≈ INT4` (la unidad mínima es byte/`int32`), obteniendo el ahorro energético del salto `FP32 → Entero` (hasta **-73.3 %** en `A10` y **-54.6 %** en `A9`), mientras que `INT6` e `INT4` comprimen el almacenamiento empaquetado hasta **-80.8 %** y **-87.0 %** con paridad `0 LSB` verificada en Verilator RTL.
5. **Efecto de vectorización SIMD en redes someras (`A3`/`A4`):** La inclusión de `std::clamp` dentro del lazo interno de la capa 1 en el motor multi-bit impidió la vectorización SIMD en redes de una capa oculta (`A4 INT8`: `5.07 µs / 134.6 µJ` frente a `2.13 µs / 61.0 µJ` `-53.1%` en la implementación INT8 dedicada previa), lo cual se documenta explícitamente como hallazgo de microarquitectura de software.
6. **Cumplimiento 100 % de OE1–OE5:** Todos los objetivos técnicos y experimentales del TT2 cuentan con evidencia física, estadística, energética y RTL completa; resta únicamente la integración formal en `Documentacion/TT2/TT2.tex` (OE6).
