# Guía de Síntesis e Integración en Quartus Prime Pro — Terasic DE25-Nano (Agilex 5)

## 1. Requisitos de Software
- **Quartus Prime Pro Edition (v24.1 o superior)** con soporte de familia **Agilex 5** y licencia gratuita `SW-AGILEX-5E` (Altera Self-Service Licensing Center).

## 2. Compilar cualquiera de las 5 arquitecturas ganadoras (`A1, A2, A3, A9, A10`)
Todos los pesos `.mem` y parámetros `arch_params.svh` ya están exportados y verificados con **0 LSB** en `franka_fpga_ws/fpga/generated/<ARCH>/`.

```bash
cd franka_fpga_ws/fpga/quartus
mkdir -p work_A2 && cd work_A2
quartus_sh -t ../create_de25_project.tcl A2
quartus_sh --flow compile panda_mlp_A2_de25
```

Esto genera automáticamente los reportes oficiales para **TT2**:
- **Recursos (ALMs, M20K BRAM, DSPs):** `output_files/panda_mlp_A2_de25.fit.summary`
- **Frecuencia máxima ($F_{\max}$):** `output_files/panda_mlp_A2_de25.sta.rpt`
- **Consumo eléctrico estimado:** ejecutar `quartus_pow panda_mlp_A2_de25` (Power Analyzer).

## 3. Integración con el HPS ARM en Platform Designer (Qsys) cuando tengas la tarjeta
1. Crear un *New Component* en Platform Designer apuntando a `rtl/panda_mlp_avalon_mm.sv` (+ `panda_mlp_core.sv`, `mlp_layer_mac.sv` y `generated/<ARCH>/arch_params.svh`).
2. Conectar su puerto `avalon_slave_0` al puente **Lightweight HPS-to-FPGA (`h2f_lw_axi_master`)** del bloque HPS Agilex 5 (offset `0x0000`).
3. Generar el bitstream `.sof`/`.rbf`, cargar Linux en la MicroSD del HPS ARM, compilar y lanzar el puente UDP:
   ```bash
   cd hps_bridge && make
   sudo ./fpga_udp_bridge --port 5005 --lw-base 0xFF200000 --offset 0x0000
   ```
4. Desde la PC del laboratorio conectar cable Gigabit Ethernet directo a la DE25-Nano y lanzar `./panda_controller <ROBOT_IP> SHADOW --fpga-ip <DE25_IP> --scaler generated/A2/input_scaler.txt`.
