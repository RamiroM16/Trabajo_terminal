# =============================================================================
# create_de25_project.tcl — Script Quartus Prime Pro (v24.1+) para Terasic DE25-Nano
# Dispositivo: Altera Agilex 5 E-Series SoC (A5EB013BB23BE4SR1)
#
# Uso en consola de Quartus Prime Pro:
#   quartus_sh -t create_de25_project.tcl A2
#   (Sustituir A2 por A1, A2, A3, A9 o A10)
# =============================================================================

set arch_id [lindex $argv 0]
if {$arch_id eq ""} {
    set arch_id "A2"
}

set proj_name "panda_mlp_${arch_id}_de25"
set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file normalize "$script_dir/.."]
set gen_dir    "$fpga_dir/generated/$arch_id"
set rtl_dir    "$fpga_dir/rtl"

puts "=== Creando proyecto Quartus Prime Pro para Terasic DE25-Nano ($arch_id) ==="
project_new -overwrite $proj_name

set_global_assignment -name FAMILY "Agilex 5"
set_global_assignment -name DEVICE A5EB013BB23BE4SR1
set_global_assignment -name TOP_LEVEL_ENTITY panda_mlp_avalon_mm

# Rutas de búsqueda para `include "arch_params.svh" y archivos .mem
set_global_assignment -name SEARCH_PATH $gen_dir
set_global_assignment -name SEARCH_PATH $rtl_dir

# Archivos RTL SystemVerilog
set_global_assignment -name SYSTEMVERILOG_FILE "$rtl_dir/mlp_layer_mac.sv"
set_global_assignment -name SYSTEMVERILOG_FILE "$rtl_dir/panda_mlp_core.sv"
set_global_assignment -name SYSTEMVERILOG_FILE "$rtl_dir/panda_mlp_avalon_mm.sv"

# Restricción de reloj 100 MHz (10.0 ns)
set_global_assignment -name SDC_FILE "$script_dir/timing.sdc"

# Optimización para inferencia de BRAM M20K y bloques DSP 18x19
set_global_assignment -name AUTO_RAM_RECOGNITION ON
set_global_assignment -name AUTO_DSP_RECOGNITION ON
set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"

project_close
puts "Proyecto $proj_name creado. Para sintetizar y obtener reportes (ALMs, M20K, DSP, Fmax, Power):"
puts "  quartus_sh --flow compile $proj_name"
