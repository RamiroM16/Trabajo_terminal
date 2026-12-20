# Restricción de reloj base para síntesis y análisis de Fmax en Terasic DE25-Nano (Agilex 5)
# Frecuencia objetivo inicial: 100 MHz (periodo 10.0 ns)
create_clock -name clk_100m -period 10.000 [get_ports {clk}]
derive_clock_uncertainty
