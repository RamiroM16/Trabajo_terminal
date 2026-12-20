// =============================================================================
// panda_mlp_avalon_mm.sv — Esclavo Avalon-MM (32-bit) para Terasic DE25-Nano
// Conecta el HPS ARM (Cortex-A76/A55 vía Lightweight HPS-to-FPGA Bridge en
// Platform Designer / Qsys) directamente al acelerador `panda_mlp_core`.
//
// Mapa de registros (direcciones de palabra de 32 bits, offset en bytes = addr*4):
//   0x00 (0x00 B) [RW] CTRL_STATUS :
//       - Escritura bit 0 = 1 -> dispara inferencia (pulso `start`).
//       - Lectura   bit 0 = busy, bit 1 = done_sticky (se limpia al arrancar nueva inferencia).
//   0x01 (0x04 B) [R]  CYCLE_COUNT : ciclos de reloj medidos de la última inferencia.
//   0x02..0x0A (0x08..0x28 B) [RW] IN_VEC_PACKED (9 palabras x 4 bytes = 36 bytes):
//       - Palabra k (0..8) contiene bytes in_vec[4*k + 0 .. 4*k + 3] (little-endian).
//       - Solo se usan los primeros 35 bytes (in_vec[0..34]).
//   0x10..0x13 (0x40..0x4C B) [R]  OUT_TAU_PACKED (4 palabras de 32 bits):
//       - 0x10: {tau[1], tau[0]}
//       - 0x11: {tau[3], tau[2]}
//       - 0x12: {tau[5], tau[4]}
//       - 0x13: {16'd0,  tau[6]}
// =============================================================================

`timescale 1ns/1ps
`include "arch_params.svh"

module panda_mlp_avalon_mm (
    input  logic        clk,
    input  logic        rst_n,
    // Interfaz Avalon-MM Slave (32-bit, sin waitrequest)
    input  logic [4:0]  avs_address,
    input  logic        avs_write,
    input  logic [31:0] avs_writedata,
    input  logic        avs_read,
    output logic [31:0] avs_readdata
);

    logic               start_pulse;
    logic               core_busy;
    logic               core_done;
    logic               done_sticky;
    logic [31:0]        cycle_counter;
    logic [31:0]        last_cycles;

    logic [7:0]         in_vec  [0:INPUT_DIM-1];
    logic signed [15:0] out_tau [0:OUTPUT_DIM-1];

    panda_mlp_core u_core (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (start_pulse),
        .in_vec  (in_vec),
        .out_tau (out_tau),
        .busy    (core_busy),
        .done    (core_done)
    );

    logic [5:0] wr_base_idx;
    assign wr_base_idx = (avs_address >= 5'h02) ? ((avs_address - 5'h02) << 2) : 6'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            start_pulse   <= 1'b0;
            done_sticky   <= 1'b0;
            cycle_counter <= 32'd0;
            last_cycles   <= 32'd0;
            avs_readdata  <= 32'd0;
            for (int i = 0; i < INPUT_DIM; i++) in_vec[i] <= 8'd0;
        end else begin
            start_pulse <= 1'b0;

            if (core_busy) begin
                cycle_counter <= cycle_counter + 32'd1;
            end
            if (core_done) begin
                done_sticky <= 1'b1;
                last_cycles <= cycle_counter + 32'd1;
            end

            // Escrituras desde HPS ARM
            if (avs_write) begin
                if (avs_address == 5'h00 && avs_writedata[0] && !core_busy) begin
                    start_pulse   <= 1'b1;
                    done_sticky   <= 1'b0;
                    cycle_counter <= 32'd0;
                end else if (avs_address >= 5'h02 && avs_address <= 5'h0A) begin
                    if (int'(wr_base_idx) + 0 < INPUT_DIM) in_vec[wr_base_idx + 6'd0] <= avs_writedata[7:0];
                    if (int'(wr_base_idx) + 1 < INPUT_DIM) in_vec[wr_base_idx + 6'd1] <= avs_writedata[15:8];
                    if (int'(wr_base_idx) + 2 < INPUT_DIM) in_vec[wr_base_idx + 6'd2] <= avs_writedata[23:16];
                    if (int'(wr_base_idx) + 3 < INPUT_DIM) in_vec[wr_base_idx + 6'd3] <= avs_writedata[31:24];
                end
            end

            // Lecturas hacia HPS ARM (1 ciclo de latencia)
            if (avs_read) begin
                case (avs_address)
                    5'h00: avs_readdata <= {30'd0, done_sticky, core_busy};
                    5'h01: avs_readdata <= last_cycles;
                    5'h10: avs_readdata <= {out_tau[1], out_tau[0]};
                    5'h11: avs_readdata <= {out_tau[3], out_tau[2]};
                    5'h12: avs_readdata <= {out_tau[5], out_tau[4]};
                    5'h13: avs_readdata <= {16'd0,      out_tau[6]};
                    default: avs_readdata <= 32'h0;
                endcase
            end
        end
    end

endmodule
