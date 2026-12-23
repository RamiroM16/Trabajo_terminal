// =============================================================================
// panda_mlp_core.sv — Núcleo MLP/ResMLP parametrizable (2 a 5 capas)
//
// Se configura automáticamente incluyendo `arch_params.svh` generado por
// `export_to_fpga.py`. Un único archivo RTL cubre TODAS las arquitecturas
// del Embudo Experimental (A1–A10), incluyendo el atajo residual de A9.
//
// Interfaz caja negra invariante:
//   - Entrada : 35 x int8  ([q, dq, e, de, ddq_d], Z = 0)
//   - Salida  :  7 x int16 (tau_nn sin gravedad, 1 LSB = 1/256 Nm, Z = 0)
// =============================================================================

`timescale 1ns/1ps
`include "arch_params.svh"
`ifndef ARCH_ACT_MAX
`define ARCH_ACT_MAX 255
`endif

module panda_mlp_core (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               start,
    input  logic [7:0]         in_vec  [0:INPUT_DIM-1],
    output logic signed [15:0] out_tau [0:OUTPUT_DIM-1],
    output logic               busy,
    output logic               done
);

    // Conexiones intermedias de cada etapa (solo se instancian las capas activas <= NUM_LAYERS)
    logic [7:0]         l1_u8  [0:L1_OUT_DIM-1];
    logic signed [15:0] l1_i16 [0:L1_OUT_DIM-1];
    logic               l1_busy, l1_done;

    logic [7:0]         l2_u8  [0:L2_OUT_DIM-1];
    logic signed [15:0] l2_i16 [0:L2_OUT_DIM-1];
    logic               l2_busy, l2_done;

    logic [7:0]         l3_u8  [0:L3_OUT_DIM-1];
    logic signed [15:0] l3_i16 [0:L3_OUT_DIM-1];
    logic               l3_busy, l3_done;

    logic [7:0]         l4_u8  [0:L4_OUT_DIM-1];
    logic signed [15:0] l4_i16 [0:L4_OUT_DIM-1];
    logic               l4_busy, l4_done;

    logic [7:0]         l5_u8  [0:L5_OUT_DIM-1];
    logic signed [15:0] l5_i16 [0:L5_OUT_DIM-1];
    logic               l5_busy, l5_done;

    // Vectores dummy en cero para puertos skip no utilizados
    logic [7:0] dummy_skip_l1 [0:L1_OUT_DIM-1];
    logic [7:0] dummy_skip_l2 [0:L2_OUT_DIM-1];
    logic [7:0] dummy_skip_l3 [0:L3_OUT_DIM-1];
    logic [7:0] dummy_skip_l4 [0:L4_OUT_DIM-1];
    logic [7:0] dummy_skip_l5 [0:L5_OUT_DIM-1];

    always_comb begin
        for (int i = 0; i < L1_OUT_DIM; i++) dummy_skip_l1[i] = 8'd0;
        for (int i = 0; i < L2_OUT_DIM; i++) dummy_skip_l2[i] = 8'd0;
        for (int i = 0; i < L3_OUT_DIM; i++) dummy_skip_l3[i] = 8'd0;
        for (int i = 0; i < L4_OUT_DIM; i++) dummy_skip_l4[i] = 8'd0;
        for (int i = 0; i < L5_OUT_DIM; i++) dummy_skip_l5[i] = 8'd0;
    end

    // ---- CAPA 1 (siempre presente: 35 int8 -> H1 uint8) ----
    mlp_layer_mac #(
        .IN_DIM         (L1_IN_DIM),
        .OUT_DIM        (L1_OUT_DIM),
        .PARALLEL_P     (ARCH_PARALLEL_P),
        .IS_FIRST_LAYER (1'b1),
        .IS_OUTPUT      (L1_IS_OUTPUT),
        .M0_VAL         (L1_M0),
        .SHIFT_VAL      (L1_SHIFT),
        .HAS_SKIP       (1'b0),
        .ACT_MAX        (`ARCH_ACT_MAX),
        .W_MEM_FILE     (`L1_W_FILE),
        .B_MEM_FILE     (`L1_B_FILE)
    ) u_layer1 (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (start),
        .in_vec   (in_vec),
        .skip_vec (dummy_skip_l1),
        .out_u8   (l1_u8),
        .out_i16  (l1_i16),
        .busy     (l1_busy),
        .done     (l1_done)
    );

    // ---- CAPA 2 (siempre presente: salida en A3/A4, oculta en el resto; skip en A9) ----
    generate
        if (L2_HAS_SKIP) begin : g_l2_skip
            mlp_layer_mac #(
                .IN_DIM         (L2_IN_DIM),
                .OUT_DIM        (L2_OUT_DIM),
                .PARALLEL_P     (ARCH_PARALLEL_P),
                .IS_FIRST_LAYER (1'b0),
                .IS_OUTPUT      (L2_IS_OUTPUT),
                .M0_VAL         (L2_M0),
                .SHIFT_VAL      (L2_SHIFT),
                .HAS_SKIP       (1'b1),
                .M0_SKIP        (L2_M0_SKIP),
                .SHIFT_SKIP     (L2_SHIFT_SKIP),
                .ACT_MAX        (`ARCH_ACT_MAX),
                .W_MEM_FILE     (`L2_W_FILE),
                .B_MEM_FILE     (`L2_B_FILE)
            ) u_layer2 (
                .clk      (clk),
                .rst_n    (rst_n),
                .start    (l1_done),
                .in_vec   (l1_u8),
                .skip_vec (l1_u8),
                .out_u8   (l2_u8),
                .out_i16  (l2_i16),
                .busy     (l2_busy),
                .done     (l2_done)
            );
        end else begin : g_l2_plain
            mlp_layer_mac #(
                .IN_DIM         (L2_IN_DIM),
                .OUT_DIM        (L2_OUT_DIM),
                .PARALLEL_P     (ARCH_PARALLEL_P),
                .IS_FIRST_LAYER (1'b0),
                .IS_OUTPUT      (L2_IS_OUTPUT),
                .M0_VAL         (L2_M0),
                .SHIFT_VAL      (L2_SHIFT),
                .HAS_SKIP       (1'b0),
                .ACT_MAX        (`ARCH_ACT_MAX),
                .W_MEM_FILE     (`L2_W_FILE),
                .B_MEM_FILE     (`L2_B_FILE)
            ) u_layer2 (
                .clk      (clk),
                .rst_n    (rst_n),
                .start    (l1_done),
                .in_vec   (l1_u8),
                .skip_vec (dummy_skip_l2),
                .out_u8   (l2_u8),
                .out_i16  (l2_i16),
                .busy     (l2_busy),
                .done     (l2_done)
            );
        end
    endgenerate

    // ---- CAPA 3 (presente si NUM_LAYERS >= 3: A1, A2, A5, A6, A7, A8, A9, A10) ----
    generate
        if (NUM_LAYERS >= 3) begin : g_layer3
            mlp_layer_mac #(
                .IN_DIM         (L3_IN_DIM),
                .OUT_DIM        (L3_OUT_DIM),
                .PARALLEL_P     (ARCH_PARALLEL_P),
                .IS_FIRST_LAYER (1'b0),
                .IS_OUTPUT      (L3_IS_OUTPUT),
                .M0_VAL         (L3_M0),
                .SHIFT_VAL      (L3_SHIFT),
                .HAS_SKIP       (1'b0),
                .ACT_MAX        (`ARCH_ACT_MAX),
                .W_MEM_FILE     (`L3_W_FILE),
                .B_MEM_FILE     (`L3_B_FILE)
            ) u_layer3 (
                .clk      (clk),
                .rst_n    (rst_n),
                .start    (l2_done),
                .in_vec   (l2_u8),
                .skip_vec (dummy_skip_l3),
                .out_u8   (l3_u8),
                .out_i16  (l3_i16),
                .busy     (l3_busy),
                .done     (l3_done)
            );
        end else begin : g_no_layer3
            assign l3_busy = 1'b0;
            assign l3_done = 1'b0;
        end
    endgenerate

    // ---- CAPA 4 (presente si NUM_LAYERS >= 4: A7, A8, A10) ----
    generate
        if (NUM_LAYERS >= 4) begin : g_layer4
            mlp_layer_mac #(
                .IN_DIM         (L4_IN_DIM),
                .OUT_DIM        (L4_OUT_DIM),
                .PARALLEL_P     (ARCH_PARALLEL_P),
                .IS_FIRST_LAYER (1'b0),
                .IS_OUTPUT      (L4_IS_OUTPUT),
                .M0_VAL         (L4_M0),
                .SHIFT_VAL      (L4_SHIFT),
                .HAS_SKIP       (1'b0),
                .ACT_MAX        (`ARCH_ACT_MAX),
                .W_MEM_FILE     (`L4_W_FILE),
                .B_MEM_FILE     (`L4_B_FILE)
            ) u_layer4 (
                .clk      (clk),
                .rst_n    (rst_n),
                .start    (l3_done),
                .in_vec   (l3_u8),
                .skip_vec (dummy_skip_l4),
                .out_u8   (l4_u8),
                .out_i16  (l4_i16),
                .busy     (l4_busy),
                .done     (l4_done)
            );
        end else begin : g_no_layer4
            assign l4_busy = 1'b0;
            assign l4_done = 1'b0;
        end
    endgenerate

    // ---- CAPA 5 (presente si NUM_LAYERS == 5: A8) ----
    generate
        if (NUM_LAYERS >= 5) begin : g_layer5
            mlp_layer_mac #(
                .IN_DIM         (L5_IN_DIM),
                .OUT_DIM        (L5_OUT_DIM),
                .PARALLEL_P     (ARCH_PARALLEL_P),
                .IS_FIRST_LAYER (1'b0),
                .IS_OUTPUT      (L5_IS_OUTPUT),
                .M0_VAL         (L5_M0),
                .SHIFT_VAL      (L5_SHIFT),
                .HAS_SKIP       (1'b0),
                .ACT_MAX        (`ARCH_ACT_MAX),
                .W_MEM_FILE     (`L5_W_FILE),
                .B_MEM_FILE     (`L5_B_FILE)
            ) u_layer5 (
                .clk      (clk),
                .rst_n    (rst_n),
                .start    (l4_done),
                .in_vec   (l4_u8),
                .skip_vec (dummy_skip_l5),
                .out_u8   (l5_u8),
                .out_i16  (l5_i16),
                .busy     (l5_busy),
                .done     (l5_done)
            );
        end else begin : g_no_layer5
            assign l5_busy = 1'b0;
            assign l5_done = 1'b0;
        end
    endgenerate

    // ---- Multiplexor estático en compilación para salida final ----
    generate
        if (NUM_LAYERS == 2) begin : g_out2
            assign out_tau = l2_i16;
            assign done    = l2_done;
        end else if (NUM_LAYERS == 3) begin : g_out3
            assign out_tau = l3_i16;
            assign done    = l3_done;
        end else if (NUM_LAYERS == 4) begin : g_out4
            assign out_tau = l4_i16;
            assign done    = l4_done;
        end else begin : g_out5
            assign out_tau = l5_i16;
            assign done    = l5_done;
        end
    endgenerate

    assign busy = l1_busy | l2_busy | l3_busy | l4_busy | l5_busy;

endmodule
