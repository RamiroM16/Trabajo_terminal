// =============================================================================
// tb_panda_mlp.sv — Testbench automático de verificación BIT-EXACT (0 LSB)
//
// Verifica el módulo completo `panda_mlp_avalon_mm` (incluyendo `panda_mlp_core`,
// registros Avalon-MM, BRAM $readmemh, acumulador int32, ReLU, re-escalado entero
// y atajo residual de A9) contra 1,000 vectores reales de Test generados en Python.
//
// Criterio de aprobación: MAX_ABS_ERR == 0 LSB en los 1,000 x 7 = 7,000 pares.
// =============================================================================

`timescale 1ns/1ps
`include "arch_params.svh"

module tb_panda_mlp;

    localparam int N_VECTORS = 1000;

    logic        clk;
    logic        rst_n;
    logic [4:0]  avs_address;
    logic        avs_write;
    logic [31:0] avs_writedata;
    logic        avs_read;
    logic [31:0] avs_readdata;

    panda_mlp_avalon_mm dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .avs_address   (avs_address),
        .avs_write     (avs_write),
        .avs_writedata (avs_writedata),
        .avs_read      (avs_read),
        .avs_readdata  (avs_readdata)
    );

    // Reloj de 100 MHz (periodo 10 ns)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Vectores dorados cargados desde los archivos .mem del directorio de arquitectura
    logic [35*8-1:0]  vec_in_mem   [0:N_VECTORS-1];
    logic [7*16-1:0]  vec_gold_mem [0:N_VECTORS-1];

    task automatic avs_wr(input logic [4:0] addr, input logic [31:0] data);
        begin
            @(negedge clk);
            avs_address   = addr;
            avs_writedata = data;
            avs_write     = 1'b1;
            avs_read      = 1'b0;
            @(posedge clk);
            @(negedge clk);
            avs_write     = 1'b0;
        end
    endtask

    task automatic avs_rd(input logic [4:0] addr, output logic [31:0] data);
        begin
            @(negedge clk);
            avs_address = addr;
            avs_write   = 1'b0;
            avs_read    = 1'b1;
            @(posedge clk);
            #1;
            data        = avs_readdata;
            @(negedge clk);
            avs_read    = 1'b0;
        end
    endtask

    initial begin
        string in_file;
        string gold_file;
        int    errors;
        int    max_abs_err;
        int    measured_cycles;
        logic [31:0] status_word;
        logic [31:0] cyc_word;
        logic [31:0] out_w0, out_w1, out_w2, out_w3;

        if (!$value$plusargs("IN_FILE=%s", in_file)) begin
            in_file = "test_vectors_in.mem";
        end
        if (!$value$plusargs("GOLD_FILE=%s", gold_file)) begin
            gold_file = "test_vectors_gold.mem";
        end

        $readmemh(in_file, vec_in_mem);
        $readmemh(gold_file, vec_gold_mem);

        rst_n         = 1'b0;
        avs_address   = 5'd0;
        avs_write     = 1'b0;
        avs_writedata = 32'd0;
        avs_read      = 1'b0;
        errors        = 0;
        max_abs_err   = 0;
        measured_cycles = 0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        for (int v = 0; v < N_VECTORS; v++) begin
            logic [35*8-1:0] cur_in;
            logic [7*16-1:0] cur_gold;
            logic signed [15:0] rtl_tau [0:6];
            logic signed [15:0] gold_tau [0:6];
            int timeout_cnt;

            cur_in   = vec_in_mem[v];
            cur_gold = vec_gold_mem[v];

            // 1. Escribir 35 bytes empaquetados en 9 palabras de 32 bits (regs 0x02..0x0A)
            for (int w = 0; w < 9; w++) begin
                logic [31:0] word_val;
                word_val = 32'd0;
                for (int b = 0; b < 4; b++) begin
                    int idx_b;
                    idx_b = w * 4 + b;
                    if (idx_b < 35) begin
                        word_val[b*8 +: 8] = cur_in[idx_b*8 +: 8];
                    end
                end
                avs_wr(5'h02 + 5'(w), word_val);
            end

            // 2. Disparar inferencia (reg 0x00 bit 0 = 1)
            avs_wr(5'h00, 32'h0000_0001);

            // 3. Esperar done_sticky (bit 1 de reg 0x00)
            timeout_cnt = 0;
            status_word = 32'd0;
            while (!status_word[1] && timeout_cnt < 50000) begin
                avs_rd(5'h00, status_word);
                timeout_cnt++;
            end

            if (!status_word[1]) begin
                $display("[FAIL] Timeout esperando done en vector %0d", v);
                $fatal(1);
            end

            if (v == 0) begin
                avs_rd(5'h01, cyc_word);
                measured_cycles = int'(cyc_word);
            end

            // 4. Leer los 7 pares int16 (regs 0x10..0x13)
            avs_rd(5'h10, out_w0);
            avs_rd(5'h11, out_w1);
            avs_rd(5'h12, out_w2);
            avs_rd(5'h13, out_w3);

            rtl_tau[0] = signed'(out_w0[15:0]);
            rtl_tau[1] = signed'(out_w0[31:16]);
            rtl_tau[2] = signed'(out_w1[15:0]);
            rtl_tau[3] = signed'(out_w1[31:16]);
            rtl_tau[4] = signed'(out_w2[15:0]);
            rtl_tau[5] = signed'(out_w2[31:16]);
            rtl_tau[6] = signed'(out_w3[15:0]);

            for (int j = 0; j < 7; j++) begin
                int diff_abs;
                gold_tau[j] = signed'(cur_gold[j*16 +: 16]);
                diff_abs = (int'(rtl_tau[j]) >= int'(gold_tau[j]))
                         ? (int'(rtl_tau[j]) - int'(gold_tau[j]))
                         : (int'(gold_tau[j]) - int'(rtl_tau[j]));
                if (diff_abs > max_abs_err) max_abs_err = diff_abs;
                if (diff_abs != 0) begin
                    if (errors < 10) begin
                        $display("[MISMATCH] vec=%0d J%0d: RTL=%0d GOLD=%0d (diff=%0d LSB)",
                                 v, j + 1, rtl_tau[j], gold_tau[j], diff_abs);
                    end
                    errors++;
                end
            end
        end

        $display("====================================================================");
        $display("RESULTADO SIMULACION RTL (AVALON-MM + PANDA_MLP_CORE)");
        $display("  Vectores evaluados : %0d (%0d pares int16)", N_VECTORS, N_VECTORS * 7);
        $display("  Ciclos de reloj    : %0d ciclos (%.2f us @ 100 MHz)",
                 measured_cycles, real'(measured_cycles) / 100.0);
        $display("  Errores != 0 LSB   : %0d | Max Abs Error = %0d LSB", errors, max_abs_err);
        $display("====================================================================");

        if (errors == 0 && max_abs_err == 0) begin
            $display("PASS_BIT_EXACT_0_LSB");
            $finish;
        end else begin
            $display("FAIL_BIT_EXACT");
            $fatal(1);
        end
    end

endmodule
