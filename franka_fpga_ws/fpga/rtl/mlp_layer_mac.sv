// =============================================================================
// mlp_layer_mac.sv — Motor MAC parametrizable 100% entero para Terasic DE25-Nano
// (Altera Agilex 5 SoC — DSPs 18x19 + BRAM M20K vía $readmemh)
//
// Características hardware:
//   - Lee PARALLEL_P pesos int8 en paralelo desde una ROM ancha (BRAM M20K).
//   - Soporta entrada con signo int8 (IS_FIRST_LAYER=1) o sin signo uint8 (post-ReLU).
//   - Acumulador exacto en int32 pre-cargado con sesgo int32 de BRAM.
//   - Re-escalado sin punto flotante bit-exacto respecto a Python quant_ops.py:
//       ((acc * M0) + (1 <<< (SHIFT - 1))) >>> SHIFT
//   - Soporta atajo residual entero opcional (HAS_SKIP=1, Arquitectura A9 ResMLP).
//   - Salida uint8 [0..255] en capas ocultas (post-ReLU) o int16 [-32767..32767]
//     en capa final (IS_OUTPUT=1, sin ReLU, 1 LSB = 1/256 Nm, 0 == 0.0 Nm).
// =============================================================================

`timescale 1ns/1ps

module mlp_layer_mac #(
    parameter int    IN_DIM         = 35,
    parameter int    OUT_DIM        = 32,
    parameter int    PARALLEL_P     = 16,
    parameter bit    IS_FIRST_LAYER = 1'b1,
    parameter bit    IS_OUTPUT      = 1'b0,
    parameter int    M0_VAL         = 16384,
    parameter int    SHIFT_VAL      = 16,
    parameter bit    HAS_SKIP       = 1'b0,
    parameter int    M0_SKIP        = 0,
    parameter int    SHIFT_SKIP     = 1,
    parameter int    ACT_MAX        = 255,
    parameter string W_MEM_FILE     = "",
    parameter string B_MEM_FILE     = ""
) (
    input  logic                              clk,
    input  logic                              rst_n,
    input  logic                              start,
    input  logic [7:0]                        in_vec   [0:IN_DIM-1],
    input  logic [7:0]                        skip_vec [0:OUT_DIM-1],
    output logic [7:0]                        out_u8   [0:OUT_DIM-1],
    output logic signed [15:0]                out_i16  [0:OUT_DIM-1],
    output logic                              busy,
    output logic                              done
);

    localparam int N_CHUNKS    = (IN_DIM + PARALLEL_P - 1) / PARALLEL_P;
    localparam int W_ROM_DEPTH = OUT_DIM * N_CHUNKS;
    localparam int W_WORD_BITS = PARALLEL_P * 8;
    localparam int J_BITS      = (OUT_DIM > 1)  ? $clog2(OUT_DIM)  : 1;
    localparam int C_BITS      = (N_CHUNKS > 1) ? $clog2(N_CHUNKS) : 1;
    localparam int ADDR_BITS   = (W_ROM_DEPTH > 1) ? $clog2(W_ROM_DEPTH) : 1;

    // -------------------------------------------------------------------------
    // Memorias ROM inicializadas en BRAM M20K por Quartus Prime Pro ($readmemh)
    // -------------------------------------------------------------------------
    (* romstyle = "M20K" *) logic [W_WORD_BITS-1:0] w_rom [0:W_ROM_DEPTH-1];
    (* romstyle = "M20K" *) logic signed [31:0]     b_rom [0:OUT_DIM-1];

    initial begin
        if (W_MEM_FILE != "") $readmemh(W_MEM_FILE, w_rom);
        if (B_MEM_FILE != "") $readmemh(B_MEM_FILE, b_rom);
    end

    // -------------------------------------------------------------------------
    // FSM de ejecución determinista por neurona de salida y bloque de P entradas
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_LOAD     = 3'd1,
        ST_MAC      = 3'd2,
        ST_RESCALE  = 3'd3,
        ST_DONE     = 3'd4
    } state_t;

    state_t state;

    logic [J_BITS-1:0]    j_idx;
    logic [C_BITS-1:0]    c_idx;
    logic [ADDR_BITS-1:0] rom_addr;

    // Registros de pipeline de lectura BRAM (1 ciclo de latencia síncrona)
    logic [W_WORD_BITS-1:0] w_word_reg;
    logic signed [31:0]     b_reg;
    logic signed [31:0]     acc_reg;

    // Suma combinacional de los P multiplicadores en paralelo (int8 * int9 -> int17)
    logic signed [31:0] mac_chunk_sum;
    always_comb begin
        mac_chunk_sum = 32'sd0;
        for (int p = 0; p < PARALLEL_P; p++) begin
            int idx_in;
            logic signed [7:0]  w_lane;
            logic [7:0]         x_raw;
            logic signed [8:0]  x_ext;
            logic signed [16:0] prod_lane;

            idx_in = int'(c_idx) * PARALLEL_P + p;
            w_lane = signed'(w_word_reg[p*8 +: 8]);
            x_raw  = (idx_in < IN_DIM) ? in_vec[idx_in] : 8'd0;
            x_ext  = IS_FIRST_LAYER ? {x_raw[7], x_raw} : {1'b0, x_raw};
            prod_lane = w_lane * x_ext;
            mac_chunk_sum = mac_chunk_sum + {{15{prod_lane[16]}}, prod_lane};
        end
    end

    // -------------------------------------------------------------------------
    // Etapa combinacional de ReLU + re-escalado entero puro + saturación
    // Coincidencia exacta 0 LSB con quant_ops.py::arshift_round_int64()
    // -------------------------------------------------------------------------
    logic [7:0]         rescaled_u8;
    logic signed [15:0] rescaled_i16;

    always_comb begin
        logic signed [63:0] acc_pre;
        logic signed [63:0] m0_s64;
        logic signed [63:0] prod_main;
        logic signed [63:0] half_main;
        logic signed [63:0] shifted_main;
        logic signed [63:0] total_val;

        m0_s64 = {32'd0, M0_VAL[31:0]};

        if (IS_OUTPUT) begin
            acc_pre = {{32{acc_reg[31]}}, acc_reg};
        end else begin
            acc_pre = (acc_reg < 32'sd0) ? 64'sd0 : {{32{acc_reg[31]}}, acc_reg};
        end

        prod_main = acc_pre * m0_s64;
        if (SHIFT_VAL > 0) begin
            half_main    = 64'sd1 <<< (SHIFT_VAL - 1);
            shifted_main = (prod_main + half_main) >>> SHIFT_VAL;
        end else begin
            shifted_main = prod_main;
        end

        if (HAS_SKIP && !IS_OUTPUT) begin
            logic signed [63:0] skip_s64;
            logic signed [63:0] m0_sk_s64;
            logic signed [63:0] prod_sk;
            logic signed [63:0] half_sk;
            logic signed [63:0] shifted_sk;

            skip_s64  = {56'd0, skip_vec[j_idx]};
            m0_sk_s64 = {32'd0, M0_SKIP[31:0]};
            prod_sk   = skip_s64 * m0_sk_s64;
            if (SHIFT_SKIP > 0) begin
                half_sk    = 64'sd1 <<< (SHIFT_SKIP - 1);
                shifted_sk = (prod_sk + half_sk) >>> SHIFT_SKIP;
            end else begin
                shifted_sk = prod_sk;
            end
            total_val = shifted_main + shifted_sk;
        end else begin
            total_val = shifted_main;
        end

        // Saturación sin signo [0, ACT_MAX] para capas ocultas (255=UINT8, 63=UINT6, 15=UINT4)
        if (total_val < 64'sd0) begin
            rescaled_u8 = 8'd0;
        end else if (total_val > 64'(ACT_MAX)) begin
            rescaled_u8 = ACT_MAX[7:0];
        end else begin
            rescaled_u8 = total_val[7:0];
        end

        // Saturación simétrica int16 [-32767, +32767] para capa de salida
        if (total_val < -64'sd32767) begin
            rescaled_i16 = -16'sd32767;
        end else if (total_val > 64'sd32767) begin
            rescaled_i16 = 16'sd32767;
        end else begin
            rescaled_i16 = total_val[15:0];
        end
    end

    // Próxima neurona y dirección base precalculadas combinacionalmente (cero warnings en síntesis)
    logic [J_BITS-1:0]    next_j_comb;
    logic [ADDR_BITS-1:0] next_base_addr_comb;
    assign next_j_comb         = j_idx + J_BITS'(1);
    assign next_base_addr_comb = ADDR_BITS'(int'(next_j_comb) * N_CHUNKS);

    // -------------------------------------------------------------------------
    // Lógica secuencial principal
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            j_idx      <= '0;
            c_idx      <= '0;
            rom_addr   <= '0;
            w_word_reg <= '0;
            b_reg      <= '0;
            acc_reg    <= '0;
            done       <= 1'b0;
            for (int k = 0; k < OUT_DIM; k++) begin
                out_u8[k]  <= 8'd0;
                out_i16[k] <= 16'sd0;
            end
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        j_idx      <= '0;
                        c_idx      <= '0;
                        rom_addr   <= '0;
                        w_word_reg <= w_rom[0];
                        b_reg      <= b_rom[0];
                        state      <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    // Precargar el acumulador con el sesgo b_q[j] y preparar la lectura del siguiente chunk
                    acc_reg <= b_reg;
                    if (N_CHUNKS > 1) begin
                        rom_addr <= rom_addr + ADDR_BITS'(1);
                    end
                    state <= ST_MAC;
                end

                ST_MAC: begin
                    acc_reg <= acc_reg + mac_chunk_sum;
                    if (int'(c_idx) == N_CHUNKS - 1) begin
                        state <= ST_RESCALE;
                    end else begin
                        c_idx      <= c_idx + C_BITS'(1);
                        w_word_reg <= w_rom[rom_addr];
                        if (int'(c_idx) + 1 < N_CHUNKS - 1) begin
                            rom_addr <= rom_addr + ADDR_BITS'(1);
                        end
                    end
                end

                ST_RESCALE: begin
                    if (IS_OUTPUT) begin
                        out_i16[j_idx] <= rescaled_i16;
                    end else begin
                        out_u8[j_idx] <= rescaled_u8;
                    end

                    if (int'(j_idx) == OUT_DIM - 1) begin
                        state <= ST_DONE;
                    end else begin
                        j_idx          <= next_j_comb;
                        c_idx          <= '0;
                        rom_addr       <= next_base_addr_comb;
                        w_word_reg     <= w_rom[next_base_addr_comb];
                        b_reg          <= b_rom[next_j_comb];
                        state          <= ST_LOAD;
                    end
                end

                ST_DONE: begin
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    assign busy = (state != ST_IDLE);

endmodule
