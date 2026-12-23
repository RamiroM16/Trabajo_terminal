// Generado automáticamente por export_to_fpga.py para arquitectura A9
// Aritmética 100% entera: entrada int8, pesos int8, post-ReLU uint8, salida int16 (1 LSB = 1/256 Nm)
`ifndef ARCH_PARAMS_SVH
`define ARCH_PARAMS_SVH

localparam int ARCH_PARALLEL_P = 16;
localparam int NUM_LAYERS = 3;
localparam int INPUT_DIM  = 35;
localparam int OUTPUT_DIM = 7;

localparam int L1_IN_DIM     = 35;
localparam int L1_OUT_DIM    = 128;
localparam int L1_M0         = 30257;
localparam int L1_SHIFT      = 21;
localparam bit L1_IS_OUTPUT  = 0;
localparam bit L1_HAS_SKIP   = 0;
localparam int L1_M0_SKIP    = 0;
localparam int L1_SHIFT_SKIP = 1;
`define L1_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc1_w.mem"
`define L1_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc1_b.mem"

localparam int L2_IN_DIM     = 128;
localparam int L2_OUT_DIM    = 128;
localparam int L2_M0         = 20364;
localparam int L2_SHIFT      = 23;
localparam bit L2_IS_OUTPUT  = 0;
localparam bit L2_HAS_SKIP   = 1;
localparam int L2_M0_SKIP    = 28501;
localparam int L2_SHIFT_SKIP = 16;
`define L2_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc2_w.mem"
`define L2_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc2_b.mem"

localparam int L3_IN_DIM     = 128;
localparam int L3_OUT_DIM    = 7;
localparam int L3_M0         = 32629;
localparam int L3_SHIFT      = 22;
localparam bit L3_IS_OUTPUT  = 1;
localparam bit L3_HAS_SKIP   = 0;
localparam int L3_M0_SKIP    = 0;
localparam int L3_SHIFT_SKIP = 1;
`define L3_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc3_w.mem"
`define L3_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated_real_v3/A9/fc3_b.mem"

localparam int L4_IN_DIM     = 1;
localparam int L4_OUT_DIM    = 1;
localparam int L4_M0         = 0;
localparam int L4_SHIFT      = 1;
localparam bit L4_IS_OUTPUT  = 0;
localparam bit L4_HAS_SKIP   = 0;
localparam int L4_M0_SKIP    = 0;
localparam int L4_SHIFT_SKIP = 1;
`define L4_W_FILE ""
`define L4_B_FILE ""

localparam int L5_IN_DIM     = 1;
localparam int L5_OUT_DIM    = 1;
localparam int L5_M0         = 0;
localparam int L5_SHIFT      = 1;
localparam bit L5_IS_OUTPUT  = 0;
localparam bit L5_HAS_SKIP   = 0;
localparam int L5_M0_SKIP    = 0;
localparam int L5_SHIFT_SKIP = 1;
`define L5_W_FILE ""
`define L5_B_FILE ""

`endif // ARCH_PARAMS_SVH
