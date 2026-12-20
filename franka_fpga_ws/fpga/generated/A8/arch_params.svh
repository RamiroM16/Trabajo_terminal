// Generado automáticamente por export_to_fpga.py para arquitectura A8
// Aritmética 100% entera: entrada int8, pesos int8, post-ReLU uint8, salida int16 (1 LSB = 1/256 Nm)
`ifndef ARCH_PARAMS_SVH
`define ARCH_PARAMS_SVH

localparam int ARCH_PARALLEL_P = 16;
localparam int NUM_LAYERS = 5;
localparam int INPUT_DIM  = 35;
localparam int OUTPUT_DIM = 7;

localparam int L1_IN_DIM     = 35;
localparam int L1_OUT_DIM    = 128;
localparam int L1_M0         = 19357;
localparam int L1_SHIFT      = 21;
localparam bit L1_IS_OUTPUT  = 0;
localparam bit L1_HAS_SKIP   = 0;
localparam int L1_M0_SKIP    = 0;
localparam int L1_SHIFT_SKIP = 1;
`define L1_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc1_w.mem"
`define L1_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc1_b.mem"

localparam int L2_IN_DIM     = 128;
localparam int L2_OUT_DIM    = 128;
localparam int L2_M0         = 17564;
localparam int L2_SHIFT      = 21;
localparam bit L2_IS_OUTPUT  = 0;
localparam bit L2_HAS_SKIP   = 0;
localparam int L2_M0_SKIP    = 0;
localparam int L2_SHIFT_SKIP = 1;
`define L2_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc2_w.mem"
`define L2_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc2_b.mem"

localparam int L3_IN_DIM     = 128;
localparam int L3_OUT_DIM    = 64;
localparam int L3_M0         = 29498;
localparam int L3_SHIFT      = 23;
localparam bit L3_IS_OUTPUT  = 0;
localparam bit L3_HAS_SKIP   = 0;
localparam int L3_M0_SKIP    = 0;
localparam int L3_SHIFT_SKIP = 1;
`define L3_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc3_w.mem"
`define L3_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc3_b.mem"

localparam int L4_IN_DIM     = 64;
localparam int L4_OUT_DIM    = 32;
localparam int L4_M0         = 25414;
localparam int L4_SHIFT      = 24;
localparam bit L4_IS_OUTPUT  = 0;
localparam bit L4_HAS_SKIP   = 0;
localparam int L4_M0_SKIP    = 0;
localparam int L4_SHIFT_SKIP = 1;
`define L4_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc4_w.mem"
`define L4_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc4_b.mem"

localparam int L5_IN_DIM     = 32;
localparam int L5_OUT_DIM    = 7;
localparam int L5_M0         = 16625;
localparam int L5_SHIFT      = 20;
localparam bit L5_IS_OUTPUT  = 1;
localparam bit L5_HAS_SKIP   = 0;
localparam int L5_M0_SKIP    = 0;
localparam int L5_SHIFT_SKIP = 1;
`define L5_W_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc5_w.mem"
`define L5_B_FILE "/home/ramiro/.gemini/antigravity/worktrees/Trabajo_terminal/analyze_current_project/franka_fpga_ws/fpga/generated/A8/fc5_b.mem"

`endif // ARCH_PARAMS_SVH
