#!/usr/bin/env bash
# ==============================================================================
# Pipeline completo para el 2.o nivel de cuantización: QAT Integer-Only INT6
# (W6 / A6 / X6 con holgura 2.5x en canales de error e/de, bit-exacto 0 LSB).
#
# Cumple textualmente OE3/OE4/OE5 de TT1/TT2 ("al menos dos niveles de precisión
# distintos: INT6 e INT8", comparados contra Tradicional OE1 y ANN FP32 OE2).
#
# Uso en la PC de escritorio (RTX 4070 Ti) tras `git pull`:
#   bash franka_fpga_ws/run_int6_desktop_pipeline.sh
#
# Opcional: para entrenar también INT4 después, pasar PRECISION=4:
#   PRECISION=4 bash franka_fpga_ws/run_int6_desktop_pipeline.sh
# ==============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

PRECISION="${PRECISION:-6}"
TAG="int${PRECISION}"
PYTHON_BIN="${PYTHON_BIN:-franka_fpga_ws/.venv/bin/python}"
if [ ! -x "$PYTHON_BIN" ]; then
  PYTHON_BIN="python3"
fi

DATASET="franka_fpga_ws/data/panda_real_18min_v2.npz"
RES_DIR="franka_fpga_ws/ml_qat/results_real_v3_${TAG}"
GEN_DIR="franka_fpga_ws/fpga/generated_real_v3_${TAG}"
ARCHS=(A1 A2 A3 A4 A9 A10)

echo "========================================================================"
echo "  PIPELINE QAT INTEGER-ONLY INT${PRECISION} (W${PRECISION}/A${PRECISION}/X${PRECISION}, headroom=2.5x)"
echo "  Python  : ${PYTHON_BIN}"
echo "  Dataset : ${DATASET}"
echo "  Out ML  : ${RES_DIR}"
echo "  Out RTL : ${GEN_DIR}"
echo "========================================================================"

if [ ! -f "$DATASET" ]; then
  echo "[ERROR] No se encontró el dataset físico real: $DATASET"
  echo "        Si solo tienes el CSV, genera el .npz primero con:"
  echo "        $PYTHON_BIN franka_fpga_ws/ml_qat/csv_to_dataset_npz.py --csv franka_fpga_ws/data/panda_real_18min_v2.csv --out $DATASET"
  exit 1
fi

echo ""
echo "[1/4] Entrenando QAT Integer-Only INT${PRECISION} (A1-A10, 60 ép FP32 + 40 ép QAT)..."
"$PYTHON_BIN" franka_fpga_ws/ml_qat/train_pareto_and_sufficiency.py \
  --dataset "$DATASET" \
  --skip-closed-loop \
  --skip-sufficiency \
  --out-dir "$RES_DIR" \
  --fp32-epochs 60 \
  --qat-epochs 40 \
  --batch-size 4096 \
  --error-headroom 2.5 \
  --weight-bits "$PRECISION" \
  --act-bits "$PRECISION" \
  --input-bits "$PRECISION" \
  --seed 101

echo ""
echo "[2/4] Exportando artefactos .mem / arch_params.svh / input_scaler.txt y verificando RTL 0 LSB..."
if command -v verilator >/dev/null 2>&1 || [ -x "franka_fpga_ws/.tools/oss-cad-suite/bin/verilator" ]; then
  "$PYTHON_BIN" franka_fpga_ws/fpga/run_all_rtl_verification.py \
    --archs "${ARCHS[@]}" \
    --artifacts-dir "${RES_DIR}/artifacts" \
    --dataset "$DATASET" \
    --out-root "$GEN_DIR" \
    --parallel-p 16 \
    --n-vectors 1000
else
  echo "[AVISO] Verilator no encontrado; ejecutando solo exportación (export_to_fpga.py)..."
  "$PYTHON_BIN" franka_fpga_ws/fpga/export_to_fpga.py \
    --archs "${ARCHS[@]}" \
    --artifacts-dir "${RES_DIR}/artifacts" \
    --dataset "$DATASET" \
    --out-root "$GEN_DIR" \
    --parallel-p 16 \
    --n-vectors 1000
fi

echo ""
echo "[3/4] Exportando también fp32_model.bin (compatibilidad con energy_microbench)..."
if [ -f "franka_fpga_ws/fpga/export_fp32_to_cpp.py" ]; then
  "$PYTHON_BIN" franka_fpga_ws/fpga/export_fp32_to_cpp.py \
    --archs "${ARCHS[@]}" \
    --artifacts-dir "${RES_DIR}/artifacts" \
    --dataset "$DATASET" \
    --out-root "$GEN_DIR" \
    --n-vectors 1000
fi

echo ""
echo "[4/4] Compilando cpp_libfranka y corriendo auto-verificación C++ 0 LSB en las 6 redes..."
mkdir -p franka_fpga_ws/cpp_libfranka/build
(
  cd franka_fpga_ws/cpp_libfranka/build
  cmake ..
  make -j"$(nproc)"
  ./test_offline_logic
  for A in "${ARCHS[@]}"; do
    ./nn_udp_server --mode "${TAG}" --arch-dir "${ROOT_DIR}/${GEN_DIR}/${A}" --self-test
  done
)

echo ""
echo "========================================================================"
echo "  [EXITO] Pipeline INT${PRECISION} completado y verificado 0 LSB."
echo "  Resumen Pareto : ${RES_DIR}/pareto_10_architectures.csv"
echo "  Artefactos lab : ${GEN_DIR}/{A1,A2,A3,A4,A9,A10}/"
echo ""
echo "  Siguiente paso en el laboratorio (NUC + Franka Panda):"
echo "    1) git pull y recompilar cpp_libfranka/build (make -j\$(nproc))"
echo "    2) Terminal 1 (RT): sudo chrt -f 50 ./nn_udp_server --mode ${TAG} --arch-dir ../../fpga/generated_real_v3_${TAG}/A4 --port 5005"
echo "    3) Terminal 2:      ./panda_controller 172.16.0.2 FPGA_CONTROL --duration 120 --seed 999 --fpga-ip 127.0.0.1 --scaler ../../fpga/generated_real_v3_${TAG}/A4/input_scaler.txt --out bench_${TAG}_cpu_A4_s999_v3.csv"
echo "========================================================================"
