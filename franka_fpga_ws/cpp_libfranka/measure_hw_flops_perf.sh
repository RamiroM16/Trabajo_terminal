#!/usr/bin/env bash
# Medición directa en contadores hardware PMU de Linux (`perf stat`) de:
#   - Instrucciones de punto flotante retiradas (FP32 y FP64, escalares y AVX/SSE)
#   - Instrucciones totales, ciclos de CPU y energía Intel RAPL (power/energy-pkg/)
# comparando de forma aislada: Tradicional (`classic`) vs. ANN FP32 (`fp32`) vs. QNN INT8 (`int8`).
#
# Uso desde `franka_fpga_ws/cpp_libfranka/build/`:
#   sudo bash ../measure_hw_flops_perf.sh A4 500000
#
# También puedes envolver `./panda_controller` en físico (para medir los FLOPs reales
# incluyendo `libfranka::Model::mass()/coriolis()`):
#   sudo perf stat -e instructions,cycles,fp_arith_inst_retired.scalar_double,fp_arith_inst_retired.128b_packed_double,fp_arith_inst_retired.256b_packed_double \
#       ./panda_controller 172.16.0.2 CLASSIC_COLLECT --duration 120 --excitation 0.0 --seed 999 --out bench_classic_s999.csv

set -euo pipefail

ARCH="${1:-A4}"
ITERS="${2:-500000}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARCH_DIR="${SCRIPT_DIR}/../fpga/generated_real_v2/${ARCH}"
BENCH_BIN="${SCRIPT_DIR}/build/energy_microbench"
OUT_LOG="hw_flops_perf_${ARCH}.txt"

if [[ ! -x "${BENCH_BIN}" ]]; then
  echo "[ERROR] No se encontro ${BENCH_BIN}. Compila primero en cpp_libfranka/build/."
  exit 1
fi

if ! command -v perf >/dev/null 2>&1; then
  echo "[ERROR] 'perf' no esta instalado. En Ubuntu instala: sudo apt-get install linux-tools-common linux-tools-$(uname -r)"
  exit 1
fi

# Detectar automáticamente los eventos hardware de punto flotante y RAPL soportados por esta CPU
CAND_EVENTS=(
  "cycles"
  "instructions"
  "fp_arith_inst_retired.scalar_single"
  "fp_arith_inst_retired.scalar_double"
  "fp_arith_inst_retired.128b_packed_single"
  "fp_arith_inst_retired.256b_packed_single"
  "fp_arith_inst_retired.128b_packed_double"
  "fp_arith_inst_retired.256b_packed_double"
  "power/energy-pkg/"
)

VALID_EVENTS=()
PERF_LIST="$(perf list 2>/dev/null || true)"
for ev in "${CAND_EVENTS[@]}"; do
  if [[ "$ev" == "cycles" || "$ev" == "instructions" ]] || echo "${PERF_LIST}" | grep -q "${ev}"; then
    VALID_EVENTS+=("${ev}")
  fi
done

EVENT_CSV="$(IFS=,; echo "${VALID_EVENTS[*]}")"
echo "=== Medicion Hardware PMU (perf stat) — Arquitectura ${ARCH} (${ITERS} iteraciones) ===" | tee "${OUT_LOG}"
echo "CPU: $(lscpu | grep -m1 'Model name' || uname -m)" | tee -a "${OUT_LOG}"
echo "Eventos PMU activos: ${EVENT_CSV}" | tee -a "${OUT_LOG}"
echo "" | tee -a "${OUT_LOG}"

for mode in classic fp32 int8; do
  echo "----------------------------------------------------------------------" | tee -a "${OUT_LOG}"
  echo "[MODO: ${mode}] (${ITERS} inferencias aisladas)" | tee -a "${OUT_LOG}"
  echo "----------------------------------------------------------------------" | tee -a "${OUT_LOG}"
  perf stat -e "${EVENT_CSV}" \
    "${BENCH_BIN}" --arch-dir "${ARCH_DIR}" --iters "${ITERS}" --idle-sec 0 --only "${mode}" \
    2>&1 | tee -a "${OUT_LOG}"
  echo "" | tee -a "${OUT_LOG}"
done

echo "Reporte hardware PMU guardado en: $(pwd)/${OUT_LOG}"
