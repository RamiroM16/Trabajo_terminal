#!/usr/bin/env bash
# ==============================================================================
# Barrido Energético Nivel 1 en la PC del Laboratorio (Intel RAPL, SIN mover el brazo)
# Compara bajo el MISMO gobernador `performance` y MISMA P_idle:
#   1. Control Tradicional COMPLETO (`libfranka::Model::mass + coriolis + PD`)
#   2. ANN FP32 Pura (OE2)
#   3. QNN INT8 v3 (0 LSB)
#   4. QNN INT6 v3 (0 LSB)
#   5. QNN INT4 v3 (0 LSB)
#
# Uso desde `franka_fpga_ws/cpp_libfranka/build/`:
#   sudo bash ../run_lab_energy_sweep.sh 172.16.0.2
#
# Si no estás conectado al Panda, omite la IP (medirá fallback algebraico + redes).
# ==============================================================================
set -euo pipefail

ROBOT_IP="${1:-}"
ITERS="${2:-500000}"
OUT_FULL="lab_energy_nivel1_completo.csv"
OUT_WIDE="lab_cpu_microbench_v3_full.csv"
ARCHS=(A1 A2 A3 A4 A9 A10)

if [ ! -x "./energy_microbench" ]; then
  echo "[ERROR] Ejecuta este script desde cpp_libfranka/build/ tras compilar (cmake .. && make -j\$(nproc))."
  exit 1
fi

# Fijar gobernador de CPU en performance para reproducibilidad energética estricta
if ls /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor >/dev/null 2>&1; then
  echo performance | tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor >/dev/null || true
  echo "[CPU] Gobernador fijado en: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo desconocido)"
fi

rm -f "$OUT_FULL" "$OUT_WIDE"

ROBOT_ARGS=()
if [ -n "$ROBOT_IP" ]; then
  ROBOT_ARGS=(--robot-ip "$ROBOT_IP")
  echo "[INFO] Midiendo Control Tradicional COMPLETO (libfranka::Model::mass + coriolis + PD) en $ROBOT_IP (solo lectura, 0 movimiento)."
else
  echo "[AVISO] Sin IP de robot: midiendo solo núcleo algebraico de 140 FLOPs + redes."
fi

for a in "${ARCHS[@]}"; do
  echo ""
  echo "========================================================================"
  echo "  ARQUITECTURA: $a (iters=$ITERS)"
  echo "========================================================================"
  ./energy_microbench \
    --arch-dir "../../fpga/generated_real_v3/${a}" \
    --int6-dir "../../fpga/generated_real_v3_int6/${a}" \
    --int4-dir "../../fpga/generated_real_v3_int4/${a}" \
    "${ROBOT_ARGS[@]}" \
    --iters "$ITERS" \
    --idle-sec 5 \
    --csv "$OUT_WIDE" \
    --full-csv "$OUT_FULL"
done

echo ""
echo "[EXITO] Barrido energético Nivel 1 completado."
echo "  Tabla maestra (Tradicional Completo vs FP32 vs INT8 vs INT6 vs INT4): $(pwd)/${OUT_FULL}"
echo "  Tabla ancha compatible                                               : $(pwd)/${OUT_WIDE}"
