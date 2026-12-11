#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace panda_ctrl {

using Vec7 = std::array<double, 7>;
using Vec35 = std::array<double, 35>;
using Mat7x7ColMajor = std::array<double, 49>;
using PoseColMajor = std::array<double, 16>;

// Frecuencia de control sincronizada a 1 kHz (Pipeline v3.0)
constexpr double kControlHz = 1000.0;
constexpr double kDt = 0.001;
constexpr double kMaxTorqueRate = 1000.0;  // 1.0 Nm por ciclo de 1 ms

// Límites mecánicos físicos oficiales del Franka Emika Panda [rad]
constexpr Vec7 kQMechMin = {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
constexpr Vec7 kQMechMax = {+2.8973, +1.7628, +2.8973, -0.0698, +2.8973, +3.7525, +2.8973};

// Rangos seguros de muestreo (Pipeline v3.0, Tabla 6.1) [rad]
// Nota: J4 siempre negativo, J6 siempre positivo.
constexpr Vec7 kQSafeMin = {-2.00, -1.20, -2.00, -2.70, -2.20, +0.40, -2.20};
constexpr Vec7 kQSafeMax = {+2.00, +1.20, +2.00, -0.40, +2.20, +3.20, +2.20};

// Techos conservadores de velocidad [rad/s] y aceleración [rad/s^2] para recolección física
constexpr Vec7 kDqSafeMax = {1.10, 0.95, 1.10, 1.10, 1.40, 1.40, 1.60};
constexpr Vec7 kDdqSafeMax = {3.5, 3.0, 3.5, 3.5, 5.0, 5.0, 5.5};

// Límites físicos de par articular del Panda [Nm]
constexpr Vec7 kTauMax = {87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};

// Umbrales del filtro cinemático anticolisión (Sección 6.1)
constexpr double kMinFlangeZ = 0.15;     // Altura mínima sobre mesa [m]
constexpr double kMinRadialDist = 0.20;  // Distancia radial mínima al eje base Z [m]
constexpr double kMinLinkZ = 0.12;       // Altura mínima para juntas intermedias J4..J7 [m]

// Frecuencias no múltiplos para Series de Fourier ventaneadas [Hz]
constexpr std::array<double, 4> kFourierFreqsHz = {0.07, 0.19, 0.31, 0.47};
constexpr double kFourierWindowSec = 3.0;

// 5 posturas centrales seguras (idénticas a panda_config.py)
constexpr std::array<Vec7, 5> kSafeCenterPostures = {{
    { 0.00, -0.35,  0.00, -2.00,  0.00,  1.65,  0.78},
    { 0.65, -0.20, -0.40, -1.85,  0.50,  1.90, -0.40},
    {-0.65, -0.25,  0.40, -1.95, -0.50,  1.80,  0.40},
    { 0.35,  0.25, -0.30, -1.55,  0.30,  2.15,  0.20},
    {-0.35,  0.20,  0.30, -1.60, -0.30,  2.10, -0.20},
}};

// Ganancias nominales en espacio de aceleración para Par Calculado sin gravedad:
//   tau_maestro = M(q) * (ddq_d + Kp * e + Kd * de) + C(q, dq) * dq
// Amortiguamiento crítico Kd = 2 * sqrt(Kp)
constexpr Vec7 kKpNominal = {120.0, 120.0, 100.0, 100.0, 80.0, 80.0, 60.0};
constexpr Vec7 kKdNominal = {
    21.908902300206645, 21.908902300206645, 20.0, 20.0,
    17.88854381999832,  17.88854381999832,  15.491933384829668};

// Umbrales del Software Watchdog en Fase 4 (Sección 8) [Nm]
constexpr Vec7 kWatchdogTauDiff = {5.0, 5.0, 5.0, 5.0, 2.5, 2.5, 2.5};

// Tipos de segmento para etiquetar el dataset (sin fuga temporal)
enum class TrajType : uint8_t {
  kPoly7 = 0,
  kFourier = 1,
  kTransition = 2,
  kHoming = 3,
  kJ7Test = 4
};

inline const char* traj_type_to_str(TrajType t) noexcept {
  switch (t) {
    case TrajType::kPoly7: return "poly7";
    case TrajType::kFourier: return "fourier";
    case TrajType::kTransition: return "transition";
    case TrajType::kHoming: return "homing";
    case TrajType::kJ7Test: return "j7_test";
  }
  return "unknown";
}

// Multiplicación exacta M(q) * v con M en formato column-major (estándar libfranka::Model::mass)
inline Vec7 mat7x7_vec7_col_major(const Mat7x7ColMajor& M, const Vec7& v) noexcept {
  Vec7 out{};
  for (std::size_t row = 0; row < 7; ++row) {
    double acc = 0.0;
    for (std::size_t col = 0; col < 7; ++col) {
      acc += M[col * 7 + row] * v[col];
    }
    out[row] = acc;
  }
  return out;
}

// Ley Maestra de Par Calculado SIN gravedad (Pipeline v3.0, Sección 2.1):
//   tau_maestro = M(q) * (ddq_d + Kp * (q_d - q) + Kd * (dq_d - dq)) + C(q, dq) * dq
// 100% estática en pila, cero asignaciones dinámicas.
inline Vec7 compute_master_torque(
    const Mat7x7ColMajor& mass_col_major,
    const Vec7& coriolis,
    const Vec7& q,
    const Vec7& dq,
    const Vec7& q_d,
    const Vec7& dq_d,
    const Vec7& ddq_d,
    const Vec7& kp = kKpNominal,
    const Vec7& kd = kKdNominal) noexcept {
  Vec7 a_cmd{};
  for (std::size_t j = 0; j < 7; ++j) {
    const double e = q_d[j] - q[j];
    const double de = dq_d[j] - dq[j];
    a_cmd[j] = ddq_d[j] + kp[j] * e + kd[j] * de;
  }
  Vec7 tau = mat7x7_vec7_col_major(mass_col_major, a_cmd);
  for (std::size_t j = 0; j < 7; ++j) {
    tau[j] += coriolis[j];
    tau[j] = std::clamp(tau[j], -kTauMax[j], kTauMax[j]);
  }
  return tau;
}

// Limitador de tasa de cambio de par (equivalente exacto a franka::limitRate para pruebas offline)
inline Vec7 limit_torque_rate_local(
    const Vec7& tau_desired,
    const Vec7& tau_prev,
    double max_rate = kMaxTorqueRate,
    double dt = kDt) noexcept {
  const double max_delta = max_rate * dt;
  Vec7 out{};
  for (std::size_t j = 0; j < 7; ++j) {
    const double delta = std::clamp(tau_desired[j] - tau_prev[j], -max_delta, max_delta);
    out[j] = std::clamp(tau_prev[j] + delta, -kTauMax[j], kTauMax[j]);
  }
  return out;
}

// Punto pre-calculado de trayectoria (almacenado en RAM contigua antes de iniciar el bucle 1 kHz)
struct TrajPoint {
  int32_t trajectory_id = 0;
  TrajType traj_type = TrajType::kPoly7;
  uint8_t excited_error = 0;
  Vec7 q_d{};
  Vec7 dq_d{};
  Vec7 ddq_d{};
  Vec7 pert_tau{};  // Perturbación suave aplicada SOLO a la planta para excitar (e, de)
};

// Registro de telemetría por ciclo de 1 ms (POD fijo pre-reservado en RAM fuera del bucle RT)
struct LogRecord {
  uint32_t step = 0;
  int32_t trajectory_id = 0;
  TrajType traj_type = TrajType::kPoly7;
  uint8_t excited_error = 0;
  uint8_t crc_ok = 1;
  uint8_t watchdog_tripped = 0;
  float alpha = 0.0f;
  float latency_us = 0.0f;
  std::array<float, 7> q{};
  std::array<float, 7> dq{};
  std::array<float, 7> e{};
  std::array<float, 7> de{};
  std::array<float, 7> ddq_d{};
  std::array<float, 7> tau_maestro{};  // Target exacto SIN gravedad ni tau_dist
  std::array<float, 7> tau_fpga{};     // Salida FPGA/CPU_NN en SHADOW / FPGA_CONTROL
  std::array<float, 7> tau_sent{};     // Par efectivamente enviado a libfranka (post limitRate)
  std::array<float, 7> q_d{};
  std::array<float, 7> dq_d{};
};

}  // namespace panda_ctrl
