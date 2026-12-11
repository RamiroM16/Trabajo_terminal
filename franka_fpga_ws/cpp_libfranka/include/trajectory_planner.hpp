#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "panda_types.hpp"

namespace panda_ctrl {

// Callback de validación cinemática contra el modelo real del robot (libfranka::Model::pose).
// Recibe postura q y margen geométrico adicional [m]; retorna true si está libre de mesa/base.
using KinematicCheckFn = std::function<bool(const Vec7& q, double geom_margin, std::string* reason)>;

struct Poly7Val {
  double p;
  double dp;
  double ddp;
};

// Polinomio de 7.° orden en s in [0, 1] con velocidad, aceleración y jerk nulos en extremos
inline Poly7Val eval_poly7(double s) noexcept {
  s = std::clamp(s, 0.0, 1.0);
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double s4 = s3 * s;
  const double s5 = s4 * s;
  const double s6 = s5 * s;
  const double s7 = s6 * s;
  return {
      35.0 * s4 - 84.0 * s5 + 70.0 * s6 - 20.0 * s7,
      140.0 * s3 - 420.0 * s4 + 420.0 * s5 - 140.0 * s6,
      420.0 * s2 - 1680.0 * s3 + 2100.0 * s4 - 840.0 * s5};
}

constexpr double kPoly7MaxDp = 2.1875;
constexpr double kPoly7MaxDdp = 7.51316;
constexpr double kPi = 3.14159265358979323846;

struct CampaignConfig {
  double total_duration_sec = 1080.0;  // 18 min activos por defecto (óptimo en curva v2)
  double poly7_ratio = 0.60;           // 60% Séptico + 40% Fourier
  double excitation_prob = 0.50;       // 50% con excitación suave de (e, de)
  double excitation_scale = 1.0;       // 0.0 desactiva perturbaciones suaves
  int poly7_hops_per_traj = 3;         // Más trayectorias independientes en 7D
  double fourier_min_sec = 12.0;
  double fourier_max_sec = 16.0;
  uint32_t seed = 101;
};

struct CampaignStats {
  int total_segments = 0;
  int n_homing = 0;
  int n_poly7 = 0;
  int n_fourier = 0;
  int n_transition = 0;
  int rejected_waypoints = 0;
  double poly7_sec = 0.0;
  double fourier_sec = 0.0;
  double transition_sec = 0.0;
  double homing_sec = 0.0;
  double max_step_jump_rad = 0.0;
};

class ContinuousTrajectoryPlanner {
 public:
  explicit ContinuousTrajectoryPlanner(KinematicCheckFn kin_check, uint32_t seed = 101)
      : kin_check_(std::move(kin_check)), rng_(seed) {}

  // Verificación dentro de límites seguros de muestreo + filtro geométrico
  bool is_safe_sampling_config(const Vec7& q, double geom_margin = 0.025, std::string* reason = nullptr) const {
    for (std::size_t j = 0; j < 7; ++j) {
      if (q[j] < kQSafeMin[j] || q[j] > kQSafeMax[j]) {
        if (reason) *reason = "out_of_safe_joint_limits_J" + std::to_string(j + 1);
        return false;
      }
    }
    return kin_check_ ? kin_check_(q, geom_margin, reason) : true;
  }

  // Verificación para arranque / homing (permite arrancar fuera de Q_SAFE si está dentro de Q_MECH ± 0.05 rad)
  bool is_safe_homing_config(const Vec7& q, double mech_margin = 0.05, double geom_margin = 0.01,
                             std::string* reason = nullptr) const {
    for (std::size_t j = 0; j < 7; ++j) {
      if (q[j] < kQMechMin[j] + mech_margin || q[j] > kQMechMax[j] - mech_margin) {
        if (reason) {
          std::ostringstream oss;
          oss << "mechanical_limit_margin_J" << (j + 1) << "=" << q[j];
          *reason = oss.str();
        }
        return false;
      }
    }
    return kin_check_ ? kin_check_(q, geom_margin, reason) : true;
  }

  bool is_safe_segment(const Vec7& q_a, const Vec7& q_b, int n_checks = 20, double geom_margin = 0.025) const {
    for (int i = 1; i <= n_checks; ++i) {
      const double s = static_cast<double>(i) / static_cast<double>(n_checks);
      Vec7 qs{};
      for (std::size_t j = 0; j < 7; ++j) qs[j] = q_a[j] + s * (q_b[j] - q_a[j]);
      if (!is_safe_sampling_config(qs, geom_margin)) return false;
    }
    return true;
  }

  bool is_safe_homing_segment(const Vec7& q_a, const Vec7& q_b, int n_checks = 30,
                              std::string* reason = nullptr) const {
    for (int i = 0; i <= n_checks; ++i) {
      const double s = static_cast<double>(i) / static_cast<double>(n_checks);
      Vec7 qs{};
      for (std::size_t j = 0; j < 7; ++j) qs[j] = q_a[j] + s * (q_b[j] - q_a[j]);
      if (!is_safe_homing_config(qs, 0.05, 0.01, reason)) return false;
    }
    return true;
  }

  // Modo Día 1 (Sección 7.3): prueba segura moviendo ÚNICAMENTE la muñeca J7 +-10 grados
  std::vector<TrajPoint> build_j7_smoke_test(const Vec7& q_init, double amplitude_deg = 10.0) {
    std::string reason;
    if (!is_safe_homing_config(q_init, 0.05, 0.01, &reason)) {
      throw std::runtime_error("ABORTADO J7_TEST — Postura inicial insegura: " + reason);
    }
    const double amp = amplitude_deg * kPi / 180.0;
    Vec7 q_plus = q_init;
    Vec7 q_minus = q_init;
    q_plus[6] = std::clamp(q_init[6] + amp, kQMechMin[6] + 0.15, kQMechMax[6] - 0.15);
    q_minus[6] = std::clamp(q_init[6] - amp, kQMechMin[6] + 0.15, kQMechMax[6] - 0.15);

    std::vector<TrajPoint> plan;
    append_poly7_move(plan, q_init, q_plus, 0, TrajType::kJ7Test, 0, 2.5, 0.5);
    append_poly7_move(plan, q_plus, q_minus, 0, TrajType::kJ7Test, 0, 4.0, 0.5);
    append_poly7_move(plan, q_minus, q_init, 0, TrajType::kJ7Test, 0, 2.5, 0.5);
    return plan;
  }

  // Genera campaña completa continua desde la postura física real q_init del robot
  std::vector<TrajPoint> build_full_campaign(
      const Vec7& q_init,
      const CampaignConfig& cfg,
      CampaignStats* stats_out = nullptr) {
    // 1. Validación única obligatoria de la postura física real q_init
    std::string reason;
    if (!is_safe_homing_config(q_init, 0.05, 0.01, &reason)) {
      throw std::runtime_error(
          "ABORTADO — Postura inicial del Panda insegura (" + reason +
          "). Mueve el brazo manualmente en Guiding Mode a una zona despejada.");
    }

    // Verificar las 5 posturas centrales seguras contra el modelo real
    for (std::size_t i = 0; i < kSafeCenterPostures.size(); ++i) {
      if (!is_safe_sampling_config(kSafeCenterPostures[i], 0.02, &reason)) {
        throw std::runtime_error(
            "Postura central #" + std::to_string(i) + " rechazada por modelo cinemático: " + reason);
      }
    }

    CampaignStats st{};
    std::vector<TrajPoint> plan;
    plan.reserve(static_cast<std::size_t>((cfg.total_duration_sec + 400.0) * kControlHz));

    const Vec7 q_home = kSafeCenterPostures[0];
    int32_t traj_id = 0;

    // 2. Homing automático conservador si q_init != q_home
    if (l2_dist(q_init, q_home) > 1e-4) {
      const std::size_t start_sz = plan.size();
      append_safe_homing(plan, q_init, q_home, traj_id);
      st.n_homing = 1;
      st.homing_sec = static_cast<double>(plan.size() - start_sz) * kDt;
      traj_id++;
    }

    Vec7 q_curr = q_home;
    const double target_poly_sec = cfg.total_duration_sec * cfg.poly7_ratio;
    const double target_four_sec = cfg.total_duration_sec * (1.0 - cfg.poly7_ratio);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> u_dur_scale(1.1, 2.5);
    std::uniform_real_distribution<double> u_pause(0.30, 0.50);
    std::uniform_real_distribution<double> u_four_dur(cfg.fourier_min_sec, cfg.fourier_max_sec);

    // 3. Bloque 60% Polinomios de 7.° orden + pausas en reposo (encadenado continuo)
    while (st.poly7_sec < target_poly_sec) {
      const std::size_t seg_start = plan.size();
      const uint8_t excited = (cfg.excitation_scale > 0.0 && u01(rng_) < cfg.excitation_prob) ? 1 : 0;

      for (int h = 0; h < cfg.poly7_hops_per_traj; ++h) {
        Vec7 q_next = sample_safe_waypoint(q_curr, st.rejected_waypoints);
        const double dur = compute_poly7_duration(q_curr, q_next) * u_dur_scale(rng_);
        append_poly7_move(plan, q_curr, q_next, traj_id, TrajType::kPoly7, excited, dur, u_pause(rng_));
        q_curr = q_next;
      }

      if (excited) {
        apply_smooth_excitation(plan, seg_start, plan.size(), cfg.excitation_scale);
      }
      st.poly7_sec += static_cast<double>(plan.size() - seg_start) * kDt;
      st.n_poly7++;
      traj_id++;
    }

    // 4. Bloque 40% Series de Fourier ventaneadas con centros diversos y puentes suaves
    int posture_idx = 0;
    while (st.fourier_sec < target_four_sec) {
      const double dur = u_four_dur(rng_);
      Vec7 q_center{};
      std::vector<TrajPoint> four_seg;
      bool built = false;

      for (int attempt = 0; attempt < 15; ++attempt) {
        if (posture_idx >= static_cast<int>(kSafeCenterPostures.size()) && attempt < 12) {
          q_center = sample_safe_fourier_center();
        } else {
          q_center = kSafeCenterPostures[static_cast<std::size_t>(posture_idx) % kSafeCenterPostures.size()];
        }
        const uint8_t excited = (cfg.excitation_scale > 0.0 && u01(rng_) < cfg.excitation_prob) ? 1 : 0;
        if (try_build_windowed_fourier(q_center, dur, traj_id + 1, excited, four_seg)) {
          built = true;
          break;
        }
      }
      if (!built) {
        throw std::runtime_error("No se pudo generar trayectoria Fourier libre de colisiones.");
      }
      posture_idx++;

      // Puente suave poly7 desde q_curr hacia q_center (cero saltos)
      if (l2_dist(q_curr, q_center) > 1e-6) {
        const std::size_t tr_start = plan.size();
        append_safe_bridge(plan, q_curr, q_center, traj_id);
        st.transition_sec += static_cast<double>(plan.size() - tr_start) * kDt;
        st.n_transition++;
        traj_id++;
        q_curr = q_center;
      }

      // Asignar traj_id final a la trayectoria Fourier y añadir excitación opcional
      const std::size_t f_start = plan.size();
      const uint8_t excited = four_seg.front().excited_error;
      for (auto& pt : four_seg) {
        pt.trajectory_id = traj_id;
        plan.push_back(pt);
      }
      if (excited) {
        apply_smooth_excitation(plan, f_start, plan.size(), cfg.excitation_scale);
      }
      st.fourier_sec += static_cast<double>(plan.size() - f_start) * kDt;
      st.n_fourier++;
      traj_id++;
      q_curr = q_center;
    }

    // 5. Retorno suave final a q_home para dejar el brazo centrado y en reposo
    if (l2_dist(q_curr, q_home) > 1e-6) {
      const std::size_t tr_start = plan.size();
      append_safe_bridge(plan, q_curr, q_home, traj_id);
      st.transition_sec += static_cast<double>(plan.size() - tr_start) * kDt;
      st.n_transition++;
      traj_id++;
    }

    // Verificación estricta de continuidad física en TODOS los ticks de 1 ms
    double max_jump = 0.0;
    for (std::size_t k = 1; k < plan.size(); ++k) {
      for (std::size_t j = 0; j < 7; ++j) {
        const double dq_step = std::abs(plan[k].q_d[j] - plan[k - 1].q_d[j]);
        if (dq_step > max_jump) max_jump = dq_step;
      }
    }
    if (max_jump > 0.005) {
      throw std::runtime_error(
          "ABORTADO — Discontinuidad detectada en el plan (" + std::to_string(max_jump) + " rad/ms).");
    }

    st.total_segments = traj_id;
    st.max_step_jump_rad = max_jump;
    if (stats_out) *stats_out = st;
    return plan;
  }

 private:
  static double l2_dist(const Vec7& a, const Vec7& b) noexcept {
    double s = 0.0;
    for (std::size_t j = 0; j < 7; ++j) {
      const double d = a[j] - b[j];
      s += d * d;
    }
    return std::sqrt(s);
  }

  static double compute_poly7_duration(const Vec7& q_a, const Vec7& q_b) noexcept {
    double t_min = 0.9;
    for (std::size_t j = 0; j < 7; ++j) {
      const double dq = std::abs(q_b[j] - q_a[j]);
      const double t_vel = kPoly7MaxDp * dq / kDqSafeMax[j];
      const double t_acc = std::sqrt(kPoly7MaxDdp * dq / kDdqSafeMax[j]);
      t_min = std::max({t_min, t_vel, t_acc});
    }
    return t_min;
  }

  static void append_poly7_move(
      std::vector<TrajPoint>& out,
      const Vec7& q_a,
      const Vec7& q_b,
      int32_t traj_id,
      TrajType type,
      uint8_t excited,
      double duration_sec,
      double pause_sec) {
    const std::size_t n_move = std::max<std::size_t>(2, static_cast<std::size_t>(std::llround(duration_sec / kDt)));
    const std::size_t n_pause = std::max<std::size_t>(1, static_cast<std::size_t>(std::llround(pause_sec / kDt)));

    Vec7 dq_tot{};
    for (std::size_t j = 0; j < 7; ++j) dq_tot[j] = q_b[j] - q_a[j];

    for (std::size_t k = 0; k < n_move; ++k) {
      const double s = static_cast<double>(k) / static_cast<double>(n_move - 1);
      const Poly7Val pv = eval_poly7(s);
      TrajPoint pt{};
      pt.trajectory_id = traj_id;
      pt.traj_type = type;
      pt.excited_error = excited;
      for (std::size_t j = 0; j < 7; ++j) {
        pt.q_d[j] = q_a[j] + pv.p * dq_tot[j];
        pt.dq_d[j] = (pv.dp / duration_sec) * dq_tot[j];
        pt.ddq_d[j] = (pv.ddp / (duration_sec * duration_sec)) * dq_tot[j];
      }
      out.push_back(pt);
    }

    for (std::size_t k = 0; k < n_pause; ++k) {
      TrajPoint pt{};
      pt.trajectory_id = traj_id;
      pt.traj_type = type;
      pt.excited_error = excited;
      pt.q_d = q_b;
      out.push_back(pt);
    }
  }

  void append_safe_homing(std::vector<TrajPoint>& out, const Vec7& q_init, const Vec7& q_home, int32_t traj_id) {
    if (is_safe_homing_segment(q_init, q_home)) {
      const double dur = compute_poly7_duration(q_init, q_home) * 2.0;
      append_poly7_move(out, q_init, q_home, traj_id, TrajType::kHoming, 0, dur, 0.5);
      return;
    }
    for (int attempt = 0; attempt < 300; ++attempt) {
      Vec7 q_mid = sample_uniform_safe();
      if (is_safe_homing_segment(q_init, q_mid) && is_safe_homing_segment(q_mid, q_home)) {
        append_poly7_move(out, q_init, q_mid, traj_id, TrajType::kHoming, 0,
                          compute_poly7_duration(q_init, q_mid) * 2.0, 0.35);
        append_poly7_move(out, q_mid, q_home, traj_id, TrajType::kHoming, 0,
                          compute_poly7_duration(q_mid, q_home) * 2.0, 0.50);
        return;
      }
    }
    throw std::runtime_error(
        "ABORTADO — No se encontró trayectoria de homing libre de colisiones desde q_init. "
        "Acerca el brazo manualmente en Guiding Mode.");
  }

  void append_safe_bridge(std::vector<TrajPoint>& out, const Vec7& q_a, const Vec7& q_b, int32_t traj_id) {
    if (is_safe_segment(q_a, q_b)) {
      append_poly7_move(out, q_a, q_b, traj_id, TrajType::kTransition, 0,
                        compute_poly7_duration(q_a, q_b) * 1.4, 0.40);
      return;
    }
    const Vec7 q_home = kSafeCenterPostures[0];
    if (is_safe_segment(q_a, q_home) && is_safe_segment(q_home, q_b)) {
      append_poly7_move(out, q_a, q_home, traj_id, TrajType::kTransition, 0,
                        compute_poly7_duration(q_a, q_home) * 1.4, 0.30);
      append_poly7_move(out, q_home, q_b, traj_id, TrajType::kTransition, 0,
                        compute_poly7_duration(q_home, q_b) * 1.4, 0.40);
      return;
    }
    for (int attempt = 0; attempt < 300; ++attempt) {
      Vec7 q_mid = sample_uniform_safe();
      if (is_safe_segment(q_a, q_mid) && is_safe_segment(q_mid, q_b)) {
        append_poly7_move(out, q_a, q_mid, traj_id, TrajType::kTransition, 0,
                          compute_poly7_duration(q_a, q_mid) * 1.4, 0.30);
        append_poly7_move(out, q_mid, q_b, traj_id, TrajType::kTransition, 0,
                          compute_poly7_duration(q_mid, q_b) * 1.4, 0.40);
        return;
      }
    }
    throw std::runtime_error("No se encontró puente de transición libre de colisiones.");
  }

  Vec7 sample_uniform_safe() {
    Vec7 q{};
    for (std::size_t j = 0; j < 7; ++j) {
      std::uniform_real_distribution<double> u(kQSafeMin[j], kQSafeMax[j]);
      q[j] = u(rng_);
    }
    return q;
  }

  Vec7 sample_safe_waypoint(const Vec7& q_from, int& rejected_counter) {
    for (int attempt = 0; attempt < 400; ++attempt) {
      Vec7 q_cand = sample_uniform_safe();
      double max_diff = 0.0;
      for (std::size_t j = 0; j < 7; ++j) max_diff = std::max(max_diff, std::abs(q_cand[j] - q_from[j]));
      if (max_diff < 0.25) continue;
      if (is_safe_segment(q_from, q_cand)) return q_cand;
      rejected_counter++;
    }
    throw std::runtime_error("No se encontró waypoint seguro tras 400 intentos.");
  }

  Vec7 sample_safe_fourier_center() {
    for (int attempt = 0; attempt < 400; ++attempt) {
      Vec7 q{};
      for (std::size_t j = 0; j < 7; ++j) {
        std::uniform_real_distribution<double> u(kQSafeMin[j] + 0.35, kQSafeMax[j] - 0.35);
        q[j] = u(rng_);
      }
      if (is_safe_sampling_config(q, 0.14)) return q;
    }
    std::uniform_int_distribution<std::size_t> ui(0, kSafeCenterPostures.size() - 1);
    return kSafeCenterPostures[ui(rng_)];
  }

  bool try_build_windowed_fourier(
      const Vec7& q_center,
      double duration_sec,
      int32_t traj_id,
      uint8_t excited,
      std::vector<TrajPoint>& out_seg) {
    const std::size_t n_steps = static_cast<std::size_t>(std::llround(duration_sec / kDt));
    std::array<double, 4> omegas{};
    for (std::size_t m = 0; m < 4; ++m) omegas[m] = 2.0 * kPi * kFourierFreqsHz[m];

    Vec7 max_amp{};
    for (std::size_t j = 0; j < 7; ++j) {
      max_amp[j] = 0.80 * std::min(q_center[j] - kQSafeMin[j], kQSafeMax[j] - q_center[j]);
    }

    std::uniform_real_distribution<double> u_coef(-1.0, 1.0);
    std::uniform_real_distribution<double> u_scale(0.55, 0.95);

    for (int attempt = 0; attempt < 60; ++attempt) {
      double a[7][4], b[7][4];
      for (std::size_t j = 0; j < 7; ++j) {
        for (std::size_t m = 0; m < 4; ++m) {
          const double decay = std::pow(omegas[m], 0.75);
          a[j][m] = u_coef(rng_) / decay;
          b[j][m] = u_coef(rng_) / decay;
        }
      }

      // 1ra pasada (muestreada cada 10 ms) para calcular máximos y escalar cada articulación
      Vec7 max_f{}, max_df{}, max_ddf{};
      for (std::size_t k = 0; k < n_steps; k += 10) {
        const double t = static_cast<double>(k) * kDt;
        double sw[4], cw[4];
        for (std::size_t m = 0; m < 4; ++m) {
          sw[m] = std::sin(omegas[m] * t);
          cw[m] = std::cos(omegas[m] * t);
        }
        for (std::size_t j = 0; j < 7; ++j) {
          double f = 0.0, df = 0.0, ddf = 0.0;
          for (std::size_t m = 0; m < 4; ++m) {
            const double w = omegas[m];
            f += a[j][m] * sw[m] + b[j][m] * cw[m];
            df += w * (a[j][m] * cw[m] - b[j][m] * sw[m]);
            ddf += -(w * w) * (a[j][m] * sw[m] + b[j][m] * cw[m]);
          }
          max_f[j] = std::max(max_f[j], std::abs(f));
          max_df[j] = std::max(max_df[j], std::abs(df));
          max_ddf[j] = std::max(max_ddf[j], std::abs(ddf));
        }
      }

      Vec7 scale{};
      for (std::size_t j = 0; j < 7; ++j) {
        const double sp = max_amp[j] / (max_f[j] + 1e-8);
        const double sv = (0.85 * kDqSafeMax[j]) / (max_df[j] + 1e-8);
        const double sa = (0.80 * kDdqSafeMax[j]) / (max_ddf[j] + 1e-8);
        scale[j] = std::min({sp, sv, sa}) * u_scale(rng_);
      }

      // 2da pasada exacta a 1 kHz con ventana suave de 7.° orden (3 s inicio/fin)
      out_seg.clear();
      out_seg.resize(n_steps);
      bool ok_all = true;
      const double t_down_start = duration_sec - kFourierWindowSec;

      for (std::size_t k = 0; k < n_steps; ++k) {
        const double t = static_cast<double>(k) * kDt;
        double W = 1.0, dW = 0.0, ddW = 0.0;
        if (t < kFourierWindowSec) {
          const Poly7Val pv = eval_poly7(t / kFourierWindowSec);
          W = pv.p;
          dW = pv.dp / kFourierWindowSec;
          ddW = pv.ddp / (kFourierWindowSec * kFourierWindowSec);
        } else if (t > t_down_start) {
          const Poly7Val pv = eval_poly7((t - t_down_start) / kFourierWindowSec);
          W = 1.0 - pv.p;
          dW = -pv.dp / kFourierWindowSec;
          ddW = -pv.ddp / (kFourierWindowSec * kFourierWindowSec);
        }

        double sw[4], cw[4];
        for (std::size_t m = 0; m < 4; ++m) {
          sw[m] = std::sin(omegas[m] * t);
          cw[m] = std::cos(omegas[m] * t);
        }

        TrajPoint& pt = out_seg[k];
        pt.trajectory_id = traj_id;
        pt.traj_type = TrajType::kFourier;
        pt.excited_error = excited;

        for (std::size_t j = 0; j < 7; ++j) {
          double f = 0.0, df = 0.0, ddf = 0.0;
          for (std::size_t m = 0; m < 4; ++m) {
            const double w = omegas[m];
            f += a[j][m] * sw[m] + b[j][m] * cw[m];
            df += w * (a[j][m] * cw[m] - b[j][m] * sw[m]);
            ddf += -(w * w) * (a[j][m] * sw[m] + b[j][m] * cw[m]);
          }
          f *= scale[j];
          df *= scale[j];
          ddf *= scale[j];

          pt.q_d[j] = q_center[j] + W * f;
          pt.dq_d[j] = dW * f + W * df;
          pt.ddq_d[j] = ddW * f + 2.0 * dW * df + W * ddf;

          if (std::abs(pt.dq_d[j]) > kDqSafeMax[j] || std::abs(pt.ddq_d[j]) > kDdqSafeMax[j]) {
            ok_all = false;
            break;
          }
        }
        if (!ok_all) break;

        if ((k % 20 == 0 || k == n_steps - 1) && !is_safe_sampling_config(pt.q_d, 0.025)) {
          ok_all = false;
          break;
        }
      }

      if (ok_all) return true;
    }
    return false;
  }

  void apply_smooth_excitation(
      std::vector<TrajPoint>& plan,
      std::size_t idx_start,
      std::size_t idx_end,
      double global_scale) {
    const std::size_t n = idx_end - idx_start;
    if (n < 100) return;
    const double duration = static_cast<double>(n) * kDt;
    const double w_sec = std::min(1.0, 0.2 * duration);

    std::uniform_real_distribution<double> u_int(0.35, 1.0);
    std::uniform_real_distribution<double> u_freq(0.30, 1.25);
    std::uniform_real_distribution<double> u_phase(0.0, 2.0 * kPi);
    std::uniform_real_distribution<double> u_amp(0.35, 1.0);

    const double intensity = u_int(rng_) * global_scale;
    const Vec7 base_pert = {2.2, 2.2, 1.8, 1.8, 0.55, 0.55, 0.40};
    double f1[7], f2[7], p1[7], p2[7], a1[7], a2[7];
    for (std::size_t j = 0; j < 7; ++j) {
      f1[j] = u_freq(rng_);
      f2[j] = u_freq(rng_);
      p1[j] = u_phase(rng_);
      p2[j] = u_phase(rng_);
      a1[j] = 0.5 * base_pert[j] * intensity * u_amp(rng_);
      a2[j] = 0.5 * base_pert[j] * intensity * u_amp(rng_);
    }

    for (std::size_t k = 0; k < n; ++k) {
      const double t = static_cast<double>(k) * kDt;
      double W = 1.0;
      if (t < w_sec) {
        W = eval_poly7(t / w_sec).p;
      } else if (t > duration - w_sec) {
        W = 1.0 - eval_poly7((t - (duration - w_sec)) / w_sec).p;
      }
      auto& pt = plan[idx_start + k];
      for (std::size_t j = 0; j < 7; ++j) {
        pt.pert_tau[j] = W * (a1[j] * std::sin(2.0 * kPi * f1[j] * t + p1[j]) +
                              a2[j] * std::sin(2.0 * kPi * f2[j] * t + p2[j]));
      }
    }
  }

  KinematicCheckFn kin_check_;
  std::mt19937 rng_;
};

}  // namespace panda_ctrl
