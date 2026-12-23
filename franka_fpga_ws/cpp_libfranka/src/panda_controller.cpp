// Ejecutable unificado en tiempo real (1 kHz) para Franka Emika Panda sobre libfranka 0.9.0-1.
// Pipeline Técnico Integral v3.0 — Modos:
//   J7_TEST          : Prueba del Día 1 moviendo únicamente la muñeca J7 (+-10 grados).
//   CLASSIC_COLLECT  : Fase 1 — Recolección híbrida continua (60% séptico + 40% Fourier) -> CSV.
//   SHADOW           : Fase 3 — Robot gobernado por C++ mientras DE25-Nano corre en sombra por UDP.
//   FPGA_CONTROL     : Fase 4 — Control autónomo 100% por DE25-Nano con Crossfade (3 s) + Watchdog.
//
// Garantías en bucle de 1 ms:
//   - Cero asignaciones dinámicas de memoria (100% std::array en pila + buffer RAM pre-reservado).
//   - Validación única de q_init real vía robot.readOnce() + homing conservador automático.
//   - Envoltorio obligatorio franka::limitRate(franka::kMaxTorqueRate, ..., state.tau_J_d).
//   - Guardado seguro de datos al presionar Ctrl+C (SIGINT).

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>

#include "csv_logger.hpp"
#include "panda_types.hpp"
#include "protocol_fpga.hpp"
#include "sys_metrics.hpp"
#include "trajectory_planner.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int /*signum*/) {
  g_stop_requested.store(true, std::memory_order_relaxed);
}

enum class RunMode {
  kJ7Test,
  kClassicCollect,
  kShadow,
  kFpgaControl,
  kFp32Shadow,
  kFp32Control,
};

bool parse_mode(const std::string& s, RunMode& out) {
  if (s == "J7_TEST") { out = RunMode::kJ7Test; return true; }
  if (s == "CLASSIC_COLLECT") { out = RunMode::kClassicCollect; return true; }
  if (s == "SHADOW") { out = RunMode::kShadow; return true; }
  if (s == "FPGA_CONTROL") { out = RunMode::kFpgaControl; return true; }
  if (s == "FP32_SHADOW") { out = RunMode::kFp32Shadow; return true; }
  if (s == "FP32_CONTROL") { out = RunMode::kFp32Control; return true; }
  return false;
}

// Carga opcional de escaladores offline (mu, k) desde archivo de texto (35 mu + 35 k + q_max opcional)
bool load_input_scaler_txt(const std::string& path, panda_ctrl::OfflineInputScaler& scaler) {
  std::ifstream ifs(path);
  if (!ifs.is_open()) return false;
  for (std::size_t i = 0; i < 35; ++i) {
    if (!(ifs >> scaler.mu[i])) return false;
  }
  for (std::size_t i = 0; i < 35; ++i) {
    if (!(ifs >> scaler.k[i])) return false;
  }
  scaler.q_max = 127;
  int qm = 127;
  if (ifs >> qm && qm >= 1 && qm <= 127) {
    scaler.q_max = qm;
  }
  return true;
}

void print_usage(const char* prog) {
  std::cout
      << "Uso: " << prog << " <ROBOT_IP> <MODO> [opciones]\n"
      << "  MODOS:\n"
      << "    J7_TEST          Prueba segura del Dia 1 (solo muneca J7 +-10 deg)\n"
      << "    CLASSIC_COLLECT  Fase 1: recoleccion continua 60% septico + 40% Fourier\n"
      << "    SHADOW           Fase 3: robot en C++ + QNN INT8 (FPGA o emulador) en sombra UDP\n"
      << "    FPGA_CONTROL     Fase 4: control autonomo QNN INT8 (38B/17B) con crossfade + watchdog\n"
      << "    FP32_SHADOW      OE2 pre-vuelo: robot en C++ + ANN FP32 pura (143B/31B) en sombra UDP\n"
      << "    FP32_CONTROL     OE2 benchmark: control autonomo ANN FP32 pura con crossfade + watchdog\n"
      << "  OPCIONES:\n"
      << "    --duration <seg>       Duracion activa objetivo (default: 1080 s = 18 min)\n"
      << "    --seed <int>           Semilla aleatoria (default: 101)\n"
      << "    --excitation <0..1>    Escala de perturbacion suave (default: 1.0; 0.0 = sin pert.)\n"
      << "    --out <archivo.csv>    Ruta de salida CSV (default: panda_log_<MODO>.csv)\n"
      << "    --plan-only            Valida q_init y planifica sin mover el robot ni aplicar par\n"
      << "    --fpga-ip <ip>         IP de la DE25-Nano para SHADOW/FPGA_CONTROL (default: 192.168.10.2)\n"
      << "    --fpga-port <puerto>   Puerto UDP FPGA (default: 5005)\n"
      << "    --scaler <archivo.txt> Escalador offline (35 mu + 35 k) para SHADOW/FPGA_CONTROL\n"
      << "    --j7-deg <grados>      Amplitud para J7_TEST (default: 10.0 deg)\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    print_usage(argv[0]);
    return 1;
  }

  const std::string robot_ip = argv[1];
  const std::string mode_str = argv[2];
  RunMode mode{};
  if (!parse_mode(mode_str, mode)) {
    std::cerr << "Error: MODO desconocido '" << mode_str << "'.\n";
    print_usage(argv[0]);
    return 1;
  }

  panda_ctrl::CampaignConfig cfg{};
  std::string out_csv = "panda_log_" + mode_str + ".csv";
  std::string fpga_ip = "192.168.10.2";
  bool fpga_ip_explicit = false;
  uint16_t fpga_port = 5005;
  std::string scaler_path;
  bool plan_only = false;
  double j7_deg = 10.0;

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--duration" && i + 1 < argc) {
      cfg.total_duration_sec = std::stod(argv[++i]);
    } else if (arg == "--seed" && i + 1 < argc) {
      cfg.seed = static_cast<uint32_t>(std::stoul(argv[++i]));
    } else if (arg == "--excitation" && i + 1 < argc) {
      cfg.excitation_scale = std::stod(argv[++i]);
    } else if (arg == "--out" && i + 1 < argc) {
      out_csv = argv[++i];
    } else if (arg == "--plan-only") {
      plan_only = true;
    } else if (arg == "--fpga-ip" && i + 1 < argc) {
      fpga_ip = argv[++i];
      fpga_ip_explicit = true;
    } else if (arg == "--fpga-port" && i + 1 < argc) {
      fpga_port = static_cast<uint16_t>(std::stoul(argv[++i]));
    } else if (arg == "--scaler" && i + 1 < argc) {
      scaler_path = argv[++i];
    } else if (arg == "--j7-deg" && i + 1 < argc) {
      j7_deg = std::stod(argv[++i]);
    } else {
      std::cerr << "Argumento no reconocido: " << arg << "\n";
      print_usage(argv[0]);
      return 1;
    }
  }

  const bool is_int8_udp = (mode == RunMode::kShadow || mode == RunMode::kFpgaControl);
  const bool is_fp32_udp = (mode == RunMode::kFp32Shadow || mode == RunMode::kFp32Control);
  const bool is_nn_control = (mode == RunMode::kFpgaControl || mode == RunMode::kFp32Control);

  if (is_fp32_udp && !fpga_ip_explicit) {
    fpga_ip = "127.0.0.1";
  }

  // En modos SHADOW / CONTROL neuronales desactivamos perturbaciones externas por defecto
  if (is_int8_udp || is_fp32_udp) {
    cfg.excitation_scale = 0.0;
  }

  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  // Configurar cliente UDP y escalador offline (solo INT8 requiere --scaler en el cliente)
  panda_ctrl::FpgaUdpClient fpga_udp;
  panda_ctrl::OfflineInputScaler input_scaler{};
  if (is_int8_udp) {
    if (scaler_path.empty() || !load_input_scaler_txt(scaler_path, input_scaler)) {
      std::cerr << "Error: " << mode_str << " requiere --scaler <archivo.txt> valido.\n";
      return 1;
    }
  }
  if (is_int8_udp || is_fp32_udp) {
    if (!plan_only && !fpga_udp.open(fpga_ip, fpga_port)) {
      std::cerr << "Error: no se pudo abrir socket UDP hacia " << fpga_ip << ":" << fpga_port << "\n";
      return 1;
    }
  }

  try {
    std::cout << "[1/4] Conectando a Franka Emika Panda en " << robot_ip << "...\n";
    franka::Robot robot(robot_ip);
    franka::Model model = robot.loadModel();
    franka::RobotState init_state = robot.readOnce();

    // Verificar que el robot arranque completamente detenido
    double max_init_dq = 0.0;
    for (double v : init_state.dq) max_init_dq = std::max(max_init_dq, std::abs(v));
    if (max_init_dq > 0.05) {
      std::cerr << "ABORTADO — El robot no esta en reposo (max|dq|=" << max_init_dq << " rad/s).\n";
      return 1;
    }

    std::cout << "  Postura inicial real (q_init) [rad]: [";
    for (std::size_t j = 0; j < 7; ++j) {
      std::cout << init_state.q[j] << (j < 6 ? ", " : "]\n");
    }

    // Filtro cinemático real usando franka::Model::pose (kFlange + kJoint4..kJoint7)
    const auto F_T_EE = init_state.F_T_EE;
    const auto EE_T_K = init_state.EE_T_K;
    panda_ctrl::KinematicCheckFn real_kin_check =
        [&model, &F_T_EE, &EE_T_K](const panda_ctrl::Vec7& q, double geom_margin, std::string* reason) -> bool {
      const auto flange = model.pose(franka::Frame::kFlange, q, F_T_EE, EE_T_K);
      const double fx = flange[12];
      const double fy = flange[13];
      const double fz = flange[14];
      const double fr = std::hypot(fx, fy);

      if (fz <= panda_ctrl::kMinFlangeZ + geom_margin) {
        if (reason) *reason = "flange_z=" + std::to_string(fz);
        return false;
      }
      if (fr <= panda_ctrl::kMinRadialDist + geom_margin) {
        if (reason) *reason = "flange_r=" + std::to_string(fr);
        return false;
      }

      // Verificar distancia 3D brida <-> hombro (J2) para evitar autocolision con torso/base
      const auto j2 = model.pose(franka::Frame::kJoint2, q, F_T_EE, EE_T_K);
      const double dx2 = fx - j2[12];
      const double dy2 = fy - j2[13];
      const double dz2 = fz - j2[14];
      const double d_flange_j2 = std::sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2);
      if (d_flange_j2 <= panda_ctrl::kMinFlangeShoulderDist + geom_margin) {
        if (reason) *reason = "flange_near_shoulder=" + std::to_string(d_flange_j2);
        return false;
      }

      // Verificar altura de codo y muñeca (J4..J7) y holgura radial a la columna base (J5..J7)
      const franka::Frame check_frames[4] = {
          franka::Frame::kJoint4, franka::Frame::kJoint5,
          franka::Frame::kJoint6, franka::Frame::kJoint7};
      for (std::size_t idx_f = 0; idx_f < 4; ++idx_f) {
        const auto p = model.pose(check_frames[idx_f], q, F_T_EE, EE_T_K);
        if (p[14] <= panda_ctrl::kMinLinkZ + geom_margin) {
          if (reason) *reason = "joint_z_low=" + std::to_string(p[14]);
          return false;
        }
        if (idx_f >= 1) {  // J5, J6, J7: evitar que antebrazo/muñeca se acerquen a la base
          const double pr = std::hypot(p[12], p[13]);
          if (pr <= panda_ctrl::kMinWristRadialDist + geom_margin) {
            if (reason) *reason = "wrist_r_low=" + std::to_string(pr);
            return false;
          }
        }
      }
      return true;
    };

    std::cout << "[2/4] Validando postura inicial y pre-calculando plan continuo a 1 kHz...\n";
    panda_ctrl::ContinuousTrajectoryPlanner planner(real_kin_check, cfg.seed);
    std::vector<panda_ctrl::TrajPoint> plan;
    panda_ctrl::CampaignStats stats{};

    if (mode == RunMode::kJ7Test) {
      plan = planner.build_j7_smoke_test(init_state.q, j7_deg);
      std::cout << "  Plan J7_TEST listo: " << plan.size() << " ms ("
                << (static_cast<double>(plan.size()) / 1000.0) << " s, solo J7 +-" << j7_deg << " deg).\n";
    } else {
      plan = planner.build_full_campaign(init_state.q, cfg, &stats);
      std::cout << "  Plan continuo validado: " << plan.size() << " muestras ("
                << (static_cast<double>(plan.size()) / 60000.0) << " min totales)\n"
                << "    Homing=" << stats.n_homing << " (" << stats.homing_sec << " s) | "
                << "Poly7=" << stats.n_poly7 << " (" << stats.poly7_sec << " s) | "
                << "Fourier=" << stats.n_fourier << " (" << stats.fourier_sec << " s) | "
                << "Transiciones=" << stats.n_transition << " (" << stats.transition_sec << " s)\n"
                << "    Waypoints rechazados por filtro geometrico: " << stats.rejected_waypoints
                << " | Salto max entre ticks: " << stats.max_step_jump_rad << " rad\n";
    }

    if (plan_only) {
      std::cout << "[PLAN-ONLY] Validacion cinematica y plan completados sin mover el robot. Saliendo.\n";
      return 0;
    }

    // Pre-reservar buffer completo de logs en RAM FUERA del lazo de 1 kHz
    std::cout << "[3/4] Pre-reservando buffer de telemetria en RAM ("
              << (plan.size() * sizeof(panda_ctrl::LogRecord)) / (1024 * 1024) << " MB)...\n";
    std::vector<panda_ctrl::LogRecord> logs(plan.size());
    std::size_t logged_steps = 0;

    // Configurar umbrales de colisión seguros pero compatibles con dinámica fluida
    robot.setCollisionBehavior(
        {{30.0, 30.0, 30.0, 30.0, 20.0, 20.0, 20.0}},
        {{40.0, 40.0, 40.0, 40.0, 25.0, 25.0, 25.0}},
        {{30.0, 30.0, 30.0, 30.0, 20.0, 20.0, 20.0}},
        {{40.0, 40.0, 40.0, 40.0, 25.0, 25.0, 25.0}},
        {{30.0, 30.0, 30.0, 25.0, 25.0, 25.0}},
        {{40.0, 40.0, 40.0, 35.0, 35.0, 35.0}},
        {{30.0, 30.0, 30.0, 25.0, 25.0, 25.0}},
        {{40.0, 40.0, 40.0, 35.0, 35.0, 35.0}});

    std::cout << "[4/4] Iniciando lazo de control en tiempo real (1 kHz) — MODO " << mode_str << "\n"
              << "      Manten en mano el boton fisico de paro (External Activation Device).\n"
              << "      Presiona Ctrl+C en cualquier momento para detener suavemente y guardar los datos.\n";

    // Variables de estado estáticas para el callback de 1 kHz (cero heap)
    std::size_t step = 0;
    double alpha = 0.0;                  // Factor de crossfade (0 = C++ maestro, 1 = FPGA)
    bool watchdog_tripped = false;
    int consecutive_bad_packets = 0;
    panda_ctrl::Vec7 last_valid_fpga_tau{};
    std::array<int8_t, 35> q_in_buf{};
    std::array<uint8_t, panda_ctrl::kTxPacketBytes> tx_pkt{};
    std::array<uint8_t, panda_ctrl::kFp32TxPacketBytes> tx_fp32_pkt{};

    // Contadores de resumen
    uint64_t bad_packet_total = 0;
    double max_latency_us = 0.0;
    double sum_latency_us = 0.0;
    double min_success_rate = 1.0;

    auto torque_callback = [&](const franka::RobotState& state, franka::Duration /*period*/) -> franka::Torques {
      const auto t_start = std::chrono::steady_clock::now();

      if (state.control_command_success_rate < min_success_rate) {
        min_success_rate = state.control_command_success_rate;
      }

      const bool finish_now = (step >= plan.size()) || g_stop_requested.load(std::memory_order_relaxed);
      const std::size_t idx = (step < plan.size()) ? step : (plan.size() - 1);
      const auto& pt = plan[idx];

      // 1. Dinámica exacta del Panda desde libfranka (sin gravedad g(q), compensada por el firmware)
      const panda_ctrl::Mat7x7ColMajor mass = model.mass(state);
      const panda_ctrl::Vec7 coriolis = model.coriolis(state);

      panda_ctrl::Vec7 e{}, de{};
      for (std::size_t j = 0; j < 7; ++j) {
        e[j] = pt.q_d[j] - state.q[j];
        de[j] = pt.dq_d[j] - state.dq[j];
      }

      // Ley Maestra de Par Calculado sin gravedad (siempre disponible como target o supervisor)
      const panda_ctrl::Vec7 tau_cpp = panda_ctrl::compute_master_torque(
          mass, coriolis, state.q, state.dq, pt.q_d, pt.dq_d, pt.ddq_d);

      panda_ctrl::Vec7 tau_fpga{};
      uint8_t crc_ok = 1;

      // 2. Intercambio síncrono UDP en modos INT8 (38B/17B) o FP32 puro (143B/31B)
      if (is_int8_udp || is_fp32_udp) {
        bool ok = false;
        if (is_int8_udp) {
          input_scaler.quantize_to_int8(state.q, state.dq, e, de, pt.ddq_d, q_in_buf);
          panda_ctrl::pack_pc_to_fpga(q_in_buf, tx_pkt);
          ok = fpga_udp.exchange(tx_pkt, tau_fpga, 350);
        } else {
          panda_ctrl::pack_pc_to_fp32(state.q, state.dq, e, de, pt.ddq_d, tx_fp32_pkt);
          ok = fpga_udp.exchange_fp32(tx_fp32_pkt, tau_fpga, 350);
        }
        if (ok) {
          last_valid_fpga_tau = tau_fpga;
          consecutive_bad_packets = 0;
          crc_ok = 1;
        } else {
          tau_fpga = last_valid_fpga_tau;
          consecutive_bad_packets++;
          bad_packet_total++;
          crc_ok = 0;
        }
      }

      // 3. Selección del par comandado + Salvaguardas Activas en Fase 4 (Crossfade + Watchdog)
      panda_ctrl::Vec7 tau_desired = tau_cpp;
      if (mode == RunMode::kClassicCollect) {
        // En recolección, sumamos la perturbación suave solo a la planta (target sigue siendo tau_cpp)
        for (std::size_t j = 0; j < 7; ++j) {
          tau_desired[j] = tau_cpp[j] + pt.pert_tau[j];
        }
      } else if (is_nn_control) {
        // Durante homing inicial mantenemos control analítico C++; el crossfade arranca tras homing
        const bool in_homing = (pt.traj_type == panda_ctrl::TrajType::kHoming);
        if (!in_homing && !watchdog_tripped) {
          // Verificar Software Watchdog: |tau_fpga - tau_cpp| > 5.0 (J1-J4) / 2.5 (J5-J7) o 3 paquetes fallidos
          bool diff_exceeded = false;
          for (std::size_t j = 0; j < 7; ++j) {
            if (std::abs(tau_fpga[j] - tau_cpp[j]) > panda_ctrl::kWatchdogTauDiff[j]) {
              diff_exceeded = true;
              break;
            }
          }
          if (diff_exceeded || consecutive_bad_packets >= 3) {
            watchdog_tripped = true;
          } else {
            // Crossfade gradual de 3.0 s (alpha: 0.0 -> 1.0)
            alpha = std::min(1.0, alpha + panda_ctrl::kDt / 3.0);
          }
        }
        if (watchdog_tripped) {
          // Regresar suavemente alpha -> 0.0 en 0.5 s bajo control analítico sin golpear frenos
          alpha = std::max(0.0, alpha - panda_ctrl::kDt / 0.5);
        }
        for (std::size_t j = 0; j < 7; ++j) {
          tau_desired[j] = (1.0 - alpha) * tau_cpp[j] + alpha * tau_fpga[j];
        }
      }

      // 4. Límite estricto obligatorio de derivada de par (franka::kMaxTorqueRate = 1000 Nm/s)
      const std::array<double, 7> tau_safe = franka::limitRate(
          franka::kMaxTorqueRate, tau_desired, state.tau_J_d);

      const auto t_end = std::chrono::steady_clock::now();
      const double lat_us =
          std::chrono::duration<double, std::micro>(t_end - t_start).count();
      if (lat_us > max_latency_us) max_latency_us = lat_us;
      sum_latency_us += lat_us;

      // 5. Registro en buffer RAM pre-reservado (cero asignaciones)
      if (step < logs.size()) {
        auto& rec = logs[step];
        rec.step = static_cast<uint32_t>(step);
        rec.trajectory_id = pt.trajectory_id;
        rec.traj_type = pt.traj_type;
        rec.excited_error = pt.excited_error;
        rec.crc_ok = crc_ok;
        rec.watchdog_tripped = watchdog_tripped ? 1 : 0;
        rec.alpha = static_cast<float>(alpha);
        rec.latency_us = static_cast<float>(lat_us);
        for (std::size_t j = 0; j < 7; ++j) {
          rec.q[j] = static_cast<float>(state.q[j]);
          rec.dq[j] = static_cast<float>(state.dq[j]);
          rec.e[j] = static_cast<float>(e[j]);
          rec.de[j] = static_cast<float>(de[j]);
          rec.ddq_d[j] = static_cast<float>(pt.ddq_d[j]);
          rec.tau_maestro[j] = static_cast<float>(tau_cpp[j]);
          rec.tau_fpga[j] = static_cast<float>(tau_fpga[j]);
          rec.tau_sent[j] = static_cast<float>(tau_safe[j]);
          rec.q_d[j] = static_cast<float>(pt.q_d[j]);
          rec.dq_d[j] = static_cast<float>(pt.dq_d[j]);
        }
        logged_steps = step + 1;
      }

      step++;

      franka::Torques output(tau_safe);
      if (finish_now) {
        return franka::MotionFinished(output);
      }
      return output;
    };

    const auto res_start = panda_metrics::take_resource_snapshot();
    const auto wall_start = std::chrono::steady_clock::now();

    try {
      robot.control(torque_callback);
    } catch (const franka::ControlException& ex) {
      std::cerr << "\n[ADVERTENCIA] Excepcion de control de libfranka en paso " << step
                << ": " << ex.what() << "\n"
                << "Guardando igualmente los " << logged_steps << " pasos grabados antes de salir...\n";
    }

    const auto wall_end = std::chrono::steady_clock::now();
    const auto res_end = panda_metrics::take_resource_snapshot();
    const double wall_sec = std::chrono::duration<double>(wall_end - wall_start).count();
    const double cpu_sec = std::max(0.0, res_end.cpu_sec - res_start.cpu_sec);
    const double cpu_pct = (wall_sec > 1e-6) ? (100.0 * cpu_sec / wall_sec) : 0.0;
    const bool has_rapl = res_start.has_rapl && res_end.has_rapl && (res_end.rapl_pkg_uj >= res_start.rapl_pkg_uj);
    const double pkg_j = has_rapl ? (static_cast<double>(res_end.rapl_pkg_uj - res_start.rapl_pkg_uj) * 1e-6) : 0.0;
    const double pkg_w = (has_rapl && wall_sec > 0.1) ? (pkg_j / wall_sec) : 0.0;

    // FLOPs por ciclo del lado cliente ./panda_controller (excl. librerias internas de libfranka)
    const uint64_t client_ctrl_flops_per_cycle =
        is_int8_udp ? panda_metrics::kInt8BoundaryFlopsPerCycle
                    : (is_fp32_udp ? 0ULL : panda_metrics::kClassicAlgFlopsPerCycle);

    const double avg_lat = (logged_steps > 0) ? (sum_latency_us / static_cast<double>(logged_steps)) : 0.0;
    std::cout << "\n=== RESUMEN DE SESION FISICA (" << mode_str << ") ===\n"
              << "  Pasos grabados (1 kHz)       : " << logged_steps << " ("
              << (static_cast<double>(logged_steps) / 1000.0) << " s)\n"
              << "  Latencia callback media/max  : " << avg_lat << " / " << max_latency_us << " us\n"
              << "  Uso de CPU proceso (%CPU)    : " << cpu_pct << " % (cpu=" << cpu_sec
              << " s / wall=" << wall_sec << " s)\n"
              << "  Memoria RAM (MaxRSS / VmRSS) : " << res_end.max_rss_kb << " / " << res_end.vm_rss_kb << " KB\n"
              << "  Hilos activos (Threads)      : " << res_end.threads << "\n"
              << "  FLOPs cliente/ciclo (alg.)   : " << client_ctrl_flops_per_cycle
              << (is_int8_udp ? " (solo frontera cuantizacion; 0 FLOPs en FPGA/INT8)" : "") << "\n"
              << "  Min command_success_rate     : " << min_success_rate << "\n"
              << "  Paquetes UDP fallidos/CRC    : " << bad_packet_total << "\n"
              << "  Watchdog disparado           : " << (watchdog_tripped ? "SI" : "NO") << "\n";
    if (has_rapl && wall_sec > 0.1) {
      std::cout << "  Energia CPU Intel RAPL (pkg) : " << pkg_j << " J ("
                << pkg_w << " W promedio en " << wall_sec << " s)\n";
    }

    // Guardar métricas de sistema/recursos junto al CSV (<out_csv>.stats.json)
    {
      const std::string stats_path = out_csv + ".stats.json";
      std::ofstream sfs(stats_path);
      if (sfs.is_open()) {
        sfs << "{\n"
            << "  \"mode\": \"" << mode_str << "\",\n"
            << "  \"csv_file\": \"" << out_csv << "\",\n"
            << "  \"logged_steps\": " << logged_steps << ",\n"
            << "  \"wall_sec\": " << wall_sec << ",\n"
            << "  \"cpu_sec\": " << cpu_sec << ",\n"
            << "  \"cpu_usage_pct\": " << cpu_pct << ",\n"
            << "  \"max_rss_kb\": " << res_end.max_rss_kb << ",\n"
            << "  \"vm_rss_kb\": " << res_end.vm_rss_kb << ",\n"
            << "  \"vm_peak_kb\": " << res_end.vm_peak_kb << ",\n"
            << "  \"threads\": " << res_end.threads << ",\n"
            << "  \"client_alg_flops_per_cycle\": " << client_ctrl_flops_per_cycle << ",\n"
            << "  \"latency_mean_us\": " << avg_lat << ",\n"
            << "  \"latency_max_us\": " << max_latency_us << ",\n"
            << "  \"min_success_rate\": " << min_success_rate << ",\n"
            << "  \"bad_packets\": " << bad_packet_total << ",\n"
            << "  \"watchdog_tripped\": " << (watchdog_tripped ? "true" : "false") << ",\n"
            << "  \"rapl_available\": " << (has_rapl ? "true" : "false") << ",\n"
            << "  \"rapl_pkg_j\": " << pkg_j << ",\n"
            << "  \"rapl_avg_w\": " << pkg_w << "\n"
            << "}\n";
        std::cout << "  Metricas de recursos guardadas en: " << stats_path << "\n";
      }
    }

    if (logged_steps > 0) {
      std::cout << "Escribiendo CSV en " << out_csv << "...\n";
      if (panda_ctrl::write_logs_to_csv(out_csv, logs, logged_steps)) {
        std::cout << "CSV guardado correctamente (" << logged_steps << " filas).\n";
      } else {
        std::cerr << "Error al escribir el archivo CSV: " << out_csv << "\n";
        return 1;
      }
    }
    return 0;
  } catch (const franka::Exception& ex) {
    std::cerr << "Error de libfranka: " << ex.what() << "\n";
    return 1;
  } catch (const std::exception& ex) {
    std::cerr << "Error: " << ex.what() << "\n";
    return 1;
  }
}
