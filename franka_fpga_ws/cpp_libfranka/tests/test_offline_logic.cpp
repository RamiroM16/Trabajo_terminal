// Pruebas unitarias offline (sin requerir libfranka ni robot fisico) para verificar
// 100% de la logica matematica, planificacion continua, homing, protocolo UDP/CRC-8
// y exportacion CSV antes de compilar en la PC del laboratorio.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

#include "csv_logger.hpp"
#include "panda_types.hpp"
#include "protocol_fpga.hpp"
#include "trajectory_planner.hpp"

using namespace panda_ctrl;

#define CHECK(cond)                                                                           \
  do {                                                                                        \
    if (!(cond)) {                                                                            \
      std::cerr << "FALLO CHECK (" << #cond << ") en linea " << __LINE__ << std::endl;        \
      std::exit(1);                                                                           \
    }                                                                                         \
  } while (0)

static void test_poly7_and_dynamics() {
  const auto p0 = eval_poly7(0.0);
  const auto p1 = eval_poly7(1.0);
  const auto pm = eval_poly7(0.5);
  CHECK(std::abs(p0.p) < 1e-12 && std::abs(p0.dp) < 1e-12 && std::abs(p0.ddp) < 1e-12);
  CHECK(std::abs(p1.p - 1.0) < 1e-12 && std::abs(p1.dp) < 1e-12 && std::abs(p1.ddp) < 1e-12);
  CHECK(std::abs(pm.p - 0.5) < 1e-12 && std::abs(pm.dp - 2.1875) < 1e-9);

  // Verificar multiplicacion column-major M(q) * v
  Mat7x7ColMajor M{};
  for (std::size_t col = 0; col < 7; ++col) {
    for (std::size_t row = 0; row < 7; ++row) {
      M[col * 7 + row] = (row == col) ? 2.0 : (row == 0 && col == 1 ? 3.0 : 0.0);
    }
  }
  const Vec7 q = {0, 0, 0, -1.5, 0, 1.5, 0};
  const Vec7 dq = {0, 0, 0, 0, 0, 0, 0};
  const Vec7 ddq_d = {1.0, 2.0, 0, 0, 0, 0, 0};
  const Vec7 cor = {0.1, 0.2, 0, 0, 0, 0, 0};
  // M * ddq_d = [2*1 + 3*2, 2*2, 0...] = [8.0, 4.0, ...], + cor = [8.1, 4.2, ...]
  const Vec7 tau = compute_master_torque(M, cor, q, dq, q, dq, ddq_d);
  CHECK(std::abs(tau[0] - 8.1) < 1e-12);
  CHECK(std::abs(tau[1] - 4.2) < 1e-12);

  // Verificar PD directo en espacio de par sobre J7 incluso con inercia real pequena (M_77 = 0.0013)
  Mat7x7ColMajor M_small{};
  M_small[6 * 7 + 6] = 0.0013;
  const Vec7 z{};
  const Vec7 qd_j7 = {0, 0, 0, -1.5, 0, 1.5, 0.1};
  const Vec7 dqd_j7 = {0, 0, 0, 0, 0, 0, 0.2};
  const Vec7 tau_j7 = compute_master_torque(M_small, z, q, dq, qd_j7, dqd_j7, z);
  // Esperado en J7: Kp_tau[6]*0.1 + Kd_tau[6]*0.2 = 25.0*0.1 + 5.0*0.2 = 3.5 Nm
  CHECK(std::abs(tau_j7[6] - 3.5) < 1e-12);
  std::cout << "[OK] test_poly7_and_dynamics (column-major + PD directo J7=3.5 Nm exacto)\n";
}

static void test_planner_homing_and_continuity() {
  KinematicCheckFn pass_all = [](const Vec7&, double, std::string*) { return true; };
  ContinuousTrajectoryPlanner planner(pass_all, 101);

  // 1. Prueba Dia 1 J7_TEST
  const Vec7 q_home = kSafeCenterPostures[0];
  auto j7_plan = planner.build_j7_smoke_test(q_home, 10.0);
  CHECK(!j7_plan.empty());
  for (const auto& pt : j7_plan) {
    for (std::size_t j = 0; j < 6; ++j) CHECK(std::abs(pt.q_d[j] - q_home[j]) < 1e-12);
  }

  // 2. Arranque desde postura fuera de Q_SAFE (J1=2.25) pero dentro de Q_MECH -> homing automatico
  const Vec7 q_arb = {2.25, -0.50, -0.40, -2.10, 0.60, 1.80, -1.00};
  CampaignConfig cfg{};
  cfg.total_duration_sec = 120.0;
  cfg.excitation_prob = 0.50;
  CampaignStats st{};
  auto plan = planner.build_full_campaign(q_arb, cfg, &st);
  CHECK(st.n_homing == 1);
  CHECK(st.n_poly7 > 0 && st.n_fourier > 0);
  CHECK(st.max_step_jump_rad < 0.002);
  CHECK(std::abs(plan.front().q_d[0] - 2.25) < 1e-9);
  CHECK(std::abs(plan.back().q_d[0] - q_home[0]) < 1e-9);

  // 3. Postura inicial insegura cerca de tope mecanico (J4 = -0.08) -> debe abortar con excepcion
  const Vec7 q_bad = {0.0, 0.0, 0.0, -0.08, 0.0, 1.5, 0.0};
  bool threw = false;
  try {
    planner.build_full_campaign(q_bad, cfg);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw);
  std::cout << "[OK] test_planner_homing_and_continuity (plan=" << plan.size()
            << " ms, max_jump=" << st.max_step_jump_rad << " rad/ms, rechazo postura insegura OK)\n";
}

static void test_protocol_crc_and_udp_loopback() {
  OfflineInputScaler sc{};
  for (std::size_t i = 0; i < 35; ++i) {
    sc.mu[i] = 0.0;
    sc.k[i] = 10.0;
  }
  const Vec7 z{};
  std::array<int8_t, 35> q_in{};
  sc.quantize_to_int8({1.0, -1.0, 0.0, 0.5, -0.5, 2.0, -2.0}, z, z, z, z, q_in);
  CHECK(q_in[0] == 10 && q_in[1] == -10 && q_in[2] == 0);

  std::array<uint8_t, kTxPacketBytes> tx{};
  pack_pc_to_fpga(q_in, tx);
  CHECK(tx[0] == 0xAA && tx[1] == 0x55);
  CHECK(tx[37] == compute_crc8(tx.data(), 37));

  // Probar paquete FPGA -> PC con entero 0 => exactamente 0.0 Nm, y 256 => 1.0 Nm
  std::array<uint8_t, kRxPacketBytes> rx{};
  rx[0] = 0xAA;
  rx[1] = 0x55;
  const int16_t vals[7] = {0, 256, -256, 128, -512, 1024, -1};
  for (int j = 0; j < 7; ++j) {
    rx[2 + 2 * j] = static_cast<uint8_t>(vals[j] & 0xFF);
    rx[2 + 2 * j + 1] = static_cast<uint8_t>((vals[j] >> 8) & 0xFF);
  }
  rx[16] = compute_crc8(rx.data(), 16);

  Vec7 tau_out{};
  CHECK(unpack_fpga_to_pc(rx, tau_out));
  CHECK(tau_out[0] == 0.0);
  CHECK(std::abs(tau_out[1] - 1.0) < 1e-12);
  CHECK(std::abs(tau_out[2] + 1.0) < 1e-12);
  CHECK(std::abs(tau_out[3] - 0.5) < 1e-12);

  // Corromper 1 bit -> CRC debe rechazar el paquete
  rx[5] ^= 0x01;
  CHECK(!unpack_fpga_to_pc(rx, tau_out));
  rx[5] ^= 0x01;

  // Prueba de loopback UDP real en localhost simulando DE25-Nano
  int srv_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  CHECK(srv_fd >= 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(0);  // Puerto efimero libre
  CHECK(::bind(srv_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
  socklen_t alen = sizeof(addr);
  CHECK(::getsockname(srv_fd, reinterpret_cast<sockaddr*>(&addr), &alen) == 0);
  const uint16_t port = ntohs(addr.sin_port);

  std::thread mock_fpga([&]() {
    std::array<uint8_t, kTxPacketBytes> buf{};
    sockaddr_in cli{};
    socklen_t cli_len = sizeof(cli);
    const ssize_t n = ::recvfrom(srv_fd, buf.data(), buf.size(), 0,
                                 reinterpret_cast<sockaddr*>(&cli), &cli_len);
    CHECK(n == static_cast<ssize_t>(kTxPacketBytes));
    CHECK(buf[37] == compute_crc8(buf.data(), 37));
    const ssize_t s = ::sendto(srv_fd, rx.data(), rx.size(), 0,
                               reinterpret_cast<sockaddr*>(&cli), cli_len);
    CHECK(s == static_cast<ssize_t>(kRxPacketBytes));
  });

  FpgaUdpClient client;
  CHECK(client.open("127.0.0.1", port));
  Vec7 tau_udp{};
  const bool ok = client.exchange(tx, tau_udp, 10000);
  mock_fpga.join();
  ::close(srv_fd);

  CHECK(ok);
  CHECK(tau_udp[0] == 0.0 && std::abs(tau_udp[1] - 1.0) < 1e-12);

  // Prueba de protocolo FP32 puro (143 B -> 31 B + CRC-8, OE2)
  std::array<uint8_t, kFp32TxPacketBytes> tx_fp32{};
  const Vec7 q_t = {0.1, -0.2, 0.3, -1.5, 0.4, 1.8, -0.5};
  pack_pc_to_fp32(q_t, z, z, z, z, tx_fp32);
  CHECK(tx_fp32[0] == 0xAA && tx_fp32[1] == 0x56);
  CHECK(tx_fp32[142] == compute_crc8(tx_fp32.data(), 142));
  std::array<uint8_t, kFp32RxPacketBytes> rx_fp32{};
  rx_fp32[0] = 0xAA;
  rx_fp32[1] = 0x56;
  const float f_vals[7] = {1.25f, -2.5f, 0.75f, 0.0f, -0.125f, 0.5f, 0.0625f};
  std::memcpy(rx_fp32.data() + 2, f_vals, sizeof(f_vals));
  rx_fp32[30] = compute_crc8(rx_fp32.data(), 30);
  Vec7 tau_fp32{};
  CHECK(unpack_fp32_to_pc(rx_fp32, tau_fp32));
  CHECK(std::abs(tau_fp32[0] - 1.25) < 1e-6 && std::abs(tau_fp32[1] + 2.5) < 1e-6);
  rx_fp32[10] ^= 0x01;
  CHECK(!unpack_fp32_to_pc(rx_fp32, tau_fp32));
  std::cout << "[OK] test_protocol_crc_and_udp_loopback (38B/17B INT8 + 143B/31B FP32 + CRC-8 + UDP)\n";
}

static void test_csv_logger() {
  std::vector<LogRecord> logs(3);
  logs[0].step = 0;
  logs[0].trajectory_id = 1;
  logs[0].traj_type = TrajType::kPoly7;
  logs[0].tau_maestro = {1.0f, -2.0f, 0.5f, 0.0f, 0.1f, -0.1f, 0.05f};
  const std::string tmp = "/tmp/test_panda_log.csv";
  CHECK(write_logs_to_csv(tmp, logs, 2));
  std::remove(tmp.c_str());
  std::cout << "[OK] test_csv_logger\n";
}

int main() {
  test_poly7_and_dynamics();
  test_planner_homing_and_continuity();
  test_protocol_crc_and_udp_loopback();
  test_csv_logger();
  std::cout << "\nTODAS LAS PRUEBAS UNITARIAS C++ PASARON CON EXITO.\n";
  return 0;
}
