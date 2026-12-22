// Servidor UDP C++17 de ultra-baja latencia (< 30 us) con dos modos exactos:
//   --mode int8 : Emulador bit-exacto (0 LSB idéntico a la FPGA DE25-Nano).
//                 Lee directamente arch_params.svh + fc*_w.mem + fc*_b.mem.
//                 Protocolo: 38 B (0xAA 0x55 + 35 int8 + CRC-8) -> 17 B (7 int16 + CRC-8).
//   --mode fp32 : ANN pura en punto flotante FP32 (OE2 TT2: 2.o punto de referencia).
//                 Lee fp32_model.bin.
//                 Protocolo: 143 B (0xAA 0x56 + 35 float32 + CRC-8) -> 31 B (7 float32 + CRC-8).
//
// Cero asignaciones dinámicas dentro del lazo UDP.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

#include "nn_inference_engine.hpp"
#include "protocol_fpga.hpp"

namespace {

std::atomic<bool> g_stop{false};

void sig_handler(int /*s*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

void print_usage(const char* prog) {
  std::cout
      << "Uso: " << prog << " --mode <int8|fp32> --arch-dir <carpeta> [opciones]\n"
      << "  --mode <int8|fp32>   int8: emulador bit-exacto FPGA (38B/17B)\n"
      << "                       fp32: ANN punto flotante pura OE2 (143B/31B)\n"
      << "  --arch-dir <dir>     Carpeta con .mem/arch_params.svh/fp32_model.bin\n"
      << "                       (ej. ../../fpga/generated_real_v2/A4)\n"
      << "  --port <puerto>      Puerto UDP de escucha (default: 5005)\n"
      << "  --self-test          Ejecuta verificacion contra vectores dorados y sale\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string mode;
  std::string arch_dir;
  uint16_t port = 5005;
  bool self_test_only = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--mode" && i + 1 < argc) {
      mode = argv[++i];
    } else if (arg == "--arch-dir" && i + 1 < argc) {
      arch_dir = argv[++i];
    } else if (arg == "--port" && i + 1 < argc) {
      port = static_cast<uint16_t>(std::stoul(argv[++i]));
    } else if (arg == "--self-test") {
      self_test_only = true;
    } else {
      print_usage(argv[0]);
      return 1;
    }
  }

  if ((mode != "int8" && mode != "fp32") || arch_dir.empty()) {
    print_usage(argv[0]);
    return 1;
  }

  panda_nn::Int8BitExactEngine int8_eng;
  panda_nn::Fp32PureEngine fp32_eng;
  std::string err;

  if (mode == "int8") {
    if (!int8_eng.load_from_dir(arch_dir, &err)) {
      std::cerr << "[ERROR] Carga INT8 fallo: " << err << "\n";
      return 1;
    }
    int n_vec = 0, max_err = 0;
    const bool ok = int8_eng.self_test(arch_dir, n_vec, max_err);
    std::cout << "[SELF-TEST INT8] " << arch_dir << " | vectores=" << n_vec
              << " (" << (n_vec * 7) << " salidas) | MaxErr=" << max_err
              << " LSB | " << (ok ? "PASS_0_LSB" : "FAIL") << "\n";
    if (!ok) return 1;
  } else {
    if (!fp32_eng.load_from_dir(arch_dir, &err)) {
      std::cerr << "[ERROR] Carga FP32 fallo: " << err << "\n";
      return 1;
    }
    int n_vec = 0;
    float max_err = 0.0f;
    const bool ok = fp32_eng.self_test(arch_dir, n_vec, max_err);
    std::cout << "[SELF-TEST FP32] " << arch_dir << " | vectores=" << n_vec
              << " (" << (n_vec * 7) << " salidas) | MaxErr=" << max_err
              << " Nm | " << (ok ? "PASS_FP32" : "FAIL") << "\n";
    if (!ok) return 1;
  }

  if (self_test_only) return 0;

  std::signal(SIGINT, sig_handler);
  std::signal(SIGTERM, sig_handler);

  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    std::cerr << "[ERROR] No se pudo crear socket UDP.\n";
    return 1;
  }

  int reuse = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  timeval rcv_tv{};
  rcv_tv.tv_sec = 0;
  rcv_tv.tv_usec = 200000;  // 200 ms para responder rápido a Ctrl+C
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons(port);
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    std::cerr << "[ERROR] No se pudo enlazar puerto UDP " << port << "\n";
    ::close(fd);
    return 1;
  }

  std::cout << "[nn_udp_server] Escuchando UDP 0.0.0.0:" << port
            << " | modo=" << mode << " | arch=" << arch_dir << "\n"
            << "                Presiona Ctrl+C para detener y ver resumen de latencia.\n";

  std::array<uint8_t, 256> rx_buf{};
  std::array<uint8_t, panda_ctrl::kRxPacketBytes> tx_i8{};
  std::array<uint8_t, panda_ctrl::kFp32RxPacketBytes> tx_f32{};
  std::array<int8_t, 35> in_i8{};
  std::array<int16_t, 7> out_i16{};
  float in_f32[35]{};
  float out_f32[7]{};

  uint64_t ok_pkts = 0;
  uint64_t bad_pkts = 0;
  double sum_inf_us = 0.0;
  double max_inf_us = 0.0;

  while (!g_stop.load(std::memory_order_relaxed)) {
    sockaddr_in cli{};
    socklen_t cli_len = sizeof(cli);
    const ssize_t n = ::recvfrom(
        fd, rx_buf.data(), rx_buf.size(), 0,
        reinterpret_cast<sockaddr*>(&cli), &cli_len);
    if (n <= 0) continue;

    if (mode == "int8") {
      if (n != static_cast<ssize_t>(panda_ctrl::kTxPacketBytes) ||
          rx_buf[0] != panda_ctrl::kFrameHeader0 ||
          rx_buf[1] != panda_ctrl::kFrameHeader1 ||
          rx_buf[37] != panda_ctrl::compute_crc8(rx_buf.data(), 37)) {
        bad_pkts++;
        continue;
      }
      for (std::size_t i = 0; i < 35; ++i) in_i8[i] = static_cast<int8_t>(rx_buf[2 + i]);

      const auto t0 = std::chrono::steady_clock::now();
      int8_eng.infer(in_i8, out_i16);
      const auto t1 = std::chrono::steady_clock::now();
      const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
      sum_inf_us += us;
      if (us > max_inf_us) max_inf_us = us;

      tx_i8[0] = panda_ctrl::kFrameHeader0;
      tx_i8[1] = panda_ctrl::kFrameHeader1;
      for (std::size_t j = 0; j < 7; ++j) {
        tx_i8[2 + 2 * j] = static_cast<uint8_t>(out_i16[j] & 0xFF);
        tx_i8[2 + 2 * j + 1] = static_cast<uint8_t>((out_i16[j] >> 8) & 0xFF);
      }
      tx_i8[16] = panda_ctrl::compute_crc8(tx_i8.data(), 16);
      ::sendto(fd, tx_i8.data(), tx_i8.size(), 0,
               reinterpret_cast<sockaddr*>(&cli), cli_len);
      ok_pkts++;
    } else {
      if (n != static_cast<ssize_t>(panda_ctrl::kFp32TxPacketBytes) ||
          rx_buf[0] != panda_ctrl::kFrameHeader0 ||
          rx_buf[1] != panda_ctrl::kFp32Header1 ||
          rx_buf[142] != panda_ctrl::compute_crc8(rx_buf.data(), 142)) {
        bad_pkts++;
        continue;
      }
      std::memcpy(in_f32, rx_buf.data() + 2, sizeof(in_f32));

      const auto t0 = std::chrono::steady_clock::now();
      fp32_eng.infer(in_f32, out_f32);
      const auto t1 = std::chrono::steady_clock::now();
      const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
      sum_inf_us += us;
      if (us > max_inf_us) max_inf_us = us;

      tx_f32[0] = panda_ctrl::kFrameHeader0;
      tx_f32[1] = panda_ctrl::kFp32Header1;
      std::memcpy(tx_f32.data() + 2, out_f32, sizeof(out_f32));
      tx_f32[30] = panda_ctrl::compute_crc8(tx_f32.data(), 30);
      ::sendto(fd, tx_f32.data(), tx_f32.size(), 0,
               reinterpret_cast<sockaddr*>(&cli), cli_len);
      ok_pkts++;
    }
  }

  ::close(fd);
  const double avg_us = (ok_pkts > 0) ? (sum_inf_us / static_cast<double>(ok_pkts)) : 0.0;
  std::cout << "\n[nn_udp_server] Detenido | pkts_ok=" << ok_pkts
            << " | pkts_bad=" << bad_pkts
            << " | inferencia media=" << avg_us << " us | max=" << max_inf_us << " us\n";
  return 0;
}
