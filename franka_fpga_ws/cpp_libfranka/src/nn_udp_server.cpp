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
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "nn_inference_engine.hpp"
#include "protocol_fpga.hpp"
#include "sys_metrics.hpp"

namespace {

std::atomic<bool> g_stop{false};

void sig_handler(int /*s*/) {
  g_stop.store(true, std::memory_order_relaxed);
}

void print_usage(const char* prog) {
  std::cout
      << "Uso: " << prog << " --mode <int8|int6|int4|fp32> --arch-dir <carpeta> [opciones]\n"
      << "  --mode <int8|int6|int4|fp32>  int8/int6/int4: motor entero bit-exacto 0 LSB (38B/17B)\n"
      << "                                fp32: ANN punto flotante pura OE2 (143B/31B)\n"
      << "  --arch-dir <dir>     Carpeta con .mem/arch_params.svh/fp32_model.bin\n"
      << "                       (ej. ../../fpga/generated_real_v3_int6/A4)\n"
      << "  --port <puerto>      Puerto UDP de escucha (default: 5005)\n"
      << "  --stats-json <path>  Archivo JSON de metricas CPU/RAM/hilos/FLOPs al salir\n"
      << "  --self-test          Ejecuta verificacion contra vectores dorados y sale\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string mode;
  std::string arch_dir;
  std::string stats_json;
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
    } else if (arg == "--stats-json" && i + 1 < argc) {
      stats_json = argv[++i];
    } else if (arg == "--self-test") {
      self_test_only = true;
    } else {
      print_usage(argv[0]);
      return 1;
    }
  }

  const bool is_int_mode = (mode == "int8" || mode == "int6" || mode == "int4");
  if ((!is_int_mode && mode != "fp32") || arch_dir.empty()) {
    print_usage(argv[0]);
    return 1;
  }

  panda_nn::Int8BitExactEngine int8_eng;
  panda_nn::Fp32PureEngine fp32_eng;
  std::string err;

  if (is_int_mode) {
    if (!int8_eng.load_from_dir(arch_dir, &err)) {
      std::cerr << "[ERROR] Carga entera fallo: " << err << "\n";
      return 1;
    }
    int n_vec = 0, max_err = 0;
    const bool ok = int8_eng.self_test(arch_dir, n_vec, max_err);
    std::cout << "[SELF-TEST INT" << int8_eng.weight_bits() << " (W" << int8_eng.weight_bits()
              << "/A" << int8_eng.act_bits() << "/X" << int8_eng.input_bits() << ")] " << arch_dir
              << " | vectores=" << n_vec << " (" << (n_vec * 7) << " salidas) | MaxErr=" << max_err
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

  const auto res_start = panda_metrics::take_resource_snapshot();
  const auto wall_start = std::chrono::steady_clock::now();

  while (!g_stop.load(std::memory_order_relaxed)) {
    sockaddr_in cli{};
    socklen_t cli_len = sizeof(cli);
    const ssize_t n = ::recvfrom(
        fd, rx_buf.data(), rx_buf.size(), 0,
        reinterpret_cast<sockaddr*>(&cli), &cli_len);
    if (n <= 0) continue;

    if (is_int_mode) {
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
  const auto wall_end = std::chrono::steady_clock::now();
  const auto res_end = panda_metrics::take_resource_snapshot();
  const double wall_sec = std::chrono::duration<double>(wall_end - wall_start).count();
  const double cpu_sec = std::max(0.0, res_end.cpu_sec - res_start.cpu_sec);
  const double cpu_pct = (wall_sec > 1e-6) ? (100.0 * cpu_sec / wall_sec) : 0.0;
  const double avg_us = (ok_pkts > 0) ? (sum_inf_us / static_cast<double>(ok_pkts)) : 0.0;

  const uint64_t flops_inf = (mode == "fp32") ? fp32_eng.flops_per_inf() : int8_eng.flops_per_inf();
  const uint64_t intops_inf = (mode == "fp32") ? fp32_eng.intops_per_inf() : int8_eng.intops_per_inf();
  const std::size_t model_bytes = (mode == "fp32") ? fp32_eng.fp32_bytes() : int8_eng.bram_bytes();
  const uint64_t total_flops = ok_pkts * flops_inf;
  const uint64_t total_intops = ok_pkts * intops_inf;

  // Extraer nombre corto de arquitectura (ej. "A4") y marca temporal para no sobreescribir corridas
  std::string arch_name = arch_dir;
  while (!arch_name.empty() && arch_name.back() == '/') arch_name.pop_back();
  const auto last_sl = arch_name.find_last_of('/');
  if (last_sl != std::string::npos) arch_name = arch_name.substr(last_sl + 1);
  if (arch_name.empty()) arch_name = "arch";

  const std::time_t now_t = std::time(nullptr);
  char ts_buf[32]{};
  if (const std::tm* lt = std::localtime(&now_t)) {
    std::strftime(ts_buf, sizeof(ts_buf), "%Y%m%d_%H%M%S", lt);
  }
  const std::string ts_str = (ts_buf[0] != '\0') ? std::string(ts_buf) : "run";

  std::cout << "\n=== RESUMEN SERVIDOR UDP (" << mode << " | " << arch_name << ") ===\n"
            << "  Paquetes OK / fallidos       : " << ok_pkts << " / " << bad_pkts << "\n"
            << "  Inferencia media / max       : " << avg_us << " / " << max_inf_us << " us\n"
            << "  Tamano modelo en memoria     : " << (static_cast<double>(model_bytes) / 1024.0) << " KB\n"
            << "  FLOPs por inferencia (nucleo): " << flops_inf << " (totales=" << total_flops << ")\n"
            << "  INT-OPs por inferencia       : " << intops_inf << " (totales=" << total_intops << ")\n"
            << "  Uso de CPU proceso (%CPU)    : " << cpu_pct << " % (cpu=" << cpu_sec << " s / wall=" << wall_sec << " s)\n"
            << "  Memoria RAM (MaxRSS / VmRSS) : " << res_end.max_rss_kb << " / " << res_end.vm_rss_kb << " KB\n"
            << "  Hilos activos (Threads)      : " << res_end.threads << "\n";

  if (stats_json.empty()) {
    stats_json = "nn_server_" + mode + "_" + arch_name + "_" + ts_str + ".stats.json";
  }
  std::ofstream jfs(stats_json);
  if (jfs.is_open()) {
    jfs << "{\n"
        << "  \"timestamp\": \"" << ts_str << "\",\n"
        << "  \"mode\": \"" << mode << "\",\n"
        << "  \"arch_name\": \"" << arch_name << "\",\n"
        << "  \"arch_dir\": \"" << arch_dir << "\",\n"
        << "  \"pkts_ok\": " << ok_pkts << ",\n"
        << "  \"pkts_bad\": " << bad_pkts << ",\n"
        << "  \"avg_inf_us\": " << avg_us << ",\n"
        << "  \"max_inf_us\": " << max_inf_us << ",\n"
        << "  \"model_kb\": " << (static_cast<double>(model_bytes) / 1024.0) << ",\n"
        << "  \"flops_per_inf\": " << flops_inf << ",\n"
        << "  \"intops_per_inf\": " << intops_inf << ",\n"
        << "  \"total_flops\": " << total_flops << ",\n"
        << "  \"total_intops\": " << total_intops << ",\n"
        << "  \"wall_sec\": " << wall_sec << ",\n"
        << "  \"cpu_sec\": " << cpu_sec << ",\n"
        << "  \"cpu_usage_pct\": " << cpu_pct << ",\n"
        << "  \"max_rss_kb\": " << res_end.max_rss_kb << ",\n"
        << "  \"vm_rss_kb\": " << res_end.vm_rss_kb << ",\n"
        << "  \"threads\": " << res_end.threads << "\n"
        << "}\n";
    std::cout << "  Metricas guardadas en        : " << stats_json << "\n";
  }

  // Anexar también a un histórico acumulativo CSV para nunca perder ninguna corrida
  {
    const std::string hist_csv = "nn_server_runs.csv";
    bool need_hdr = false;
    {
      std::ifstream chk(hist_csv);
      need_hdr = (!chk.good() || chk.peek() == std::ifstream::traits_type::eof());
    }
    std::ofstream hfs(hist_csv, std::ios::app);
    if (hfs.is_open()) {
      if (need_hdr) {
        hfs << "timestamp,mode,arch_name,pkts_ok,pkts_bad,avg_inf_us,max_inf_us,model_kb,"
            << "flops_per_inf,intops_per_inf,total_flops,total_intops,wall_sec,cpu_sec,"
            << "cpu_usage_pct,max_rss_kb,vm_rss_kb,threads,stats_json\n";
      }
      hfs << ts_str << "," << mode << "," << arch_name << ","
          << ok_pkts << "," << bad_pkts << ","
          << std::fixed << std::setprecision(4) << avg_us << "," << max_inf_us << ","
          << std::setprecision(2) << (static_cast<double>(model_bytes) / 1024.0) << ","
          << flops_inf << "," << intops_inf << "," << total_flops << "," << total_intops << ","
          << std::setprecision(3) << wall_sec << "," << cpu_sec << ","
          << std::setprecision(2) << cpu_pct << ","
          << res_end.max_rss_kb << "," << res_end.vm_rss_kb << "," << res_end.threads << ","
          << stats_json << "\n";
      std::cout << "  Historico anexado en         : " << hist_csv << "\n";
    }
  }
  return 0;
}
