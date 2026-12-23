// Micro-benchmark aislado de latencia, recursos (RAM/hilos/%CPU), FLOPs vs INT-OPs
// y consumo energético en CPU (Intel RAPL) para OE1 / OE2 / OE4 / OE5:
// Compara N iteraciones a 100% de carga de 1 núcleo entre:
//   1. Ley Maestra Tradicional (algebraica: 140 FLOPs; en robot real se suma libfranka)
//   2. ANN FP32 Pura (Fp32PureEngine)
//   3. QNN INT8 Bit-Exact 0 LSB (Int8BitExactEngine: 0 FLOPs en núcleo!)
//
// Soporta `--only <all|classic|fp32|int8>` para medición aislada de FLOPs hardware
// mediante `perf stat` en la PC del laboratorio (`measure_hw_flops_perf.sh`).

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "nn_inference_engine.hpp"
#include "panda_types.hpp"
#include "sys_metrics.hpp"

namespace {

struct BenchResult {
  std::string name;
  uint64_t iters = 0;
  uint64_t flops_per_inf = 0;
  uint64_t intops_per_inf = 0;
  double wall_sec = 0.0;
  double cpu_sec = 0.0;
  double cpu_pct = 0.0;
  double us_per_inf = 0.0;
  bool has_rapl = false;
  double pkg_j = 0.0;
  double avg_w = 0.0;
  double delta_uj_per_inf = 0.0;
};

void print_row(const BenchResult& r) {
  std::cout << std::left << std::setw(22) << r.name
            << " | " << std::right << std::fixed << std::setprecision(3) << std::setw(8) << r.us_per_inf << " us"
            << " | FLOPs=" << std::setw(7) << r.flops_per_inf
            << " | INT-OPs=" << std::setw(7) << r.intops_per_inf
            << " | CPU=" << std::setprecision(1) << std::setw(5) << r.cpu_pct << "%";
  if (r.has_rapl) {
    std::cout << " | pkg=" << std::setprecision(2) << std::setw(6) << r.avg_w << " W"
              << " | dE/inf=" << std::setw(7) << r.delta_uj_per_inf << " uJ";
  } else {
    std::cout << " | RAPL=N/A";
  }
  std::cout << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string arch_dir;
  std::string csv_path;
  std::string only_mode = "all";
  uint64_t iters = 500000;
  int idle_sec = 5;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--arch-dir" && i + 1 < argc) {
      arch_dir = argv[++i];
    } else if (arg == "--iters" && i + 1 < argc) {
      iters = std::stoull(argv[++i]);
    } else if (arg == "--idle-sec" && i + 1 < argc) {
      idle_sec = std::stoi(argv[++i]);
    } else if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg == "--only" && i + 1 < argc) {
      only_mode = argv[++i];
    } else {
      std::cout << "Uso: " << argv[0]
                << " --arch-dir <dir> [--iters 500000] [--idle-sec 5] [--only all|classic|fp32|int8] [--csv out.csv]\n";
      return 1;
    }
  }
  if (arch_dir.empty() ||
      (only_mode != "all" && only_mode != "classic" && only_mode != "fp32" && only_mode != "int8")) {
    std::cout << "Uso: " << argv[0]
              << " --arch-dir <dir> [--iters 500000] [--idle-sec 5] [--only all|classic|fp32|int8] [--csv out.csv]\n";
    return 1;
  }

  panda_nn::Int8BitExactEngine int8_eng;
  panda_nn::Fp32PureEngine fp32_eng;
  std::string err;
  if (!int8_eng.load_from_dir(arch_dir, &err) || !fp32_eng.load_from_dir(arch_dir, &err)) {
    std::cerr << "[ERROR] " << err << "\n";
    return 1;
  }

  uint64_t rapl_test = 0;
  const bool rapl_ok = panda_metrics::read_rapl_pkg_uj(rapl_test);
  double p_idle_w = 0.0;
  if (rapl_ok && idle_sec > 0 && only_mode == "all") {
    std::cout << "[RAPL] Calibrando potencia base en reposo durante " << idle_sec << " s...\n";
    uint64_t e0 = 0, e1 = 0;
    const auto t0 = std::chrono::steady_clock::now();
    panda_metrics::read_rapl_pkg_uj(e0);
    std::this_thread::sleep_for(std::chrono::seconds(idle_sec));
    panda_metrics::read_rapl_pkg_uj(e1);
    const auto t1 = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(t1 - t0).count();
    if (e1 >= e0 && dt > 0.1) {
      p_idle_w = (static_cast<double>(e1 - e0) * 1e-6) / dt;
      std::cout << "[RAPL] P_idle medida = " << std::fixed << std::setprecision(2) << p_idle_w << " W\n";
    }
  }

  // Datos realistas en pila con anillo de 64 estados (evita hoisting de -O3)
  const panda_ctrl::Vec7 cor = {0.12, -0.08, 0.05, 0.04, -0.02, 0.01, 0.005};
  const panda_ctrl::Vec7 q_base = {0.2, -0.3, 0.1, -1.8, 0.3, 1.7, 0.5};
  const panda_ctrl::Vec7 dq = {0.1, -0.1, 0.2, 0.05, -0.1, 0.15, -0.2};
  const panda_ctrl::Vec7 qd = {0.21, -0.29, 0.11, -1.79, 0.31, 1.71, 0.52};
  const panda_ctrl::Vec7 dqd = {0.11, -0.09, 0.19, 0.06, -0.09, 0.14, -0.18};
  const panda_ctrl::Vec7 ddqd = {0.5, -0.4, 0.3, 0.2, -0.6, 0.4, 0.7};

  std::array<panda_ctrl::Mat7x7ColMajor, 64> M_ring{};
  std::array<panda_ctrl::Vec7, 64> q_ring{};
  for (std::size_t r = 0; r < 64; ++r) {
    for (std::size_t col = 0; col < 7; ++col) {
      for (std::size_t row = 0; row < 7; ++row) {
        M_ring[r][col * 7 + row] = (row == col ? 0.8 : 0.05) + 0.001 * static_cast<double>((r + row + col) & 15);
      }
    }
    for (std::size_t j = 0; j < 7; ++j) q_ring[r][j] = q_base[j] + 0.002 * static_cast<double>(r);
  }

  volatile double sink_d = 0.0;
  volatile int64_t sink_i = 0;

  auto run_bench = [&](const std::string& label, uint64_t fl, uint64_t io, auto&& fn) -> BenchResult {
    BenchResult r{};
    r.name = label;
    r.iters = iters;
    r.flops_per_inf = fl;
    r.intops_per_inf = io;
    const auto s0 = panda_metrics::take_resource_snapshot();
    const auto t0 = std::chrono::steady_clock::now();
    fn();
    const auto t1 = std::chrono::steady_clock::now();
    const auto s1 = panda_metrics::take_resource_snapshot();

    r.wall_sec = std::chrono::duration<double>(t1 - t0).count();
    r.cpu_sec = std::max(0.0, s1.cpu_sec - s0.cpu_sec);
    r.cpu_pct = (r.wall_sec > 1e-6) ? (100.0 * r.cpu_sec / r.wall_sec) : 0.0;
    r.us_per_inf = (r.wall_sec * 1e6) / static_cast<double>(iters);
    if (s0.has_rapl && s1.has_rapl && s1.rapl_pkg_uj >= s0.rapl_pkg_uj && r.wall_sec > 0.0) {
      r.has_rapl = true;
      r.pkg_j = static_cast<double>(s1.rapl_pkg_uj - s0.rapl_pkg_uj) * 1e-6;
      r.avg_w = r.pkg_j / r.wall_sec;
      const double delta_j = std::max(0.0, r.pkg_j - p_idle_w * r.wall_sec);
      r.delta_uj_per_inf = (delta_j * 1e6) / static_cast<double>(iters);
    }
    return r;
  };

  BenchResult r_cls{}, r_fp32{}, r_int8{};

  if (only_mode == "all") {
    std::cout << "\n=== MICRO-BENCHMARK CPU + FLOPs + RECURSOS (" << iters
              << " iter, arch=" << arch_dir << ") ===\n";
  }

  if (only_mode == "all" || only_mode == "classic") {
    r_cls = run_bench("1. Tradicional (alg.)", panda_metrics::kClassicAlgFlopsPerCycle, 0, [&]() {
      double acc = 0.0;
      for (uint64_t k = 0; k < iters; ++k) {
        const std::size_t idx = static_cast<std::size_t>(k & 63);
        const auto tau = panda_ctrl::compute_master_torque(M_ring[idx], cor, q_ring[idx], dq, qd, dqd, ddqd);
        acc += tau[k % 7];
      }
      sink_d = acc;
    });
    print_row(r_cls);
  }

  if (only_mode == "all" || only_mode == "fp32") {
    float in_f[35]{};
    for (int i = 0; i < 35; ++i) in_f[i] = 0.05f * static_cast<float>((i % 7) - 3);
    r_fp32 = run_bench("2. ANN FP32 Pura", fp32_eng.flops_per_inf(), 0, [&]() {
      float out[7]{};
      double acc = 0.0;
      for (uint64_t k = 0; k < iters; ++k) {
        in_f[0] = static_cast<float>(k & 255) * 0.005f;
        fp32_eng.infer(in_f, out);
        acc += out[0];
      }
      sink_d += acc;
    });
    print_row(r_fp32);
  }

  if (only_mode == "all" || only_mode == "int8") {
    std::array<int8_t, 35> in_q{};
    const int qm = int8_eng.q_in_max();
    for (std::size_t i = 0; i < 35; ++i) in_q[i] = static_cast<int8_t>(std::clamp<int>((static_cast<int>(i) * 7) % (2 * qm + 1) - qm, -qm, qm));
    const std::string q_lbl = "3. QNN INT" + std::to_string(int8_eng.weight_bits()) + " (0 LSB)";
    r_int8 = run_bench(q_lbl, int8_eng.flops_per_inf(), int8_eng.intops_per_inf(), [&]() {
      std::array<int16_t, 7> out{};
      int64_t acc = 0;
      for (uint64_t k = 0; k < iters; ++k) {
        in_q[0] = static_cast<int8_t>((static_cast<int>(k) % (2 * qm + 1)) - qm);
        int8_eng.infer(in_q, out);
        acc += out[0];
      }
      sink_i = acc;
    });
    print_row(r_int8);
  }

  const auto snap_end = panda_metrics::take_resource_snapshot();

  if (only_mode == "all") {
    const double fp32_kb = static_cast<double>(fp32_eng.fp32_bytes()) / 1024.0;
    const double int8_kb = static_cast<double>(int8_eng.bram_bytes()) / 1024.0;
    const double size_red_pct = (fp32_kb > 0.0) ? (100.0 * (1.0 - int8_kb / fp32_kb)) : 0.0;
    const double speedup = (r_int8.us_per_inf > 0.0) ? (r_fp32.us_per_inf / r_int8.us_per_inf) : 0.0;
    const double flops_red_total_pct =
        (r_fp32.flops_per_inf > 0)
            ? (100.0 * (1.0 - static_cast<double>(panda_metrics::kInt8BoundaryFlopsPerCycle) /
                                  static_cast<double>(r_fp32.flops_per_inf)))
            : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "  -> Tamano: FP32=" << fp32_kb << " KB | INT8 BRAM=" << int8_kb
              << " KB (-" << size_red_pct << " %) | Speedup CPU=" << speedup << "x\n"
              << "  -> FLOPs: FP32=" << r_fp32.flops_per_inf << " -> INT8 nucleo=0 (-100.00 %) | "
              << "incl. frontera PC=" << panda_metrics::kInt8BoundaryFlopsPerCycle
              << " (-" << flops_red_total_pct << " %)\n"
              << "  -> Recursos proceso: MaxRSS=" << snap_end.max_rss_kb
              << " KB | VmRSS=" << snap_end.vm_rss_kb << " KB | Hilos=" << snap_end.threads << "\n";

    if (!csv_path.empty()) {
      bool write_header = false;
      {
        std::ifstream chk(csv_path);
        write_header = (!chk.good() || chk.peek() == std::ifstream::traits_type::eof());
      }
      std::ofstream ofs(csv_path, std::ios::app);
      if (ofs.is_open()) {
        if (write_header) {
          ofs << "arch_dir,iters,fp32_kb,int8_bram_kb,size_reduction_pct,"
              << "classic_alg_flops,fp32_flops,int8_core_flops,int8_boundary_flops,"
              << "flops_reduction_core_pct,flops_reduction_total_pct,int8_intops,"
              << "classic_us,fp32_us,int8_us,cpu_speedup_fp32_vs_int8,"
              << "max_rss_kb,threads,fp32_cpu_pct,int8_cpu_pct,"
              << "rapl_available,p_idle_w,classic_pkg_w,fp32_pkg_w,int8_pkg_w,"
              << "classic_delta_uj_inf,fp32_delta_uj_inf,int8_delta_uj_inf\n";
        }
        std::string arch_name = arch_dir;
        while (!arch_name.empty() && arch_name.back() == '/') arch_name.pop_back();
        const auto sl = arch_name.find_last_of('/');
        if (sl != std::string::npos) arch_name = arch_name.substr(sl + 1);

        ofs << arch_name << "," << iters << ","
            << std::fixed << std::setprecision(2) << fp32_kb << "," << int8_kb << "," << size_red_pct << ","
            << r_cls.flops_per_inf << "," << r_fp32.flops_per_inf << ","
            << r_int8.flops_per_inf << "," << panda_metrics::kInt8BoundaryFlopsPerCycle << ","
            << "100.00," << flops_red_total_pct << "," << r_int8.intops_per_inf << ","
            << std::setprecision(4) << r_cls.us_per_inf << "," << r_fp32.us_per_inf << "," << r_int8.us_per_inf << ","
            << std::setprecision(2) << speedup << ","
            << snap_end.max_rss_kb << "," << snap_end.threads << ","
            << std::setprecision(1) << r_fp32.cpu_pct << "," << r_int8.cpu_pct << ","
            << (r_fp32.has_rapl ? 1 : 0) << "," << std::setprecision(2) << p_idle_w << ","
            << r_cls.avg_w << "," << r_fp32.avg_w << "," << r_int8.avg_w << ","
            << std::setprecision(3) << r_cls.delta_uj_per_inf << ","
            << r_fp32.delta_uj_per_inf << "," << r_int8.delta_uj_per_inf << "\n";
        std::cout << "  -> Registro anexado en CSV: " << csv_path << "\n";
      }
    }
  }

  (void)sink_d;
  (void)sink_i;
  return 0;
}
