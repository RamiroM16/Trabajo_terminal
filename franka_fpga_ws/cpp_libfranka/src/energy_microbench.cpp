// Micro-benchmark aislado de latencia y consumo energético en CPU (OE1/OE2/OE4/OE5):
// Compara N iteraciones (default 500,000) a 100% de carga de 1 núcleo entre:
//   1. Ley Maestra Tradicional (M(q)*ddq_d + C + Kp*e + Kd*de, sin sobrecarga de libfranka)
//   2. ANN FP32 Pura (Fp32PureEngine)
//   3. QNN INT8 Bit-Exact 0 LSB (Int8BitExactEngine)
//
// Mide tiempo de pared (us/inf), tiempo exacto de CPU del proceso (getrusage)
// y, si Intel RAPL (/sys/class/powercap/intel-rapl:0/energy_uj) es legible,
// calibra la potencia base en reposo (P_idle) y calcula la energía dinámica
// incremental por inferencia (uJ/inf) = (E_activo - P_idle * T) / N.

#include <sys/resource.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "nn_inference_engine.hpp"
#include "panda_types.hpp"

namespace {

bool read_rapl_uj(uint64_t& uj_out) {
  std::ifstream ifs("/sys/class/powercap/intel-rapl:0/energy_uj");
  if (!ifs.is_open()) return false;
  return static_cast<bool>(ifs >> uj_out);
}

double get_proc_cpu_sec() {
  rusage ru{};
  ::getrusage(RUSAGE_SELF, &ru);
  const double usr = static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) * 1e-6;
  const double sys = static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) * 1e-6;
  return usr + sys;
}

struct BenchResult {
  std::string name;
  uint64_t iters = 0;
  double wall_sec = 0.0;
  double cpu_sec = 0.0;
  double us_per_inf = 0.0;
  bool has_rapl = false;
  double pkg_j = 0.0;
  double avg_w = 0.0;
  double delta_uj_per_inf = 0.0;
};

void print_row(const BenchResult& r) {
  std::cout << std::left << std::setw(22) << r.name
            << " | " << std::right << std::fixed << std::setprecision(3) << std::setw(8) << r.us_per_inf << " us/inf"
            << " | wall=" << std::setw(6) << r.wall_sec << " s"
            << " | cpu=" << std::setw(6) << r.cpu_sec << " s";
  if (r.has_rapl) {
    std::cout << " | pkg=" << std::setw(6) << r.avg_w << " W"
              << " | dE/inf=" << std::setprecision(2) << std::setw(7) << r.delta_uj_per_inf << " uJ";
  } else {
    std::cout << " | RAPL=N/A (ejecuta con sudo si deseas lectura hardware)";
  }
  std::cout << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string arch_dir;
  std::string csv_path;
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
    } else {
      std::cout << "Uso: " << argv[0] << " --arch-dir <carpeta> [--iters 500000] [--idle-sec 5] [--csv salida.csv]\n";
      return 1;
    }
  }
  if (arch_dir.empty()) {
    std::cout << "Uso: " << argv[0] << " --arch-dir <carpeta> [--iters 500000] [--idle-sec 5] [--csv salida.csv]\n";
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
  const bool rapl_ok = read_rapl_uj(rapl_test);
  double p_idle_w = 0.0;
  if (rapl_ok && idle_sec > 0) {
    std::cout << "[RAPL] Calibrando potencia base en reposo durante " << idle_sec << " s...\n";
    uint64_t e0 = 0, e1 = 0;
    const auto t0 = std::chrono::steady_clock::now();
    read_rapl_uj(e0);
    std::this_thread::sleep_for(std::chrono::seconds(idle_sec));
    read_rapl_uj(e1);
    const auto t1 = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(t1 - t0).count();
    if (e1 >= e0 && dt > 0.1) {
      p_idle_w = (static_cast<double>(e1 - e0) * 1e-6) / dt;
      std::cout << "[RAPL] P_idle medida = " << std::fixed << std::setprecision(2) << p_idle_w << " W\n";
    }
  }

  // Datos sintéticos realistas en pila (evitando que el compilador elimine llamadas)
  panda_ctrl::Mat7x7ColMajor M{};
  for (std::size_t i = 0; i < 7; ++i) M[i * 7 + i] = 0.8 - 0.1 * static_cast<double>(i);
  const panda_ctrl::Vec7 cor = {0.12, -0.08, 0.05, 0.04, -0.02, 0.01, 0.005};
  panda_ctrl::Vec7 q = {0.2, -0.3, 0.1, -1.8, 0.3, 1.7, 0.5};
  const panda_ctrl::Vec7 dq = {0.1, -0.1, 0.2, 0.05, -0.1, 0.15, -0.2};
  const panda_ctrl::Vec7 qd = {0.21, -0.29, 0.11, -1.79, 0.31, 1.71, 0.52};
  const panda_ctrl::Vec7 dqd = {0.11, -0.09, 0.19, 0.06, -0.09, 0.14, -0.18};
  const panda_ctrl::Vec7 ddqd = {0.5, -0.4, 0.3, 0.2, -0.6, 0.4, 0.7};

  volatile double sink_d = 0.0;
  volatile int64_t sink_i = 0;

  auto run_bench = [&](const std::string& label, auto&& fn) -> BenchResult {
    BenchResult r{};
    r.name = label;
    r.iters = iters;
    uint64_t e0 = 0, e1 = 0;
    const double cpu0 = get_proc_cpu_sec();
    const auto t0 = std::chrono::steady_clock::now();
    const bool r0 = rapl_ok && read_rapl_uj(e0);
    fn();
    const bool r1 = r0 && read_rapl_uj(e1);
    const auto t1 = std::chrono::steady_clock::now();
    const double cpu1 = get_proc_cpu_sec();

    r.wall_sec = std::chrono::duration<double>(t1 - t0).count();
    r.cpu_sec = cpu1 - cpu0;
    r.us_per_inf = (r.wall_sec * 1e6) / static_cast<double>(iters);
    if (r1 && e1 >= e0 && r.wall_sec > 0.0) {
      r.has_rapl = true;
      r.pkg_j = static_cast<double>(e1 - e0) * 1e-6;
      r.avg_w = r.pkg_j / r.wall_sec;
      const double delta_j = std::max(0.0, r.pkg_j - p_idle_w * r.wall_sec);
      r.delta_uj_per_inf = (delta_j * 1e6) / static_cast<double>(iters);
    }
    return r;
  };

  std::cout << "\n=== MICRO-BENCHMARK CPU (" << iters << " iteraciones, arch=" << arch_dir << ") ===\n";

  // 1. Control tradicional (solo ley algebraica con 64 estados distintos para evitar hoisting de -O3;
  //    en robot real se suma el costo de model.mass()/coriolis() de libfranka)
  std::array<panda_ctrl::Mat7x7ColMajor, 64> M_ring{};
  std::array<panda_ctrl::Vec7, 64> q_ring{};
  for (std::size_t r = 0; r < 64; ++r) {
    for (std::size_t col = 0; col < 7; ++col) {
      for (std::size_t row = 0; row < 7; ++row) {
        M_ring[r][col * 7 + row] = (row == col ? 0.8 : 0.05) + 0.001 * static_cast<double>((r + row + col) & 15);
      }
    }
    for (std::size_t j = 0; j < 7; ++j) q_ring[r][j] = q[j] + 0.002 * static_cast<double>(r);
  }
  const auto r_cls = run_bench("1. Tradicional (alg.)", [&]() {
    double acc = 0.0;
    for (uint64_t k = 0; k < iters; ++k) {
      const std::size_t idx = static_cast<std::size_t>(k & 63);
      const auto tau = panda_ctrl::compute_master_torque(M_ring[idx], cor, q_ring[idx], dq, qd, dqd, ddqd);
      acc += tau[k % 7];
    }
    sink_d = acc;
  });
  print_row(r_cls);

  // 2. ANN FP32 Pura (OE2)
  float in_f[35]{};
  for (int i = 0; i < 35; ++i) in_f[i] = 0.05f * static_cast<float>((i % 7) - 3);
  const auto r_fp32 = run_bench("2. ANN FP32 Pura", [&]() {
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

  // 3. QNN INT8 Bit-Exact 0 LSB (emulador CPU de FPGA)
  std::array<int8_t, 35> in_q{};
  for (std::size_t i = 0; i < 35; ++i) in_q[i] = static_cast<int8_t>((i * 7) % 100 - 50);
  const auto r_int8 = run_bench("3. QNN INT8 (0 LSB)", [&]() {
    std::array<int16_t, 7> out{};
    int64_t acc = 0;
    for (uint64_t k = 0; k < iters; ++k) {
      in_q[0] = static_cast<int8_t>((k & 127) - 64);
      int8_eng.infer(in_q, out);
      acc += out[0];
    }
    sink_i = acc;
  });
  print_row(r_int8);

  const double fp32_kb = static_cast<double>(fp32_eng.fp32_bytes()) / 1024.0;
  const double int8_kb = static_cast<double>(int8_eng.bram_bytes()) / 1024.0;
  const double size_red_pct = (fp32_kb > 0.0) ? (100.0 * (1.0 - int8_kb / fp32_kb)) : 0.0;
  const double speedup = (r_int8.us_per_inf > 0.0) ? (r_fp32.us_per_inf / r_int8.us_per_inf) : 0.0;

  std::cout << std::fixed << std::setprecision(2)
            << "  -> Tamano modelo: FP32 = " << fp32_kb << " KB | INT8 BRAM = " << int8_kb
            << " KB (reduccion = " << size_red_pct << " %) | Aceleracion CPU FP32/INT8 = "
            << speedup << "x\n";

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
            << "classic_us,fp32_us,int8_us,cpu_speedup_fp32_vs_int8,"
            << "rapl_available,p_idle_w,classic_pkg_w,fp32_pkg_w,int8_pkg_w,"
            << "classic_delta_uj_inf,fp32_delta_uj_inf,int8_delta_uj_inf\n";
      }
      // Extraer nombre corto de carpeta (ej. A4)
      std::string arch_name = arch_dir;
      while (!arch_name.empty() && arch_name.back() == '/') arch_name.pop_back();
      const auto sl = arch_name.find_last_of('/');
      if (sl != std::string::npos) arch_name = arch_name.substr(sl + 1);

      ofs << arch_name << "," << iters << ","
          << std::fixed << std::setprecision(2) << fp32_kb << "," << int8_kb << "," << size_red_pct << ","
          << std::setprecision(4) << r_cls.us_per_inf << "," << r_fp32.us_per_inf << "," << r_int8.us_per_inf << ","
          << std::setprecision(2) << speedup << ","
          << (r_fp32.has_rapl ? 1 : 0) << "," << p_idle_w << ","
          << r_cls.avg_w << "," << r_fp32.avg_w << "," << r_int8.avg_w << ","
          << std::setprecision(3) << r_cls.delta_uj_per_inf << ","
          << r_fp32.delta_uj_per_inf << "," << r_int8.delta_uj_per_inf << "\n";
      std::cout << "  -> Registro anexado en CSV: " << csv_path << "\n";
    } else {
      std::cerr << "[ADVERTENCIA] No se pudo abrir " << csv_path << " para escritura.\n";
    }
  }

  (void)sink_d;
  (void)sink_i;
  return 0;
}
