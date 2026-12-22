#pragma once

#include <sys/resource.h>

#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>

namespace panda_metrics {

// Conteo algorítmico exacto en fronteras del controlador:
// - Ley maestra algebraica (M*ddq_d + C + Kp*e + Kd*de):
//   49 mul + 42 add (M*ddq_d) + 7 add (+C) + 7 sub (e) + 7 sub (de) + 14 mul + 14 add = 140 FLOPs (FP64)
//   (en robot físico se suma el cómputo interno de libfranka::Model::mass/coriolis, medible vía perf stat).
constexpr uint64_t kClassicAlgFlopsPerCycle = 140;

// - Frontera PC <-> FPGA INT8:
//   Entrada: 35 * (sub + mul + round) = 105 FLOPs | Salida: 7 * mul (1/256) = 7 FLOPs -> 112 FLOPs totales.
//   Núcleo neuronal INT8 / FPGA: exactamente 0 FLOPs (100% aritmética entera).
constexpr uint64_t kInt8BoundaryFlopsPerCycle = 112;

struct ProcResourceSnapshot {
  double cpu_sec = 0.0;        // user + sys CPU time [s]
  long max_rss_kb = 0;         // ru_maxrss pico de memoria física [KB]
  long vm_rss_kb = 0;          // VmRSS actual en /proc/self/status [KB]
  long vm_peak_kb = 0;         // VmPeak en /proc/self/status [KB]
  int threads = 1;             // Número de hilos activos en /proc/self/status
  bool has_rapl = false;
  uint64_t rapl_pkg_uj = 0;    // Energía acumulada Intel RAPL paquete CPU [uJ]
};

inline bool read_rapl_pkg_uj(uint64_t& energy_uj_out) {
  std::ifstream ifs("/sys/class/powercap/intel-rapl:0/energy_uj");
  if (!ifs.is_open()) return false;
  return static_cast<bool>(ifs >> energy_uj_out);
}

inline ProcResourceSnapshot take_resource_snapshot() {
  ProcResourceSnapshot s{};
  rusage ru{};
  if (::getrusage(RUSAGE_SELF, &ru) == 0) {
    s.cpu_sec = (static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) * 1e-6) +
                (static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) * 1e-6);
    s.max_rss_kb = ru.ru_maxrss;
  }

  std::ifstream st("/proc/self/status");
  std::string line;
  while (std::getline(st, line)) {
    if (line.rfind("VmRSS:", 0) == 0) {
      std::istringstream iss(line.substr(6));
      iss >> s.vm_rss_kb;
    } else if (line.rfind("VmPeak:", 0) == 0) {
      std::istringstream iss(line.substr(7));
      iss >> s.vm_peak_kb;
    } else if (line.rfind("Threads:", 0) == 0) {
      std::istringstream iss(line.substr(8));
      iss >> s.threads;
    }
  }

  s.has_rapl = read_rapl_pkg_uj(s.rapl_pkg_uj);
  return s;
}

}  // namespace panda_metrics
