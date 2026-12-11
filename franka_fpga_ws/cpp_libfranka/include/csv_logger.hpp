#pragma once

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

#include "panda_types.hpp"

namespace panda_ctrl {

// Escritura fuera del bucle de 1 kHz a archivo CSV compatible 100% con ml_qat/csv_to_dataset_npz.py
inline bool write_logs_to_csv(
    const std::string& csv_path,
    const std::vector<LogRecord>& records,
    std::size_t count) {
  std::FILE* f = std::fopen(csv_path.c_str(), "w");
  if (!f) return false;

  // Cabecera idéntica a la especificación del pipeline (35 entradas + 7 targets + telemetría)
  std::fprintf(f, "step,trajectory_id,traj_type,excited_error,crc_ok,watchdog_tripped,alpha,latency_us");
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",q_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",dq_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",e_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",de_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",ddq_d_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",tau_m_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",tau_fpga_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",tau_sent_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",q_d_%d", j);
  for (int j = 1; j <= 7; ++j) std::fprintf(f, ",dq_d_%d", j);
  std::fprintf(f, "\n");

  const std::size_t n = std::min(count, records.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& r = records[i];
    std::fprintf(
        f, "%u,%d,%s,%u,%u,%u,%.4f,%.2f",
        r.step, r.trajectory_id, traj_type_to_str(r.traj_type),
        static_cast<unsigned>(r.excited_error),
        static_cast<unsigned>(r.crc_ok),
        static_cast<unsigned>(r.watchdog_tripped),
        static_cast<double>(r.alpha),
        static_cast<double>(r.latency_us));

    auto write_vec7 = [&](const std::array<float, 7>& v) {
      for (std::size_t j = 0; j < 7; ++j) std::fprintf(f, ",%.6f", static_cast<double>(v[j]));
    };
    write_vec7(r.q);
    write_vec7(r.dq);
    write_vec7(r.e);
    write_vec7(r.de);
    write_vec7(r.ddq_d);
    write_vec7(r.tau_maestro);
    write_vec7(r.tau_fpga);
    write_vec7(r.tau_sent);
    write_vec7(r.q_d);
    write_vec7(r.dq_d);
    std::fprintf(f, "\n");
  }

  std::fclose(f);
  return true;
}

}  // namespace panda_ctrl
