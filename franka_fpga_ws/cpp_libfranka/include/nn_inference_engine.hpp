#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace panda_nn {

// Desplazamiento aritmético a la derecha (floor division por 2^shift),
// idéntico a `>>>` en SystemVerilog y `>>` sobre int64 en Python.
inline int64_t arith_rshift64(int64_t v, int shift) noexcept {
  if (shift <= 0) return v;
  if (v >= 0) return v >> shift;
  return -(((-v - 1) >> shift) + 1);
}

// =============================================================================
// 1. MOTOR ENTERO BIT-EXACT (0 LSB IDÉNTICO AL RTL SYSTEMVERILOG EN FPGA)
//    Lee directamente `arch_params.svh`, `fc*_w.mem` (P=16/línea) y `fc*_b.mem`.
// =============================================================================
struct Int8Layer {
  int in_dim = 0;
  int out_dim = 0;
  int32_t m0 = 0;
  int shift = 1;
  bool is_output = false;
  bool has_skip = false;
  int32_t m0_skip = 0;
  int shift_skip = 1;
  std::vector<int8_t> weights;   // [out_dim * in_dim], row-major
  std::vector<int32_t> biases;   // [out_dim]
};

class Int8BitExactEngine {
 public:
  bool load_from_dir(const std::string& arch_dir, std::string* err_out = nullptr) {
    layers_.clear();
    parallel_p_ = 16;
    weight_bits_ = 8;
    act_bits_ = 8;
    input_bits_ = 8;
    act_max_ = 255;
    q_in_max_ = 127;

    const std::string svh_path = arch_dir + "/arch_params.svh";
    std::ifstream svh(svh_path);
    if (!svh.is_open()) {
      if (err_out) *err_out = "No se pudo abrir " + svh_path;
      return false;
    }

    // Parsear `localparam int/bit NAME = VALUE;`
    std::unordered_map<std::string, int64_t> params;
    std::string line;
    while (std::getline(svh, line)) {
      const auto pos_lp = line.find("localparam");
      if (pos_lp == std::string::npos) continue;
      const auto eq = line.find('=', pos_lp);
      const auto sc = line.find(';', eq);
      if (eq == std::string::npos || sc == std::string::npos) continue;

      std::istringstream lhs(line.substr(pos_lp, eq - pos_lp));
      std::string tok, name;
      while (lhs >> tok) name = tok;  // último token antes de '=' es el nombre
      std::string val_str = line.substr(eq + 1, sc - eq - 1);
      try {
        params[name] = std::stoll(val_str);
      } catch (...) {
        continue;
      }
    }

    if (!params.count("NUM_LAYERS") || !params.count("ARCH_PARALLEL_P")) {
      if (err_out) *err_out = "arch_params.svh incompleto (falta NUM_LAYERS o ARCH_PARALLEL_P).";
      return false;
    }
    parallel_p_ = static_cast<int>(params["ARCH_PARALLEL_P"]);
    const int num_layers = static_cast<int>(params["NUM_LAYERS"]);
    if (params.count("WEIGHT_BITS")) weight_bits_ = static_cast<int>(params["WEIGHT_BITS"]);
    if (params.count("ACT_BITS"))    act_bits_    = static_cast<int>(params["ACT_BITS"]);
    if (params.count("INPUT_BITS"))  input_bits_  = static_cast<int>(params["INPUT_BITS"]);
    act_max_  = params.count("ACT_MAX")  ? static_cast<int>(params["ACT_MAX"])  : ((1 << act_bits_) - 1);
    q_in_max_ = params.count("Q_IN_MAX") ? static_cast<int>(params["Q_IN_MAX"]) : ((1 << (input_bits_ - 1)) - 1);
    layers_.resize(static_cast<std::size_t>(num_layers));

    int max_hidden = 35;
    for (int k = 1; k <= num_layers; ++k) {
      const std::string pfx = "L" + std::to_string(k) + "_";
      auto& L = layers_[static_cast<std::size_t>(k - 1)];
      L.in_dim = static_cast<int>(params[pfx + "IN_DIM"]);
      L.out_dim = static_cast<int>(params[pfx + "OUT_DIM"]);
      L.m0 = static_cast<int32_t>(params[pfx + "M0"]);
      L.shift = static_cast<int>(params[pfx + "SHIFT"]);
      L.is_output = (params[pfx + "IS_OUTPUT"] != 0);
      L.has_skip = (params[pfx + "HAS_SKIP"] != 0);
      L.m0_skip = static_cast<int32_t>(params[pfx + "M0_SKIP"]);
      L.shift_skip = static_cast<int>(params[pfx + "SHIFT_SKIP"]);
      if (L.out_dim > max_hidden) max_hidden = L.out_dim;

      // Cargar pesos desde fc{k}_w.mem (cada línea tiene parallel_p_ bytes hex, lane P-1 MSB .. lane 0 LSB)
      const std::string w_path = arch_dir + "/fc" + std::to_string(k) + "_w.mem";
      if (!load_weights_mem(w_path, L.in_dim, L.out_dim, parallel_p_, L.weights, err_out)) {
        return false;
      }
      // Cargar sesgos desde fc{k}_b.mem (1 palabra hex de 32 bits por neurona)
      const std::string b_path = arch_dir + "/fc" + std::to_string(k) + "_b.mem";
      if (!load_biases_mem(b_path, L.out_dim, L.biases, err_out)) {
        return false;
      }
    }

    // Pre-reservar buffers intermedios para cero asignaciones en infer()
    buf_a_.assign(static_cast<std::size_t>(max_hidden), 0);
    buf_b_.assign(static_cast<std::size_t>(max_hidden), 0);
    skip_buf_.assign(static_cast<std::size_t>(max_hidden), 0);
    return true;
  }

  // Inferencia 100% entera sin asignaciones dinámicas: 35 x int{INPUT_BITS} -> 7 x int16 (1/256 Nm)
  void infer(const std::array<int8_t, 35>& in_vec, std::array<int16_t, 7>& out_i16) const noexcept {
    // Capa 1 (entrada entera con signo acotada a [-q_in_max_, +q_in_max_])
    const auto& L0 = layers_[0];
    run_layer_i8(L0, in_vec.data(), buf_a_.data(), out_i16.data(), act_max_, q_in_max_);
    if (L0.is_output) return;

    // Guardar activaciones de capa 1 por si la capa 2 tiene atajo residual (A9)
    if (layers_.size() > 1 && layers_[1].has_skip) {
      std::memcpy(skip_buf_.data(), buf_a_.data(), static_cast<std::size_t>(L0.out_dim));
    }

    uint8_t* cur_in = buf_a_.data();
    uint8_t* cur_out = buf_b_.data();
    for (std::size_t idx = 1; idx < layers_.size(); ++idx) {
      const auto& L = layers_[idx];
      const uint8_t* skip_ptr = L.has_skip ? skip_buf_.data() : nullptr;
      run_layer_u8(L, cur_in, skip_ptr, cur_out, out_i16.data(), act_max_);
      std::swap(cur_in, cur_out);
    }
  }

  // Auto-verificación estricta contra test_vectors_in.mem y test_vectors_gold.mem (exige 0 LSB)
  bool self_test(const std::string& arch_dir, int& n_checked, int& max_err_lsb) const {
    n_checked = 0;
    max_err_lsb = 0;
    std::ifstream fin(arch_dir + "/test_vectors_in.mem");
    std::ifstream fgold(arch_dir + "/test_vectors_gold.mem");
    if (!fin.is_open() || !fgold.is_open()) return false;

    std::string line_in, line_gold;
    while (std::getline(fin, line_in) && std::getline(fgold, line_gold)) {
      line_in = trim(line_in);
      line_gold = trim(line_gold);
      if (line_in.empty() || line_gold.empty()) continue;
      if (line_in.size() != 70 || line_gold.size() != 28) return false;

      // test_vectors_in.mem: in[34] MSB izquierda .. in[0] LSB derecha
      std::array<int8_t, 35> x_in{};
      for (int i = 0; i < 35; ++i) {
        const int hex_pos = (34 - i) * 2;
        x_in[static_cast<std::size_t>(i)] = static_cast<int8_t>(parse_hex_byte(line_in, hex_pos));
      }
      // test_vectors_gold.mem: tau[6] MSB izquierda .. tau[0] LSB derecha (int16)
      std::array<int16_t, 7> y_gold{};
      for (int j = 0; j < 7; ++j) {
        const int hex_pos = (6 - j) * 4;
        y_gold[static_cast<std::size_t>(j)] = static_cast<int16_t>(parse_hex_u16(line_gold, hex_pos));
      }

      std::array<int16_t, 7> y_pred{};
      infer(x_in, y_pred);
      for (int j = 0; j < 7; ++j) {
        const int diff = std::abs(static_cast<int>(y_pred[static_cast<std::size_t>(j)]) -
                                  static_cast<int>(y_gold[static_cast<std::size_t>(j)]));
        if (diff > max_err_lsb) max_err_lsb = diff;
      }
      n_checked++;
    }
    return (n_checked > 0) && (max_err_lsb == 0);
  }

  std::size_t num_layers() const noexcept { return layers_.size(); }
  int weight_bits() const noexcept { return weight_bits_; }
  int act_bits() const noexcept { return act_bits_; }
  int input_bits() const noexcept { return input_bits_; }
  int act_max() const noexcept { return act_max_; }
  int q_in_max() const noexcept { return q_in_max_; }

  // Memoria empaquetada exacta a `weight_bits_` bits por peso + sesgos int32 + metadatos
  std::size_t bram_bytes() const noexcept {
    std::size_t total_w = 0;
    std::size_t bytes = 0;
    for (const auto& L : layers_) {
      total_w += L.weights.size();
      bytes += L.biases.size() * sizeof(int32_t);
      bytes += 8;  // metadatos M0 + shift por capa
    }
    const std::size_t w_packed = (total_w * static_cast<std::size_t>(weight_bits_) + 7U) / 8U;
    return w_packed + bytes;
  }

  // En el núcleo entero (emulador 0 LSB / FPGA) hay exactamente 0 FLOPs
  uint64_t flops_per_inf() const noexcept { return 0; }

  // Conteo exacto de operaciones enteras: 2*MACs + reescalado (mul M0 + add half + shift) + skip si aplica
  uint64_t intops_per_inf() const noexcept {
    uint64_t ops = 0;
    for (const auto& L : layers_) {
      const uint64_t macs = static_cast<uint64_t>(L.in_dim) * static_cast<uint64_t>(L.out_dim);
      ops += 2 * macs + 3 * static_cast<uint64_t>(L.out_dim);
      if (L.has_skip) ops += 4 * static_cast<uint64_t>(L.out_dim);
    }
    return ops;
  }

 private:
  static std::string trim(const std::string& s) {
    std::size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    std::size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
  }

  static uint8_t hex_nibble(char c) noexcept {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + (c - 'a'));
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + (c - 'A'));
    return 0;
  }

  static uint8_t parse_hex_byte(const std::string& s, int pos) noexcept {
    return static_cast<uint8_t>((hex_nibble(s[static_cast<std::size_t>(pos)]) << 4) |
                                hex_nibble(s[static_cast<std::size_t>(pos + 1)]));
  }

  static uint16_t parse_hex_u16(const std::string& s, int pos) noexcept {
    const uint16_t hi = parse_hex_byte(s, pos);
    const uint16_t lo = parse_hex_byte(s, pos + 2);
    return static_cast<uint16_t>((hi << 8) | lo);
  }

  static bool load_weights_mem(
      const std::string& path,
      int in_dim,
      int out_dim,
      int parallel_p,
      std::vector<int8_t>& out_w,
      std::string* err_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
      if (err_out) *err_out = "No se pudo abrir " + path;
      return false;
    }
    const int n_chunks = (in_dim + parallel_p - 1) / parallel_p;
    out_w.assign(static_cast<std::size_t>(out_dim * in_dim), 0);

    std::string line;
    int line_idx = 0;
    const int expected_lines = out_dim * n_chunks;
    const std::size_t expected_hex = static_cast<std::size_t>(parallel_p * 2);

    while (std::getline(ifs, line)) {
      line = trim(line);
      if (line.empty()) continue;
      if (line.size() != expected_hex || line_idx >= expected_lines) {
        if (err_out) *err_out = "Formato invalido en " + path;
        return false;
      }
      const int j = line_idx / n_chunks;
      const int c = line_idx % n_chunks;
      for (int lane = 0; lane < parallel_p; ++lane) {
        const int col = c * parallel_p + lane;
        if (col >= in_dim) continue;
        // Lane (P-1) está a la izquierda (MSB), lane 0 a la derecha (LSB)
        const int hex_pos = (parallel_p - 1 - lane) * 2;
        const int8_t w_val = static_cast<int8_t>(parse_hex_byte(line, hex_pos));
        out_w[static_cast<std::size_t>(j * in_dim + col)] = w_val;
      }
      line_idx++;
    }
    if (line_idx != expected_lines) {
      if (err_out) *err_out = "Numero de lineas inesperado en " + path;
      return false;
    }
    return true;
  }

  static bool load_biases_mem(
      const std::string& path,
      int out_dim,
      std::vector<int32_t>& out_b,
      std::string* err_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
      if (err_out) *err_out = "No se pudo abrir " + path;
      return false;
    }
    out_b.clear();
    out_b.reserve(static_cast<std::size_t>(out_dim));
    std::string line;
    while (std::getline(ifs, line)) {
      line = trim(line);
      if (line.empty()) continue;
      const uint32_t raw = static_cast<uint32_t>(std::stoul(line, nullptr, 16));
      out_b.push_back(static_cast<int32_t>(raw));
    }
    if (static_cast<int>(out_b.size()) != out_dim) {
      if (err_out) *err_out = "Numero de sesgos inesperado en " + path;
      return false;
    }
    return true;
  }

  static void run_layer_i8(
      const Int8Layer& L,
      const int8_t* x_in,
      uint8_t* out_u8,
      int16_t* out_i16,
      int act_max,
      int q_in_max) noexcept {
    const int64_t half = int64_t{1} << (L.shift - 1);
    const int64_t a_lim = static_cast<int64_t>(act_max);
    for (int j = 0; j < L.out_dim; ++j) {
      int32_t acc = L.biases[static_cast<std::size_t>(j)];
      const int8_t* w_row = L.weights.data() + static_cast<std::size_t>(j * L.in_dim);
      for (int i = 0; i < L.in_dim; ++i) {
        const int32_t xi = std::clamp<int32_t>(static_cast<int32_t>(x_in[i]), -q_in_max, q_in_max);
        acc += static_cast<int32_t>(w_row[i]) * xi;
      }
      if (!L.is_output) {
        if (acc < 0) acc = 0;
        const int64_t q = arith_rshift64(static_cast<int64_t>(acc) * L.m0 + half, L.shift);
        out_u8[j] = static_cast<uint8_t>(std::clamp<int64_t>(q, 0, a_lim));
      } else {
        const int64_t q = arith_rshift64(static_cast<int64_t>(acc) * L.m0 + half, L.shift);
        out_i16[j] = static_cast<int16_t>(std::clamp<int64_t>(q, -32767, 32767));
      }
    }
  }

  static void run_layer_u8(
      const Int8Layer& L,
      const uint8_t* x_in,
      const uint8_t* skip_in,
      uint8_t* out_u8,
      int16_t* out_i16,
      int act_max) noexcept {
    const int64_t half = int64_t{1} << (L.shift - 1);
    const int64_t half_skip = int64_t{1} << (L.shift_skip - 1);
    const int64_t a_lim = static_cast<int64_t>(act_max);
    for (int j = 0; j < L.out_dim; ++j) {
      int32_t acc = L.biases[static_cast<std::size_t>(j)];
      const int8_t* w_row = L.weights.data() + static_cast<std::size_t>(j * L.in_dim);
      for (int i = 0; i < L.in_dim; ++i) {
        acc += static_cast<int32_t>(w_row[i]) * static_cast<int32_t>(x_in[i]);
      }
      if (!L.is_output) {
        if (acc < 0) acc = 0;
        int64_t q = arith_rshift64(static_cast<int64_t>(acc) * L.m0 + half, L.shift);
        if (L.has_skip && skip_in != nullptr) {
          q += arith_rshift64(static_cast<int64_t>(skip_in[j]) * L.m0_skip + half_skip, L.shift_skip);
        }
        out_u8[j] = static_cast<uint8_t>(std::clamp<int64_t>(q, 0, a_lim));
      } else {
        const int64_t q = arith_rshift64(static_cast<int64_t>(acc) * L.m0 + half, L.shift);
        out_i16[j] = static_cast<int16_t>(std::clamp<int64_t>(q, -32767, 32767));
      }
    }
  }

  int parallel_p_ = 16;
  int weight_bits_ = 8;
  int act_bits_ = 8;
  int input_bits_ = 8;
  int act_max_ = 255;
  int q_in_max_ = 127;
  std::vector<Int8Layer> layers_;
  mutable std::vector<uint8_t> buf_a_;
  mutable std::vector<uint8_t> buf_b_;
  mutable std::vector<uint8_t> skip_buf_;
};

// =============================================================================
// 2. MOTOR ANN PURO EN PUNTO FLOTANTE FP32 (OE2 TT2 — 2.o BENCHMARK)
//    Lee `fp32_model.bin` generado por `export_fp32_to_cpp.py`.
// =============================================================================
struct Fp32Layer {
  int in_dim = 0;
  int out_dim = 0;
  std::vector<float> weights;  // [out_dim * in_dim], row-major
  std::vector<float> biases;   // [out_dim]
};

class Fp32PureEngine {
 public:
  bool load_from_dir(const std::string& arch_dir, std::string* err_out = nullptr) {
    layers_.clear();
    is_residual_ = false;
    const std::string path = arch_dir + "/fp32_model.bin";
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
      if (err_out) *err_out = "No se pudo abrir " + path;
      return false;
    }

    char magic[4]{};
    uint32_t version = 0, num_layers = 0, is_res = 0;
    ifs.read(magic, 4);
    ifs.read(reinterpret_cast<char*>(&version), 4);
    ifs.read(reinterpret_cast<char*>(&num_layers), 4);
    ifs.read(reinterpret_cast<char*>(&is_res), 4);
    if (!ifs || std::memcmp(magic, "FP32", 4) != 0 || version != 1 || num_layers == 0) {
      if (err_out) *err_out = "Cabecera invalida en " + path;
      return false;
    }
    is_residual_ = (is_res != 0);

    ifs.read(reinterpret_cast<char*>(mu_.data()), 35 * sizeof(float));
    ifs.read(reinterpret_cast<char*>(r_.data()), 35 * sizeof(float));
    for (int i = 0; i < 35; ++i) inv_r_[static_cast<std::size_t>(i)] = 1.0f / r_[static_cast<std::size_t>(i)];

    layers_.resize(num_layers);
    int max_dim = 35;
    for (uint32_t k = 0; k < num_layers; ++k) {
      uint32_t in_d = 0, out_d = 0;
      ifs.read(reinterpret_cast<char*>(&in_d), 4);
      ifs.read(reinterpret_cast<char*>(&out_d), 4);
      auto& L = layers_[k];
      L.in_dim = static_cast<int>(in_d);
      L.out_dim = static_cast<int>(out_d);
      L.weights.resize(static_cast<std::size_t>(in_d) * out_d);
      L.biases.resize(out_d);
      ifs.read(reinterpret_cast<char*>(L.weights.data()), static_cast<std::streamsize>(L.weights.size() * sizeof(float)));
      ifs.read(reinterpret_cast<char*>(L.biases.data()), static_cast<std::streamsize>(L.biases.size() * sizeof(float)));
      if (!ifs) {
        if (err_out) *err_out = "Lectura truncada en " + path;
        return false;
      }
      if (L.out_dim > max_dim) max_dim = L.out_dim;
    }

    buf_a_.assign(static_cast<std::size_t>(max_dim), 0.0f);
    buf_b_.assign(static_cast<std::size_t>(max_dim), 0.0f);
    skip_buf_.assign(static_cast<std::size_t>(max_dim), 0.0f);
    return true;
  }

  // Inferencia 100% FP32 sin asignaciones dinámicas: 35 x float32 -> 7 x float32 [Nm]
  void infer(const float in_raw[35], float out_nm[7]) const noexcept {
    for (int i = 0; i < 35; ++i) {
      buf_a_[static_cast<std::size_t>(i)] = (in_raw[i] - mu_[static_cast<std::size_t>(i)]) *
                                            inv_r_[static_cast<std::size_t>(i)];
    }
    float* cur_in = buf_a_.data();
    float* cur_out = buf_b_.data();

    for (std::size_t idx = 0; idx < layers_.size(); ++idx) {
      const auto& L = layers_[idx];
      const bool is_last = (idx + 1 == layers_.size());
      float* dst = is_last ? out_nm : cur_out;

      for (int j = 0; j < L.out_dim; ++j) {
        float acc = L.biases[static_cast<std::size_t>(j)];
        const float* w_row = L.weights.data() + static_cast<std::size_t>(j * L.in_dim);
        for (int i = 0; i < L.in_dim; ++i) {
          acc += w_row[i] * cur_in[i];
        }
        if (!is_last) {
          if (acc < 0.0f) acc = 0.0f;
          if (is_residual_ && idx == 1) {
            acc += skip_buf_[static_cast<std::size_t>(j)];
          }
        }
        dst[j] = acc;
      }

      if (is_residual_ && idx == 0) {
        std::memcpy(skip_buf_.data(), cur_out, static_cast<std::size_t>(L.out_dim) * sizeof(float));
      }
      if (!is_last) std::swap(cur_in, cur_out);
    }
  }

  bool self_test(const std::string& arch_dir, int& n_checked, float& max_abs_err_nm) const {
    n_checked = 0;
    max_abs_err_nm = 0.0f;
    std::ifstream ifs(arch_dir + "/test_vectors_fp32.bin", std::ios::binary);
    if (!ifs.is_open()) return false;
    uint32_t n_vec = 0;
    ifs.read(reinterpret_cast<char*>(&n_vec), 4);
    if (!ifs || n_vec == 0) return false;

    std::vector<float> X(static_cast<std::size_t>(n_vec) * 35);
    std::vector<float> Y(static_cast<std::size_t>(n_vec) * 7);
    ifs.read(reinterpret_cast<char*>(X.data()), static_cast<std::streamsize>(X.size() * sizeof(float)));
    ifs.read(reinterpret_cast<char*>(Y.data()), static_cast<std::streamsize>(Y.size() * sizeof(float)));
    if (!ifs) return false;

    for (uint32_t k = 0; k < n_vec; ++k) {
      float pred[7]{};
      infer(X.data() + static_cast<std::size_t>(k) * 35, pred);
      for (int j = 0; j < 7; ++j) {
        const float err = std::abs(pred[j] - Y[static_cast<std::size_t>(k) * 7 + static_cast<std::size_t>(j)]);
        if (err > max_abs_err_nm) max_abs_err_nm = err;
      }
      n_checked++;
    }
    return (n_checked > 0) && (max_abs_err_nm < 1e-4f);
  }

  std::size_t num_layers() const noexcept { return layers_.size(); }

  std::size_t fp32_bytes() const noexcept {
    std::size_t bytes = (35 + 35) * sizeof(float);  // mu + r
    for (const auto& L : layers_) {
      bytes += L.weights.size() * sizeof(float);
      bytes += L.biases.size() * sizeof(float);
    }
    return bytes;
  }

  // Conteo exacto de FLOPs FP32: 70 (normalizacion 35 sub + 35 mul) + 2*MACs + ReLU/skip por capa
  uint64_t flops_per_inf() const noexcept {
    uint64_t flops = 70;  // 35 restas + 35 multiplicaciones de (x - mu) * inv_r
    for (std::size_t idx = 0; idx < layers_.size(); ++idx) {
      const auto& L = layers_[idx];
      const uint64_t macs = static_cast<uint64_t>(L.in_dim) * static_cast<uint64_t>(L.out_dim);
      flops += 2 * macs;
      const bool is_last = (idx + 1 == layers_.size());
      if (!is_last) {
        flops += static_cast<uint64_t>(L.out_dim);  // comparacion ReLU
        if (is_residual_ && idx == 1) flops += static_cast<uint64_t>(L.out_dim);  // suma residual
      }
    }
    return flops;
  }

  uint64_t intops_per_inf() const noexcept { return 0; }

 private:
  bool is_residual_ = false;
  std::array<float, 35> mu_{};
  std::array<float, 35> r_{};
  std::array<float, 35> inv_r_{};
  std::vector<Fp32Layer> layers_;
  mutable std::vector<float> buf_a_;
  mutable std::vector<float> buf_b_;
  mutable std::vector<float> skip_buf_;
};

}  // namespace panda_nn
