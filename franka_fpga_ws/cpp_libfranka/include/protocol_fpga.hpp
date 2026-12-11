#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

#include "panda_types.hpp"

namespace panda_ctrl {

// Protocolo binario fijo PC <-> FPGA (Pipeline v3.0, Sección 4.3)
constexpr uint8_t kFrameHeader0 = 0xAA;
constexpr uint8_t kFrameHeader1 = 0x55;
constexpr std::size_t kTxPacketBytes = 38;  // [0xAA][0x55][35 x int8][CRC-8]
constexpr std::size_t kRxPacketBytes = 17;  // [0xAA][0x55][7 x int16 LE][CRC-8]
constexpr double kOutputScaleNmPerLsb = 1.0 / 256.0;  // 0 -> 0.0 Nm exacto, 3.91 mNm/LSB

// CRC-8 estándar (polinomio 0x07, init 0x00) sobre [data, len)
inline uint8_t compute_crc8(const uint8_t* data, std::size_t len) noexcept {
  uint8_t crc = 0x00;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

// Constantes precalculadas offline (solo sobre train) para cuantizar las 35 entradas en O(35)
struct OfflineInputScaler {
  Vec35 mu{};
  Vec35 k{};  // k_i = 127.0 / r_i (pre-fusionado offline, cero recálculo en inferencia)

  void quantize_to_int8(
      const Vec7& q,
      const Vec7& dq,
      const Vec7& e,
      const Vec7& de,
      const Vec7& ddq_d,
      std::array<int8_t, 35>& out_q) const noexcept {
    auto quant_one = [&](std::size_t idx, double val) noexcept -> int8_t {
      const double scaled = std::round((val - mu[idx]) * k[idx]);
      return static_cast<int8_t>(std::clamp(scaled, -127.0, 127.0));
    };
    for (std::size_t j = 0; j < 7; ++j) {
      out_q[0 + j] = quant_one(0 + j, q[j]);
      out_q[7 + j] = quant_one(7 + j, dq[j]);
      out_q[14 + j] = quant_one(14 + j, e[j]);
      out_q[21 + j] = quant_one(21 + j, de[j]);
      out_q[28 + j] = quant_one(28 + j, ddq_d[j]);
    }
  }
};

// Empaqueta trama PC -> FPGA (38 bytes)
inline void pack_pc_to_fpga(
    const std::array<int8_t, 35>& q_in,
    std::array<uint8_t, kTxPacketBytes>& pkt) noexcept {
  pkt[0] = kFrameHeader0;
  pkt[1] = kFrameHeader1;
  for (std::size_t i = 0; i < 35; ++i) {
    pkt[2 + i] = static_cast<uint8_t>(q_in[i]);
  }
  pkt[37] = compute_crc8(pkt.data(), 37);
}

// Desempaqueta y valida trama FPGA -> PC (17 bytes); retorna false si cabecera o CRC fallan
inline bool unpack_fpga_to_pc(
    const std::array<uint8_t, kRxPacketBytes>& pkt,
    Vec7& tau_nm_out) noexcept {
  if (pkt[0] != kFrameHeader0 || pkt[1] != kFrameHeader1) return false;
  const uint8_t expected_crc = compute_crc8(pkt.data(), 16);
  if (pkt[16] != expected_crc) return false;

  for (std::size_t j = 0; j < 7; ++j) {
    const uint16_t lo = pkt[2 + 2 * j];
    const uint16_t hi = pkt[2 + 2 * j + 1];
    const int16_t raw_i16 = static_cast<int16_t>(lo | (hi << 8));
    tau_nm_out[j] = static_cast<double>(raw_i16) * kOutputScaleNmPerLsb;
  }
  return true;
}

// Cliente UDP síncrono de baja latencia (< 150 us RTT en Ethernet Gigabit hacia DE25-Nano)
// Sin asignaciones dinámicas en exchange_blocking_us().
class FpgaUdpClient {
 public:
  FpgaUdpClient() = default;
  ~FpgaUdpClient() { close_socket(); }

  bool open(const std::string& fpga_ip, uint16_t fpga_port, uint16_t local_port = 0) {
    close_socket();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;

    if (local_port != 0) {
      sockaddr_in local_addr{};
      local_addr.sin_family = AF_INET;
      local_addr.sin_addr.s_addr = INADDR_ANY;
      local_addr.sin_port = htons(local_port);
      if (::bind(fd_, reinterpret_cast<sockaddr*>(&local_addr), sizeof(local_addr)) < 0) {
        close_socket();
        return false;
      }
    }

    std::memset(&peer_addr_, 0, sizeof(peer_addr_));
    peer_addr_.sin_family = AF_INET;
    peer_addr_.sin_port = htons(fpga_port);
    if (::inet_pton(AF_INET, fpga_ip.c_str(), &peer_addr_.sin_addr) != 1) {
      close_socket();
      return false;
    }
    return true;
  }

  void close_socket() noexcept {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  // Envía 38 bytes y espera 17 bytes con límite estricto (por defecto timeout_us = 350 us)
  // para jamás exceder la ventana de 1 ms de libfranka.
  bool exchange(
      const std::array<uint8_t, kTxPacketBytes>& tx,
      Vec7& tau_nm_out,
      int timeout_us = 350) noexcept {
    if (fd_ < 0) return false;
    const ssize_t sent = ::sendto(
        fd_, tx.data(), tx.size(), MSG_DONTWAIT,
        reinterpret_cast<const sockaddr*>(&peer_addr_), sizeof(peer_addr_));
    if (sent != static_cast<ssize_t>(tx.size())) return false;

    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    // poll() tiene resolución de ms; para sub-ms usamos ppoll() con timespec en nanosegundos
    timespec ts{};
    ts.tv_sec = 0;
    ts.tv_nsec = static_cast<long>(timeout_us) * 1000L;
    const int ready = ::ppoll(&pfd, 1, &ts, nullptr);
    if (ready <= 0 || !(pfd.revents & POLLIN)) return false;

    std::array<uint8_t, kRxPacketBytes> rx{};
    const ssize_t recvd = ::recv(fd_, rx.data(), rx.size(), MSG_DONTWAIT);
    if (recvd != static_cast<ssize_t>(rx.size())) return false;
    return unpack_fpga_to_pc(rx, tau_nm_out);
  }

 private:
  int fd_ = -1;
  sockaddr_in peer_addr_{};
};

}  // namespace panda_ctrl
