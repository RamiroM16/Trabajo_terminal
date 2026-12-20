/*
 * fpga_udp_bridge.c — Puente ligero UDP <-> Avalon-MM en el HPS ARM de la Terasic DE25-Nano
 *
 * Corre en el Linux embebido del HPS ARM (Cortex-A76/A55) de la DE25-Nano:
 *   1. Escucha paquetes UDP de 38 bytes desde la PC del laboratorio (./panda_controller):
 *        [0xAA][0x55][35 x int8: q, dq, e, de, ddq_d][CRC-8]
 *   2. Valida cabecera y CRC-8 (polinomio 0x07).
 *   3. Escribe los 35 bytes en 9 palabras de 32 bits al esclavo Avalon-MM `panda_mlp_avalon_mm`
 *      mapeado por /dev/mem en el Lightweight HPS-to-FPGA Bridge.
 *   4. Dispara start (reg 0x00 = 1), espera done_sticky (~2-70 us), lee los 7 pares int16.
 *   5. Devuelve paquete UDP de 17 bytes:
 *        [0xAA][0x55][7 x int16 little-endian][CRC-8]
 *
 * Uso en la DE25-Nano:
 *   sudo ./fpga_udp_bridge --port 5005 --lw-base 0xFF200000 --offset 0x0000
 *
 * Modo prueba en PC (sin hardware FPGA, devuelve ceros válidos para probar red/CRC):
 *   ./fpga_udp_bridge --port 5005 --mock
 */

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#define HDR0 0xAA
#define HDR1 0x55
#define RX_BYTES 38
#define TX_BYTES 17

/* Offsets de registros de 32 bits en panda_mlp_avalon_mm.sv */
#define REG_CTRL_STATUS 0x00
#define REG_CYCLE_COUNT 0x01
#define REG_IN_BASE     0x02
#define REG_OUT_BASE    0x10

static volatile sig_atomic_t g_running = 1;

static void handle_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static uint8_t compute_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

int main(int argc, char** argv) {
    uint16_t udp_port = 5005;
    unsigned long lw_base = 0xFF200000UL; /* Base típica Lightweight HPS-to-FPGA Bridge */
    unsigned long ip_offset = 0x0000UL;   /* Offset asignado en Platform Designer (Qsys) */
    int mock_mode = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            udp_port = (uint16_t)strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--lw-base") == 0 && i + 1 < argc) {
            lw_base = strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) {
            ip_offset = strtoul(argv[++i], NULL, 0);
        } else if (strcmp(argv[i], "--mock") == 0) {
            mock_mode = 1;
        }
    }

    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    int mem_fd = -1;
    void* map_base = MAP_FAILED;
    volatile uint32_t* fpga_regs = NULL;
    const size_t map_span = 4096;

    if (!mock_mode) {
        mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
        if (mem_fd < 0) {
            perror("Error abriendo /dev/mem (ejecuta con sudo en el HPS ARM de la DE25-Nano)");
            return 1;
        }
        map_base = mmap(NULL, map_span, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, (off_t)(lw_base + ip_offset));
        if (map_base == MAP_FAILED) {
            perror("Error en mmap()");
            close(mem_fd);
            return 1;
        }
        fpga_regs = (volatile uint32_t*)map_base;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("Error creando socket UDP");
        return 1;
    }

    struct sockaddr_in srv_addr;
    memset(&srv_addr, 0, sizeof(srv_addr));
    srv_addr.sin_family = AF_INET;
    srv_addr.sin_addr.s_addr = INADDR_ANY;
    srv_addr.sin_port = htons(udp_port);

    if (bind(sock, (struct sockaddr*)&srv_addr, sizeof(srv_addr)) < 0) {
        perror("Error en bind() UDP");
        close(sock);
        return 1;
    }

    printf("DE25-Nano FPGA UDP Bridge activo en puerto %u (%s)\n",
           udp_port, mock_mode ? "MODO MOCK" : "MODO HARDWARE AVALON-MM");

    uint64_t ok_pkts = 0, bad_pkts = 0;
    uint8_t rx[RX_BYTES];
    uint8_t tx[TX_BYTES];

    while (g_running) {
        struct sockaddr_in cli_addr;
        socklen_t cli_len = sizeof(cli_addr);
        ssize_t n = recvfrom(sock, rx, sizeof(rx), 0, (struct sockaddr*)&cli_addr, &cli_len);
        if (n != RX_BYTES) {
            if (n > 0) bad_pkts++;
            continue;
        }

        if (rx[0] != HDR0 || rx[1] != HDR1 || rx[37] != compute_crc8(rx, 37)) {
            bad_pkts++;
            continue;
        }

        uint32_t out_w[4] = {0, 0, 0, 0};

        if (!mock_mode) {
            /* 1. Escribir 35 bytes int8 empaquetados en 9 palabras de 32 bits */
            for (int w = 0; w < 9; ++w) {
                uint32_t val = 0;
                for (int b = 0; b < 4; ++b) {
                    int idx = w * 4 + b;
                    if (idx < 35) {
                        val |= ((uint32_t)rx[2 + idx]) << (b * 8);
                    }
                }
                fpga_regs[REG_IN_BASE + w] = val;
            }

            /* 2. Disparar inferencia en la FPGA */
            fpga_regs[REG_CTRL_STATUS] = 1U;

            /* 3. Espera activa (busy-wait) por done_sticky (bit 1): ~2 a 70 us */
            uint32_t guard = 0;
            while (((fpga_regs[REG_CTRL_STATUS] & 0x2U) == 0U) && guard < 1000000U) {
                guard++;
            }

            /* 4. Leer los 7 pares int16 desde regs 0x10..0x13 */
            out_w[0] = fpga_regs[REG_OUT_BASE + 0];
            out_w[1] = fpga_regs[REG_OUT_BASE + 1];
            out_w[2] = fpga_regs[REG_OUT_BASE + 2];
            out_w[3] = fpga_regs[REG_OUT_BASE + 3];
        }

        /* Empaquetar respuesta de 17 bytes [0xAA][0x55][14 B little-endian][CRC-8] */
        tx[0] = HDR0;
        tx[1] = HDR1;
        memcpy(&tx[2],  &out_w[0], 4); /* tau[0], tau[1] */
        memcpy(&tx[6],  &out_w[1], 4); /* tau[2], tau[3] */
        memcpy(&tx[10], &out_w[2], 4); /* tau[4], tau[5] */
        memcpy(&tx[14], &out_w[3], 2); /* tau[6] */
        tx[16] = compute_crc8(tx, 16);

        (void)sendto(sock, tx, sizeof(tx), 0, (struct sockaddr*)&cli_addr, cli_len);
        ok_pkts++;
    }

    printf("\nCerrando puente UDP | Paquetes OK: %llu | Paquetes descartados: %llu\n",
           (unsigned long long)ok_pkts, (unsigned long long)bad_pkts);

    close(sock);
    if (map_base != MAP_FAILED) munmap(map_base, map_span);
    if (mem_fd >= 0) close(mem_fd);
    return 0;
}
