CC ?= gcc
CFLAGS = -O3 -Wall -Wextra -Wpedantic

all: fpga_udp_bridge

fpga_udp_bridge: fpga_udp_bridge.c
	$(CC) $(CFLAGS) -o $@ $<

# Compilación cruzada desde PC x86_64 hacia ARM64 (Agilex 5 HPS Cortex-A76/A55):
#   make CC=aarch64-linux-gnu-gcc
clean:
	rm -f fpga_udp_bridge
