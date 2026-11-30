# Experimental PYNQ-Z2 FPGA IP Cores & Linux Kernel Modules for low latency communication

Experimental FPGA IP cores, Linux kernel drivers, and user-space examples targeting the Xilinx Zynq-7000 SoC (**PYNQ-Z2**).

## Intent

The primary intent of this repository is experimental:
- Measure and understand the **CPU overhead** of DDS publish/subscribe data paths in robotics applications on embedded ARM Linux.
- Explore offloading **cyclical best-effort data exchange** into custom FPGA Programmable Logic (PL) IP paired with a Linux kernel module, aiming to reduce CPU serialization, socket, and checksum overhead for real-time use cases.

---

## IP Catalog

| IP Core | Status | Description | HDL | Linux Module |
|---|---|---|---|---|
| **BRAM DMA IP** (`bram_dma_ip`) | Reference / Complete | Pipelined store-compute-forward AXI4-Stream BRAM accelerator with AXI4-Lite CSRs, on-the-fly CRC-32, and level-high `IRQ_F2P` signaling over Xilinx AXI DMA. | [`hdl/bram_dma_ip/`](hdl/bram_dma_ip/) | [`module/bram_dma/`](module/bram_dma/) |
| **RTPS Fastpath IP** (`rtps_fastpath_ip`) | Work in Progress | Hybrid PS+PL RTPS v2.x best-effort cyclic data-plane accelerator with 100 Mbps RMII wire framing, hardware ARP/ICMP handling, 4-entry Reader CAM, and an AXI4 DDR ring engine for large `DATA_FRAG` payloads. | [`hdl/rtps_fastpath_ip/`](hdl/rtps_fastpath_ip/) | [`module/rtps_fpga_ip/`](module/rtps_fpga_ip/) |

### 1. BRAM DMA IP (`bram_dma_ip`)
A baseline PS-PL loopback and compute accelerator built around dual-port Block RAM (up to 64K x 32-bit) and Xilinx AXI DMA (`MM2S` / `S2MM`):
- Streams 32-bit frames from PS DDR into BRAM while computing an on-the-fly CRC-32.
- Executes a pipelined ALU pass over the stored frame and streams the result back to PS DDR through an AXI4-Stream skid buffer.
- Includes a zero-copy `mmap` Linux kernel driver and `test_dma` latency/verification utility.
- See [`hdl/bram_dma_ip/IP_EXPLANATION.md`](hdl/bram_dma_ip/IP_EXPLANATION.md) and [`module/bram_dma/instructions.md`](module/bram_dma/instructions.md).

### 2. RTPS Fastpath IP (`rtps_fastpath_ip`)
A hybrid PS+PL accelerator for cyclic, best-effort OMG DDS / RTPS v2.x topics:
- **Control Plane (PS)**: Standard DDS software handles SPDP/SEDP discovery, participant liveliness, and endpoint matching, then commits matched peer descriptors into the FPGA Endpoint Descriptor Table (EDT).
- **Data Plane (PL)**: Hardware synthesizes Ethernet, IPv4, UDP (with 1's-complement checksums), and RTPS headers at clock rate, streaming over the PYNQ-Z2 100 Mbps RMII PHY (`LAN8720`) or an internal peer emulator (`rtps_peer_emulator.v`).
- See [`hdl/rtps_fastpath_ip/ARCHITECTURE.md`](hdl/rtps_fastpath_ip/ARCHITECTURE.md) and [`hdl/rtps_fastpath_ip/IP_EXPLANATION.md`](hdl/rtps_fastpath_ip/IP_EXPLANATION.md).

---

## Work in Progress: RTPS IP & Fast DDS Example

The `rtps_fastpath_ip` core and its Linux driver are actively being brought to completion. A working demonstration using **eProsima Fast DDS** is available in [`fastdds_fpga_fastpath/`](fastdds_fpga_fastpath/).

### How Fast DDS Uses the IP
1. **Discovery in Software**: A standard Fast DDS `DomainParticipant` runs on the ARM PS to perform SPDP/SEDP discovery over UDP. On endpoint match, `FpgaFastpathBridge` extracts the remote IP, port, MAC, and GUID and programs the FPGA EDT over AXI4-Lite.
2. **Zero-Copy Cyclic Exchange**: The application writes directly into a coherent `mmap` DDR buffer (`zero_copy_loan()`) and triggers hardware transmission, bypassing Fast DDS CDR marshaling and the Linux kernel TCP/IP stack on the hot path.

### Small vs. Large Payload Architecture
- **Small Payloads (<= 8 KB, e.g., 4,096 B `FastSample`)**: Transferred between PS DDR and on-chip FPGA BRAM via Xilinx AXI DMA (`MM2S` / `S2MM`). The PL frames each sample as an RTPS `DATA` (`0x15`) submessage split across 3 IPv4 fragments (1,500 B Ethernet MTU).
- **Large Payloads (> 8 KB, e.g., 5 MiB `LargeSample5MB`)**: Handled by `rtps_ddr_dma_engine` (AXI4 Full Master connected to Zynq `S_AXI_HP1`), which streams directly from coherent PS DDR ring buffers. On TX, payloads are segmented into <= 1,404-byte RTPS `DATA_FRAG` (`0x16`) submessages; on RX, validated fragments are written directly to their target DDR ring offset (Direct Data Placement) with hardware bitmap tracking.

### Measured Benchmark Snapshot (2,000 Hz, 4,096 B `FastSample`)
From [`fastdds_fpga_fastpath/Benchmark.md`](fastdds_fpga_fastpath/Benchmark.md) (PYNQ-Z2 100 Mbps PL RMII vs. 1 Gbps PS `eth0`, 100,000-sample sustained run with remote x86 echo):

| Metric | FPGA Fastpath (100 Mbps PL) | Pure Fast DDS (1 Gbps PS) |
|---|---|---|
| Effective TX Rate | 2,000.0 samples/s (65.5 Mbps) | 2,000.0 samples/s (65.5 Mbps) |
| Publish Call Latency (p50 / p99) | 18.7 / 23.3 µs | 341.8 / 706.2 µs |
| Process CPU per Sample | 58.13 µs | 656.58 µs |
| Process CPU Usage (1-core norm.) | 11.63% | 131.31% |
| System CPU Busy (`/proc/stat`) | 0.15% (SoftIRQ: 0.00%) | 69.38% (SoftIRQ: 11.31%) |

> Note: In the recorded 100,000-sample run above, the PL RX path was still under active bring-up (`Inbound RX Samples: 1` user-space delivery despite `stat_rx_samples=300,000` in RTL). See [`fastdds_fpga_fastpath/README.md`](fastdds_fpga_fastpath/README.md) and [`fastdds_fpga_fastpath/Benchmark.md`](fastdds_fpga_fastpath/Benchmark.md) for full details and setup instructions.

### DDS Security Exploration
- Exploring hardware offload of **OMG DDS Security v1.1** (`DDS:Crypto:AES-GCM-GMAC`) payload protection alongside the RTPS fastpath so authenticated/encrypted cyclic samples can bypass software OpenSSL encryption overhead.
- See [`hdl/rtps_fastpath_ip/FRAME_CONSTRUCTION_AND_SECURE_DDS.md`](hdl/rtps_fastpath_ip/FRAME_CONSTRUCTION_AND_SECURE_DDS.md) for the wire-format breakdown and proposed PL offload architecture.

---

## Repository Structure

```
pynq-z2-fpga-ip/
├── constraints/             # PYNQ-Z2 LAN8720 RMII pin & timing constraints
├── fastdds_fpga_fastpath/   # Fast DDS hybrid control/data-plane example & benchmarks
├── hdl/
│   ├── bram_dma_ip/         # Store-and-forward BRAM DMA IP & docs
│   └── rtps_fastpath_ip/    # RTPS v2.x fastpath IP, DDR ring engine, sim & docs
├── module/
│   ├── bram_dma/            # Linux kernel module & test_dma for bram_dma_ip
│   └── rtps_fpga_ip/        # Linux kernel module & transport headers for rtps_fastpath_ip
└── test/                    # Standalone DMA test utilities
```

---

## Future Plans

- **Open-Source EtherCAT FPGA Acceleration (WIP)**: Exploring FPGA-accelerated EtherCAT cyclic frame processing to support open-source EtherCAT master stacks.
- **Low-Latency Robotics Applications (WIP)**: Leveraging these IPs in a distributed robotics setup where an **NXP i.MX 95** (running NPU inference and robotics algorithms) communicates over DDS with a **PYNQ-Z2**, using the PYNQ-Z2 as a low-latency communication bridge between physical hardware (sensors/actuators) and a timing master.
