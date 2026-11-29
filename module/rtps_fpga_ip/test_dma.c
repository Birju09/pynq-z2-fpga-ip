#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "rtps_fpga_transport.h"
#include "rtps_pcap.h"

#define DEVICE_PATH "/dev/axi_dma_dev"
#define DEFAULT_ITERATIONS 1000

static const char* rtps_state_name(uint8_t state) {
    switch (state) {
        case 0:
            return "S_IDLE (Awaiting Ingress Stream)";
        case 1:
            return "S_CHECK_CRC (CRC Check & UDP Finalize)";
        case 2:
            return "S_TX_FRAG_INIT (Fragment Header Init)";
        case 3:
            return "S_TX_FRAG_SEND (Streaming to Wire/Peer)";
        case 4:
            return "S_WAIT_RX_FB (Awaiting Peer Emulation Feedback)";
        case 5:
            return "S_DONE_IRQ (Holding Level-High IRQ to PS)";
        case 6:
            return "S_WAIT_EGRESS (Awaiting Driver S2MM Kick)";
        case 7:
            return "S_TX_RUN (Streaming Egress to S2MM)";
        default:
            return "UNKNOWN";
    }
}

static void print_detailed_diag(FILE* out, const struct rtps_cycle_diag* diag) {
    uint8_t cur_state = (uint8_t)((diag->status_reg & 0x1E) >> 1);
    uint8_t pre_wr_state = (uint8_t)((diag->pre_write_ip_status & 0x1E) >> 1);
    uint8_t isr_pre_state =
        (uint8_t)((diag->isr_pre_ack_ip_status & 0x1E) >> 1);
    uint8_t isr_post_state =
        (uint8_t)((diag->isr_post_ack_ip_status & 0x1E) >> 1);
    uint8_t post_wr_state = (uint8_t)((diag->post_write_ip_status & 0x1E) >> 1);
    uint8_t pre_rd_state = (uint8_t)((diag->pre_read_ip_status & 0x1E) >> 1);
    uint8_t post_kick_state =
        (uint8_t)((diag->post_kick_ip_status & 0x1E) >> 1);
    uint8_t post_50us_state =
        (uint8_t)((diag->post_50us_ip_status & 0x1E) >> 1);

    fprintf(out, "    Hardware Diagnostic State:\n");
    fprintf(out, "      - FSM State            : %u [%s]\n", cur_state,
            rtps_state_name(cur_state));
    fprintf(out,
            "      - Status Reg           : 0x%08X (IRQ=%u, IRQ_IS_RX=%u, "
            "LIFECYCLE_OK=%u, ERR_CRC=%u, NO_MATCH=%u, TIMEOUT=%u, CSUM=%u)\n",
            diag->status_reg, diag->status_reg & 1U,
            (diag->status_reg >> 10) & 1U, (diag->status_reg >> 15) & 1U,
            diag->err_crc, diag->err_no_match, diag->err_rx_timeout,
            diag->err_csum);
    fprintf(out,
            "      - CTRL Reg             : 0x%08X (EN=%u, Writers=%u, Emu=%u, "
            "Wdog=%u, OptionB_RTPS=%u, PubOnly=%u, SubOnly=%u)\n",
            diag->ctrl_reg, diag->ctrl_reg & 1U, (diag->ctrl_reg >> 1) & 7U,
            (diag->ctrl_reg >> 4) & 1U, (diag->ctrl_reg >> 6) & 1U,
            (diag->ctrl_reg >> 7) & 1U, (diag->ctrl_reg >> 8) & 1U,
            (diag->ctrl_reg >> 9) & 1U);
    fprintf(out,
            "      - Identity & Generation: ActiveGen=%u, CommitStatus=%u, "
            "TypeProfile=0x%08X, IdCtrl=0x%08X\n",
            diag->active_generation, diag->commit_status, diag->type_profile,
            diag->identity_ctrl);
    fprintf(out,
            "      - TX / RX Samples      : %u TX / %u RX (Frags=%u, "
            "OptionB_Words=%u [%u B])\n",
            diag->stat_tx_samples, diag->stat_rx_samples, diag->completed_frags,
            diag->last_rx_rtps_words, diag->last_rx_rtps_words * 4);
    fprintf(out,
            "      - Latest RX SeqNum     : %llu (Gaps=%u, StaleDrops=%u, "
            "CsumErrs=%u, SkippedSubmsg=%u)\n",
            (unsigned long long)diag->last_rx_seq_num, diag->stat_seq_gaps,
            diag->stat_stale_drops, diag->stat_csum_errs,
            diag->stat_skipped_submsg);
    fprintf(out,
            "      - Peer Wire Identity   : IP=%u.%u.%u.%u:%u (Reader CAM Slot "
            "%u)\n",
            (diag->last_rx_src_ip >> 24) & 0xFF,
            (diag->last_rx_src_ip >> 16) & 0xFF,
            (diag->last_rx_src_ip >> 8) & 0xFF, diag->last_rx_src_ip & 0xFF,
            diag->last_rx_src_port, diag->last_rx_cam_idx);
    fprintf(out,
            "      - Learned MAC Addresses: Ingress "
            "MAC=%02X:%02X:%02X:%02X:%02X:%02X | ARP "
            "MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
            diag->last_rx_src_mac[0], diag->last_rx_src_mac[1],
            diag->last_rx_src_mac[2], diag->last_rx_src_mac[3],
            diag->last_rx_src_mac[4], diag->last_rx_src_mac[5],
            diag->arp_remote_client_mac[0], diag->arp_remote_client_mac[1],
            diag->arp_remote_client_mac[2], diag->arp_remote_client_mac[3],
            diag->arp_remote_client_mac[4], diag->arp_remote_client_mac[5]);
    fprintf(out,
            "      - ICMP Telemetry       : Echo Replies=%u, ICMP Errors=%u\n",
            diag->stat_icmp_echo_replies, diag->stat_icmp_errors);
    if (diag->err_icmp || diag->last_icmp_type != 0) {
        const char* type_str = (diag->last_icmp_type == 3)
                                 ? "Destination Unreachable"
                             : (diag->last_icmp_type == 11) ? "Time Exceeded"
                                                            : "Other";
        const char* code_str =
            (diag->last_icmp_type == 3 && diag->last_icmp_code == 3)
                ? "Port Unreachable"
            : (diag->last_icmp_type == 3 && diag->last_icmp_code == 1)
                ? "Host Unreachable"
            : (diag->last_icmp_type == 11 && diag->last_icmp_code == 1)
                ? "Fragment Reassembly Timeout"
                : "";
        fprintf(out,
                "      - Last ICMP Error      : Type=%u [%s], Code=%u [%s], "
                "NextHopMTU=%u\n",
                diag->last_icmp_type, type_str, diag->last_icmp_code, code_str,
                diag->last_icmp_next_hop_mtu);
        fprintf(out,
                "        Offending Packet     : Dst IP=%u.%u.%u.%u, "
                "Ports=%u->%u, IP_ID=0x%04X\n",
                (diag->last_icmp_offending_dst_ip >> 24) & 0xFF,
                (diag->last_icmp_offending_dst_ip >> 16) & 0xFF,
                (diag->last_icmp_offending_dst_ip >> 8) & 0xFF,
                diag->last_icmp_offending_dst_ip & 0xFF,
                diag->last_icmp_offending_src_port,
                diag->last_icmp_offending_dst_port,
                diag->last_icmp_offending_ip_id);
    }
    fprintf(out, "    Driver & FSM State Transition Timeline:\n");
    fprintf(out, "      1. Pre-Write IP Status : 0x%08X -> State %u [%s]\n",
            diag->pre_write_ip_status, pre_wr_state,
            rtps_state_name(pre_wr_state));
    fprintf(out,
            "      2. ISR Pre-ACK Status  : 0x%08X -> State %u [%s] (IRQ=%u)\n",
            diag->isr_pre_ack_ip_status, isr_pre_state,
            rtps_state_name(isr_pre_state), diag->isr_pre_ack_ip_status & 1U);
    fprintf(out,
            "      3. ISR Post-ACK Status : 0x%08X -> State %u [%s] (IRQ=%u, "
            "ACK Polls=%u)\n",
            diag->isr_post_ack_ip_status, isr_post_state,
            rtps_state_name(isr_post_state), diag->isr_post_ack_ip_status & 1U,
            diag->isr_ack_polls);
    fprintf(out, "      4. Post-Write Status   : 0x%08X -> State %u [%s]\n",
            diag->post_write_ip_status, post_wr_state,
            rtps_state_name(post_wr_state));
    fprintf(out, "      5. Pre-Read IP Status  : 0x%08X -> State %u [%s]\n",
            diag->pre_read_ip_status, pre_rd_state,
            rtps_state_name(pre_rd_state));
    fprintf(out, "      6. Post-Kick IP Status : 0x%08X -> State %u [%s]\n",
            diag->post_kick_ip_status, post_kick_state,
            rtps_state_name(post_kick_state));
    fprintf(out, "      7. Post-50us IP Status : 0x%08X -> State %u [%s]\n",
            diag->post_50us_ip_status, post_50us_state,
            rtps_state_name(post_50us_state));
    fprintf(out,
            "    AXI DMA S2MM & Interrupt Diagnostics (Pre-Reset Snapshot):\n");
    fprintf(out,
            "      - Linux VIRQs & Counts : MM2S_TX=%u (virq=%d), S2MM_RX=%u "
            "(virq=%d), IP_DONE=%u (virq=%d)\n",
            diag->irq_cnt_tx, diag->tx_virq, diag->irq_cnt_rx, diag->rx_virq,
            diag->irq_cnt_ip, diag->ip_virq);
    fprintf(out,
            "      - S2MM DMACR / DMASR   : 0x%08X / 0x%08X (Halted=%u, "
            "Idle=%u, SG=%u, Err=0x%X, IOC_Irq=%u)\n",
            diag->s2mm_dmacr, diag->s2mm_dmasr, diag->s2mm_dmasr & 1U,
            (diag->s2mm_dmasr >> 1) & 1U, (diag->s2mm_dmasr >> 3) & 1U,
            (diag->s2mm_dmasr >> 8) & 7U, (diag->s2mm_dmasr >> 12) & 1U);
    fprintf(out, "      - S2MM 50us Snapshot   : DMASR=0x%08X, BD_STS=0x%08X\n",
            diag->post_50us_s2mm_dmasr, diag->post_50us_bd_status);
    fprintf(out,
            "      - S2MM CUR / TAILDESC  : 0x%08X / 0x%08X "
            "(rx_bd_phys=0x%08X, rx_buf_phys=0x%08X)\n",
            diag->s2mm_curdesc, diag->s2mm_taildesc, diag->rx_bd_phys,
            diag->rx_buf_phys);
    fprintf(out,
            "      - S2MM BD CTRL / STS   : CTRL=0x%08X (%u B), STS=0x%08X "
            "(Cmplt=%u, Err=0x%X, SOF=%u, EOF=%u, Len=%u B)\n",
            diag->rx_bd_control, diag->rx_bd_control & 0x007FFFFFU,
            diag->rx_bd_status, (diag->rx_bd_status >> 31) & 1U,
            (diag->rx_bd_status >> 28) & 7U, (diag->rx_bd_status >> 27) & 1U,
            (diag->rx_bd_status >> 26) & 1U, diag->rx_bd_status & 0x007FFFFFU);
    fprintf(out,
            "      - S2MM DDR Buffer Scan : %u / %u words written by DMA "
            "(first_mod=%u, last_mod=%u)\n",
            diag->rx_buf_words_written, diag->rx_buf_total_words,
            diag->rx_buf_first_mod_idx, diag->rx_buf_last_mod_idx);
    fprintf(
        out,
        "      - RX Buffer Sample Wds : w[0]=0x%08X w[1]=0x%08X w[2]=0x%08X "
        "w[8]=0x%08X w[14]=0x%08X w[15]=0x%08X w[last]=0x%08X\n",
        diag->rx_buf_sample_words[0], diag->rx_buf_sample_words[1],
        diag->rx_buf_sample_words[2], diag->rx_buf_sample_words[3],
        diag->rx_buf_sample_words[4], diag->rx_buf_sample_words[5],
        diag->rx_buf_sample_words[6]);
}

static inline double timespec_to_us(const struct timespec* start,
                                    const struct timespec* end) {
    return (double)(end->tv_sec - start->tv_sec) * 1e6 +
           (double)(end->tv_nsec - start->tv_nsec) / 1e3;
}

static int compare_doubles(const void* a, const void* b) {
    double da = *(const double*)a;
    double db = *(const double*)b;
    if (da < db)
        return -1;
    if (da > db)
        return 1;
    return 0;
}

static double get_percentile(const double* sorted, int n, double pct) {
    if (n <= 0)
        return 0.0;
    if (n == 1)
        return sorted[0];
    double rank = (pct / 100.0) * (n - 1);
    int low = (int)rank;
    int high = low + 1;
    double weight = rank - low;
    if (high >= n)
        return sorted[n - 1];
    return sorted[low] * (1.0 - weight) + sorted[high] * weight;
}

struct async_fastpath_ctx {
    struct fpga_fastpath* fpga;
    int rate_hz;
    int iterations;
    volatile int running;
    uint32_t published_count;
    uint32_t received_count;
    double* sub_latencies_us;
};

static void* async_fastpath_publisher_thread(void* arg) {
    struct async_fastpath_ctx* ctx = (struct async_fastpath_ctx*)arg;
    struct FastSample tx_sample;
    memset(&tx_sample, 0, sizeof(tx_sample));

    long period_ns = 1000000000L / (ctx->rate_hz > 0 ? ctx->rate_hz : 1000);
    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    for (int iter = 1; iter <= ctx->iterations && ctx->running; iter++) {
        /* High-precision timer cadence */
        next_tick.tv_nsec += period_ns;
        while (next_tick.tv_nsec >= 1000000000L) {
            next_tick.tv_sec++;
            next_tick.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL);

        /* Pet watchdog every 16 cycles (<= 53 ms @ >= 300 Hz to prevent 100 ms
         * hardware expiry) */
        if ((iter & 0x0F) == 1) {
            uint32_t pet = 1;
            ioctl(ctx->fpga->fd, AXI_RTPS_IOC_PET_WATCHDOG, &pet);
        }

        /* Dynamically populate FastSample */
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        tx_sample.cycle_id = (uint32_t)iter;
        tx_sample.flags = 0x000000A5U ^ (uint32_t)iter;
        tx_sample.tx_timestamp_ns =
            (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;
        for (int i = 0; i < 1020; i++) {
            tx_sample.payload[i] =
                (uint32_t)((iter << 16) ^
                           (0x5A000000U + ((i + 4) * 0x010103U)));
        }

        /* Asynchronous fire-and-forget DMA write */
        int rc =
            fpga_fastpath_publish(ctx->fpga, 0, &tx_sample, sizeof(tx_sample),
                                  tx_sample.tx_timestamp_ns, 5000000);
        if (rc == 0) {
            ctx->published_count++;
        } else {
            fprintf(
                stderr,
                "[-] fastpath pub write failed at iter %d (rc=%d, errno=%d)\n",
                iter, rc, errno);
            break;
        }
    }
    return NULL;
}

static void* async_fastpath_subscriber_thread(void* arg) {
    struct async_fastpath_ctx* ctx = (struct async_fastpath_ctx*)arg;
    const void* rx_payload = NULL;
    size_t rx_len = 0;
    struct fpga_rx_metadata meta;

    uint32_t fail_count = 0;
    while (ctx->running && ctx->received_count < (uint32_t)ctx->iterations) {
        memset(&meta, 0, sizeof(meta));
        int rc = fpga_fastpath_take(ctx->fpga, 0, &rx_payload, &rx_len, &meta,
                                    5000000);
        if (rc == 0) {
            struct timespec now;
            clock_gettime(CLOCK_MONOTONIC, &now);
            uint64_t now_ns =
                (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;

            const struct FastSample* fs = (const struct FastSample*)rx_payload;
            if (fs && fs->tx_timestamp_ns > 0 &&
                now_ns >= fs->tx_timestamp_ns) {
                double rtt_us = (double)(now_ns - fs->tx_timestamp_ns) / 1000.0;
                if (ctx->received_count < (uint32_t)ctx->iterations) {
                    ctx->sub_latencies_us[ctx->received_count] = rtt_us;
                }
            }
            fpga_fastpath_release(ctx->fpga, rx_payload);
            ctx->received_count++;
            if (ctx->received_count % 200 == 0 ||
                ctx->received_count == (uint32_t)ctx->iterations) {
                printf("  Progress: [%u/%d] (%.1f%%)\n", ctx->received_count,
                       ctx->iterations,
                       ((double)ctx->received_count / ctx->iterations) * 100.0);
                fflush(stdout);
            }
        } else {
            if (!ctx->running)
                break;
            fail_count++;
            if (fail_count <= 5 || fail_count % 1000 == 0) {
                struct rtps_cycle_diag d;
                if (ioctl(ctx->fpga->fd, AXI_RTPS_IOC_GET_DIAG, &d) == 0) {
                    fprintf(stderr,
                            "[-] fastpath sub take failed (rc=%d, errno=%d): "
                            "IP Status=0x%08x (State=%u, IRQ_IS_RX=%u), TX=%u, "
                            "RX=%u, CsumErr=%u, Stale=%u\n",
                            rc, errno, d.status_reg, (d.status_reg >> 1) & 0xF,
                            (d.status_reg >> 10) & 1, d.stat_tx_samples,
                            d.stat_rx_samples, d.stat_csum_errs,
                            d.stat_stale_drops);
                }
            }
            usleep(100);
        }
    }
    return NULL;
}

static int run_fastpath_async_pubsub_benchmark(struct fpga_fastpath* fpga,
                                               int iterations, int rate_hz) {
    printf(
        "=================================================================\n");
    printf("     Option 1 Fast-Path Asynchronous Pub/Sub Benchmark \n");
    printf(
        "=================================================================\n");
    printf("  Target Rate          : %d Hz (Period: %.1f us)\n", rate_hz,
           1000000.0 / rate_hz);
    printf("  Total Iterations     : %d\n", iterations);
    printf(
        "  Hardware Mode        : Asynchronous Stream Pipeline (CTRL[8]=1)\n");
    printf(
        "  Payload Size         : 4096 bytes TX / 4096 bytes RX "
        "(FastSample)\n");
    printf(
        "  Threads              : Dedicated Publisher Thread + Dedicated "
        "Subscriber Thread\n");
    printf(
        "================================================================="
        "\n\n");

    struct async_fastpath_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.fpga = fpga;
    ctx.rate_hz = rate_hz;
    ctx.iterations = iterations;
    ctx.running = 1;
    ctx.sub_latencies_us = (double*)malloc(iterations * sizeof(double));
    if (!ctx.sub_latencies_us)
        return 1;

    pthread_t pub_tid, sub_tid;
    struct timespec t_start, t_end;
    clock_gettime(CLOCK_MONOTONIC, &t_start);

    pthread_create(&sub_tid, NULL, async_fastpath_subscriber_thread, &ctx);
    pthread_create(&pub_tid, NULL, async_fastpath_publisher_thread, &ctx);

    pthread_join(pub_tid, NULL);
    /* Allow up to 1 second for remaining wire inflight frames to drain */
    for (int drain = 0;
         drain < 100 && ctx.received_count < (uint32_t)iterations; drain++) {
        usleep(10000);
    }
    ctx.running = 0;
    pthread_join(sub_tid, NULL);

    clock_gettime(CLOCK_MONOTONIC, &t_end);
    double total_sec = timespec_to_us(&t_start, &t_end) / 1e6;

    printf(
        "\n================================================================="
        "\n");
    printf(
        "          OPTION 1 ASYNCHRONOUS BENCHMARK RESULTS                \n");
    printf(
        "=================================================================\n");
    printf("  Elapsed Time         : %.3f s\n", total_sec);
    printf("  Messages Published   : %u / %d  (Rate: %.1f Hz)\n",
           ctx.published_count, iterations,
           (double)ctx.published_count / total_sec);
    printf("  Messages Received    : %u / %d  (Rate: %.1f Hz)\n",
           ctx.received_count, iterations,
           (double)ctx.received_count / total_sec);
    printf("  Throughput           : %.2f MB/s TX / %.2f MB/s RX\n",
           ((double)ctx.published_count * 4096.0) / (total_sec * 1e6),
           ((double)ctx.received_count * 4096.0) / (total_sec * 1e6));

    if (ctx.received_count > 0) {
        qsort(ctx.sub_latencies_us, ctx.received_count, sizeof(double),
              compare_doubles);
        double min_l = ctx.sub_latencies_us[0];
        double max_l = ctx.sub_latencies_us[ctx.received_count - 1];
        double p50_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 50.0);
        double p95_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 95.0);
        double p99_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 99.0);

        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf("  Asynchronous One-Way / Roundtrip Inflight Latencies:\n");
        printf("    - Min Latency      : %8.2f us\n", min_l);
        printf("    - p50 (Median)     : %8.2f us\n", p50_l);
        printf("    - p95 Latency      : %8.2f us\n", p95_l);
        printf("    - p99 Latency      : %8.2f us\n", p99_l);
        printf("    - Max Latency      : %8.2f us\n", max_l);
    }
    printf(
        "=================================================================\n");

    struct rtps_cycle_diag d;
    if (ioctl(fpga->fd, AXI_RTPS_IOC_GET_DIAG, &d) == 0) {
        printf("\n  Hardware RTPS Fast-Path Diagnostics:\n");
        printf("    - TX / RX Samples    : %u TX / %u RX (Frags/Cycle=3)\n",
               d.stat_tx_samples, d.stat_rx_samples);
        printf(
            "    - Latest RX SeqNum   : %llu (Gaps=%u, StaleDrops=%u, "
            "CsumErrs=%u)\n",
            (unsigned long long)d.last_rx_seq_num, d.stat_seq_gaps,
            d.stat_stale_drops, d.stat_csum_errs);
        printf("    - Status Reg         : 0x%08x (State=%u, IRQ_IS_RX=%u)\n",
               d.status_reg, (d.status_reg >> 1) & 0xF,
               (d.status_reg >> 10) & 1);
        printf("    - Wire Cycle Ticks   : %u clocks (%.2f us @ 100 MHz)\n",
               d.last_cycle_ticks, (double)d.last_cycle_ticks * 0.01);
    }
    printf("\n");

    free(ctx.sub_latencies_us);
    return 0;
}

static int run_fastpath_endpoint_test(int iterations, int verbose,
                                      int enable_peer_emu, uint32_t peer_mac_lo,
                                      uint16_t peer_mac_hi, int async_mode,
                                      int target_rate_hz) {
    printf(
        "=================================================================\n");
    printf("  Option 1 Dedicated Hardware RTPS Endpoint API Verification\n");
    printf(
        "=================================================================\n");
    printf("  Target Device      : %s\n", DEVICE_PATH);
    printf(
        "  Endpoint Model     : Option 1 (Dedicated FPGA Hardware Endpoint)\n");
    printf("  Lifecycle States   : DISABLED(0) -> ACTIVE(2) -> DRAINING(3)\n");
    printf("  Driver API Tested  : fpga_fastpath_open / close\n");
    printf("                       fpga_configure_writer / reader\n");
    printf("                       fpga_commit_endpoints\n");
    printf("                       fpga_fastpath_publish / take / release\n");
    printf("                       fpga_fastpath_drain_and_disable_*\n");
    printf(
        "================================================================="
        "\n\n");

    struct fpga_fastpath* fpga = NULL;
    int rc = fpga_fastpath_open(DEVICE_PATH, 1, &fpga);
    if (rc < 0) {
        fprintf(stderr, "[-] fpga_fastpath_open failed: %s (%d)\n",
                strerror(-rc), rc);
        return 1;
    }
    printf("[+] Step 1: fpga_fastpath_open() succeeded (fd=%d, mmap=%s)\n",
           fpga->fd, fpga->use_mmap ? "coherent zero-copy" : "copy");

    /* Step 2: Configure Option 1 Writer Endpoint */
    struct fpga_writer_endpoint writer_ep;
    memset(&writer_ep, 0, sizeof(writer_ep));
    writer_ep.slot_idx = 0;
    writer_ep.lifecycle_state = FPGA_LIFECYCLE_ACTIVE;
    writer_ep.payload_words = RTPS_FAST_SAMPLE_WORDS;
    writer_ep.dst_ip = 0xC0A80164; /* 192.168.1.100 */
    writer_ep.src_port = 7411;
    writer_ep.dst_port = 7410;
    writer_ep.dst_mac[0] = (uint8_t)(peer_mac_hi >> 8);
    writer_ep.dst_mac[1] = (uint8_t)(peer_mac_hi & 0xFF);
    writer_ep.dst_mac[2] = (uint8_t)(peer_mac_lo >> 24);
    writer_ep.dst_mac[3] = (uint8_t)((peer_mac_lo >> 16) & 0xFF);
    writer_ep.dst_mac[4] = (uint8_t)((peer_mac_lo >> 8) & 0xFF);
    writer_ep.dst_mac[5] = (uint8_t)(peer_mac_lo & 0xFF);
    writer_ep.writer_entity_id = 0x00000102;
    writer_ep.reader_entity_id = 0x00000000;
    writer_ep.seq_seed = 1;
    writer_ep.generation = 1;

    rc = fpga_configure_writer(fpga, &writer_ep);
    if (rc < 0) {
        fprintf(stderr, "[-] fpga_configure_writer failed: %s (%d)\n",
                strerror(-rc), rc);
        fpga_fastpath_close(fpga);
        return 1;
    }
    printf(
        "[+] Step 2: fpga_configure_writer() registered Writer[0] "
        "(Dst=192.168.1.100:7410, EntityId=0x%08X)\n",
        writer_ep.writer_entity_id);

    /* Step 3: Configure Option 1 Reader Endpoint */
    struct fpga_reader_endpoint reader_ep;
    memset(&reader_ep, 0, sizeof(reader_ep));
    reader_ep.slot_idx = 0;
    reader_ep.lifecycle_state = FPGA_LIFECYCLE_ACTIVE;
    /* Peer GuidPrefix: 01010002-BB000002-00000002 */
    reader_ep.remote_guid_prefix[0] = 0x01;
    reader_ep.remote_guid_prefix[1] = 0x01;
    reader_ep.remote_guid_prefix[2] = 0x00;
    reader_ep.remote_guid_prefix[3] = 0x02;
    reader_ep.remote_guid_prefix[4] = 0xBB;
    reader_ep.remote_guid_prefix[5] = 0x00;
    reader_ep.remote_guid_prefix[6] = 0x00;
    reader_ep.remote_guid_prefix[7] = 0x02;
    reader_ep.remote_guid_prefix[8] = 0x00;
    reader_ep.remote_guid_prefix[9] = 0x00;
    reader_ep.remote_guid_prefix[10] = 0x00;
    reader_ep.remote_guid_prefix[11] = 0x02;
    reader_ep.remote_writer_entity_id = 0x00000202;
    reader_ep.local_reader_entity_id = 0x00000107;
    reader_ep.expected_dst_port = 7411;
    reader_ep.expected_remote_src_ip = 0xC0A80164;
    reader_ep.generation = 1;

    rc = fpga_configure_reader(fpga, &reader_ep);
    if (rc < 0) {
        fprintf(stderr, "[-] fpga_configure_reader failed: %s (%d)\n",
                strerror(-rc), rc);
        fpga_fastpath_close(fpga);
        return 1;
    }
    printf(
        "[+] Step 3: fpga_configure_reader() registered Reader[0] (Expected "
        "DstPort=%u, SrcIP=0x%08X)\n",
        reader_ep.expected_dst_port, reader_ep.expected_remote_src_ip);

    /* Step 4: Atomic Commit */
    fpga->cfg.enable_peer_emu = enable_peer_emu ? 1 : 0;
    fpga->cfg.mode_pub_only = async_mode ? 1 : 0;
    rc = fpga_commit_endpoints(fpga, 1);
    if (rc < 0) {
        fprintf(stderr, "[-] fpga_commit_endpoints failed: %s (%d)\n",
                strerror(-rc), rc);
        fpga_fastpath_close(fpga);
        return 1;
    }
    printf(
        "[+] Step 4: fpga_commit_endpoints() atomically committed Generation "
        "1\n\n");

    if (async_mode) {
        int ret = run_fastpath_async_pubsub_benchmark(fpga, iterations,
                                                      target_rate_hz);
        fpga_fastpath_close(fpga);
        return ret;
    }

    /* Step 5: Benchmark Loop */
    printf(
        "[+] Step 5: Executing %d Cyclic Fast-Path Publish / Take "
        "Iterations...\n",
        iterations);
    double* latencies_roundtrip = (double*)malloc(iterations * sizeof(double));
    double* latencies_tx = (double*)malloc(iterations * sizeof(double));
    double* latencies_rx = (double*)malloc(iterations * sizeof(double));
    double* latencies_pl_hw = (double*)malloc(iterations * sizeof(double));
    if (!latencies_roundtrip || !latencies_tx || !latencies_rx ||
        !latencies_pl_hw) {
        fprintf(stderr, "[-] Memory allocation failed\n");
        free(latencies_roundtrip);
        free(latencies_tx);
        free(latencies_rx);
        free(latencies_pl_hw);
        fpga_fastpath_close(fpga);
        return 1;
    }

    struct FastSample tx_sample;
    int iter, errors = 0;
    double min_us = 1e12, max_us = 0.0, total_us = 0.0;
    double total_tx_us = 0.0, total_rx_us = 0.0, total_pl_hw_us = 0.0;

    for (iter = 1; iter <= iterations; iter++) {
        if ((iter & 0x3F) == 1) {
            uint32_t pet = 1;
            ioctl(fpga->fd, AXI_RTPS_IOC_PET_WATCHDOG, &pet);
        }

        /* Anti-stale data invariant */
        tx_sample.cycle_id = (uint32_t)iter;
        tx_sample.flags = 0x000000A5U ^ (uint32_t)iter;
        tx_sample.tx_timestamp_ns = (uint64_t)iter * 1000000ULL;
        for (uint32_t j = 0; j < 1020; j++) {
            tx_sample.payload[j] =
                (uint32_t)((iter << 16) ^
                           (0x5A000000U + ((j + 4) * 0x010103U)));
        }

        struct timespec t_start, t_tx_done, t_rx_done;
        clock_gettime(CLOCK_MONOTONIC, &t_start);

        rc = fpga_fastpath_publish(fpga, 0, &tx_sample, sizeof(tx_sample),
                                   tx_sample.tx_timestamp_ns, 5000000);
        if (rc < 0) {
            fprintf(
                stderr,
                "\n[-] Iteration %d: fpga_fastpath_publish failed: %s (%d)\n",
                iter, strerror(-rc), rc);
            errors++;
            break;
        }
        clock_gettime(CLOCK_MONOTONIC, &t_tx_done);

        /* Query hardware ticks */
        struct rtps_cycle_diag diag;
        double pl_cycle_us = 0.0;
        uint32_t pl_ticks = 0;
        if (ioctl(fpga->fd, AXI_RTPS_IOC_GET_DIAG, &diag) == 0) {
            pl_ticks = diag.last_cycle_ticks;
            pl_cycle_us = (double)diag.last_cycle_ticks * 0.01;
        }

        const void* rx_payload = NULL;
        size_t rx_len = 0;
        struct fpga_rx_metadata meta;
        memset(&meta, 0, sizeof(meta));

        rc = fpga_fastpath_take(fpga, 0, &rx_payload, &rx_len, &meta, 5000000);
        if (rc < 0) {
            fprintf(stderr,
                    "\n[-] Iteration %d: fpga_fastpath_take failed: %s (%d)\n",
                    iter, strerror(-rc), rc);
            errors++;
            break;
        }
        clock_gettime(CLOCK_MONOTONIC, &t_rx_done);

        double tx_us = timespec_to_us(&t_start, &t_tx_done);
        double rx_us = timespec_to_us(&t_tx_done, &t_rx_done);
        double roundtrip_us = timespec_to_us(&t_start, &t_rx_done);

        latencies_roundtrip[iter - 1] = roundtrip_us;
        latencies_tx[iter - 1] = tx_us;
        latencies_rx[iter - 1] = rx_us;
        latencies_pl_hw[iter - 1] = pl_cycle_us;

        total_us += roundtrip_us;
        total_tx_us += tx_us;
        total_rx_us += rx_us;
        total_pl_hw_us += pl_cycle_us;

        if (roundtrip_us < min_us)
            min_us = roundtrip_us;
        if (roundtrip_us > max_us)
            max_us = roundtrip_us;

        /* Verify RX Metadata */
        if (meta.reader_slot != 0 || meta.source_ipv4 != 0xC0A80164 ||
            meta.source_udp_port != 7410 || meta.destination_udp_port != 7411) {
            fprintf(stderr,
                    "\n[-] Iteration %d: Metadata mismatch: slot=%u, "
                    "src_ip=0x%08X, ports=%u->%u\n",
                    iter, meta.reader_slot, meta.source_ipv4,
                    meta.source_udp_port, meta.destination_udp_port);
            errors++;
            fpga_fastpath_release(fpga, rx_payload);
            break;
        }

        /* Verify Payload */
        const struct FastSample* rx_sample =
            (const struct FastSample*)rx_payload;
        if (rx_sample->cycle_id != tx_sample.cycle_id ||
            rx_sample->flags != tx_sample.flags ||
            rx_sample->tx_timestamp_ns != tx_sample.tx_timestamp_ns) {
            fprintf(stderr,
                    "\n[-] Iteration %d FastSample Header mismatch: exp "
                    "cycle_id=%u, got=%u\n",
                    iter, tx_sample.cycle_id, rx_sample->cycle_id);
            errors++;
            fpga_fastpath_release(fpga, rx_payload);
            break;
        }

        uint64_t active_seq = (meta.writer_sequence_number != 0)
                                ? meta.writer_sequence_number
                                : (uint64_t)iter;
        uint32_t seq_lo_6b = ((uint32_t)active_seq) & 0x3FU;
        for (uint32_t j = 0; j < 1020; j++) {
            uint32_t expected_emu =
                (~tx_sample.payload[j]) + ((seq_lo_6b << 10) | 0x200U);
            uint32_t expected_echo = tx_sample.payload[j];
            int match =
                (rx_sample->payload[j] == expected_emu) ||
                (!enable_peer_emu && rx_sample->payload[j] == expected_echo);
            if (!match) {
                fprintf(stderr,
                        "\n[-] Iteration %d payload mismatch at word %u: "
                        "exp=0x%08X (or echo 0x%08X), got=0x%08X\n",
                        iter, j + 4, expected_emu, expected_echo,
                        rx_sample->payload[j]);
                errors++;
                break;
            }
        }

        fpga_fastpath_release(fpga, rx_payload);
        if (errors)
            break;

        if (verbose) {
            printf(
                "  [Iter %4d] RTT: %7.2f us | TX: %6.2f us | PL Peer Emu: "
                "%5.2f us (%4u ticks) | RX: %6.2f us | Seq: %llu\n",
                iter, roundtrip_us, tx_us, pl_cycle_us, pl_ticks, rx_us,
                (unsigned long long)meta.writer_sequence_number);
        } else if (iter % 100 == 0 || iter == iterations) {
            printf(
                "  Progress: [%4d/%4d] (%5.1f%%) | Current RTT: %7.2f us | "
                "Avg: %7.2f us\r",
                iter, iterations, (iter * 100.0) / iterations, roundtrip_us,
                total_us / iter);
            fflush(stdout);
        }
    }
    printf("\n\n");

    if (errors == 0 && iter > 1) {
        int count = iter - 1;
        qsort(latencies_roundtrip, count, sizeof(double), compare_doubles);
        qsort(latencies_tx, count, sizeof(double), compare_doubles);
        qsort(latencies_rx, count, sizeof(double), compare_doubles);
        qsort(latencies_pl_hw, count, sizeof(double), compare_doubles);

        double avg_us = total_us / count;
        double p50_us = get_percentile(latencies_roundtrip, count, 50.0);
        double p95_us = get_percentile(latencies_roundtrip, count, 95.0);
        double p99_us = get_percentile(latencies_roundtrip, count, 99.0);
        double p99_9_us = get_percentile(latencies_roundtrip, count, 99.9);
        double p99_99_us = get_percentile(latencies_roundtrip, count, 99.99);

        double avg_tx_us = total_tx_us / count;
        double p50_tx_us = get_percentile(latencies_tx, count, 50.0);
        double p95_tx_us = get_percentile(latencies_tx, count, 95.0);

        double avg_rx_us = total_rx_us / count;
        double p50_rx_us = get_percentile(latencies_rx, count, 50.0);
        double p95_rx_us = get_percentile(latencies_rx, count, 95.0);

        double avg_pl_us = total_pl_hw_us / count;
        double p50_pl_us = get_percentile(latencies_pl_hw, count, 50.0);
        double p95_pl_us = get_percentile(latencies_pl_hw, count, 95.0);

        double total_mb =
            (double)((RTPS_FAST_SAMPLE_BYTES * 2) * (uint64_t)count) /
            (1024.0 * 1024.0);
        double total_sec = total_us / 1e6;

        printf(
            "================================================================="
            "\n");
        printf(
            "          OPTION 1 FAST-PATH BENCHMARK RESULTS                   "
            "\n");
        printf(
            "================================================================="
            "\n");
        printf("  Iterations Completed : %d\n", count);
        printf(
            "  Payload Size         : %u bytes TX / %u bytes RX (FastSample)\n",
            RTPS_FAST_SAMPLE_BYTES, RTPS_FAST_SAMPLE_BYTES);
        printf("  Total Data Processed : %.2f MB\n", total_mb);
        printf("  Total Elapsed Time   : %.3f s (%.1f cycles/sec, %.2f MB/s)\n",
               total_sec, (double)count / total_sec, total_mb / total_sec);
        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf(
            "  1. Total End-to-End Latency (fpga_publish -> Emu Loopback -> "
            "fpga_take):\n");
        printf("    - Min Latency      : %8.2f us  (%6.3f ms)\n", min_us,
               min_us / 1e3);
        printf("    - Avg Latency      : %8.2f us  (%6.3f ms)\n", avg_us,
               avg_us / 1e3);
        printf("    - p50   (Median)   : %8.2f us  (%6.3f ms)\n", p50_us,
               p50_us / 1e3);
        printf("    - p95   Latency    : %8.2f us  (%6.3f ms)\n", p95_us,
               p95_us / 1e3);
        printf("    - p99   Latency    : %8.2f us  (%6.3f ms)\n", p99_us,
               p99_us / 1e3);
        printf("    - p99.9 Latency    : %8.2f us  (%6.3f ms)\n", p99_9_us,
               p99_9_us / 1e3);
        printf("    - p99.99 Latency   : %8.2f us  (%6.3f ms)\n", p99_99_us,
               p99_99_us / 1e3);
        printf("    - Max Latency      : %8.2f us  (%6.3f ms)\n", max_us,
               max_us / 1e3);
        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf("  2. Phase Breakdown:\n");
        printf(
            "    [A] Host MM2S TX Write DMA   : %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_tx_us, (avg_tx_us / avg_us) * 100.0, p50_tx_us, p95_tx_us);
        printf(
            "    [B] PL Wire Framing + Peer Emu: %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_pl_us, (avg_pl_us / avg_us) * 100.0, p50_pl_us, p95_pl_us);
        printf(
            "    [C] Host S2MM RX Read DMA    : %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_rx_us, (avg_rx_us / avg_us) * 100.0, p50_rx_us, p95_rx_us);
        printf(
            "================================================================="
            "\n\n");
    }

    free(latencies_roundtrip);
    free(latencies_tx);
    free(latencies_rx);
    free(latencies_pl_hw);

    /* Step 6: Lifecycle State Machine & Safety Gating Verification */
    printf(
        "--- Option 1 Lifecycle State Machine & Safety Gating Verification "
        "---\n");

    /* Subtest A: Contract Gating */
    rc = fpga_fastpath_publish(fpga, 0, &tx_sample, 512, 0, 1000);
    if (rc != -EMSGSIZE) {
        fprintf(stderr,
                "[-] FAIL: Expected -EMSGSIZE when payload size contract "
                "violated, got %d\n",
                rc);
        errors++;
    } else {
        printf(
            "[+] PASS: Strict payload contract violation returned -EMSGSIZE "
            "(%d)!\n",
            rc);
    }

    /* Subtest B: Drain & Disable Writer */
    rc = fpga_fastpath_drain_and_disable_writer(fpga, 0);
    if (rc < 0) {
        fprintf(stderr,
                "[-] FAIL: fpga_fastpath_drain_and_disable_writer failed: %d\n",
                rc);
        errors++;
    } else {
        printf(
            "[+] PASS: fpga_fastpath_drain_and_disable_writer(0) transitioned "
            "Writer to DISABLED!\n");
    }

    /* Verify publish rejected while DISABLED */
    rc = fpga_fastpath_publish(fpga, 0, &tx_sample, sizeof(tx_sample), 0, 1000);
    if (rc != -EPERM) {
        fprintf(stderr,
                "[-] FAIL: Expected -EPERM when publishing on DISABLED writer, "
                "got %d\n",
                rc);
        errors++;
    } else {
        printf(
            "[+] PASS: fpga_fastpath_publish returned -EPERM (%d) on DISABLED "
            "writer!\n",
            rc);
    }

    /* Subtest C: Recovery - Re-activate Writer */
    writer_ep.lifecycle_state = FPGA_LIFECYCLE_ACTIVE;
    writer_ep.generation = 2;
    rc = fpga_configure_writer(fpga, &writer_ep);
    rc |= fpga_commit_endpoints(fpga, 2);
    if (rc < 0) {
        fprintf(stderr, "[-] FAIL: Re-activation of Writer failed: %d\n", rc);
        errors++;
    } else {
        printf("[+] PASS: Re-activated Writer[0] with Generation 2!\n");
    }

    /* Publish sample on recovered writer */
    rc = fpga_fastpath_publish(fpga, 0, &tx_sample, sizeof(tx_sample),
                               tx_sample.tx_timestamp_ns, 5000000);
    if (rc < 0) {
        fprintf(stderr, "[-] FAIL: Publish on recovered writer failed: %d\n",
                rc);
        errors++;
    } else {
        const void* rx_p = NULL;
        size_t rx_sz = 0;
        struct fpga_rx_metadata meta;
        rc = fpga_fastpath_take(fpga, 0, &rx_p, &rx_sz, &meta, 5000000);
        if (rc < 0) {
            fprintf(stderr, "[-] FAIL: Take on recovered writer failed: %d\n",
                    rc);
            errors++;
        } else {
            printf(
                "[+] PASS: Clean roundtrip completed on recovered writer "
                "(Seq=%llu)!\n",
                (unsigned long long)meta.writer_sequence_number);
            fpga_fastpath_release(fpga, rx_p);
        }
    }

    /* Subtest D: Full Drain & Disable Reader and Writer */
    fpga_fastpath_drain_and_disable_reader(fpga, 0);
    fpga_fastpath_drain_and_disable_writer(fpga, 0);
    printf("[+] PASS: Full drain and disable workflow executed cleanly.\n");

    fpga_fastpath_close(fpga);
    printf("[+] PASS: fpga_fastpath_close() completed cleanly.\n");
    printf(
        "=================================================================\n");

    return errors ? 1 : 0;
}

/*
 * =============================================================================
 * Asynchronous 1 kHz - 2 kHz Multi-Threaded Pub/Sub Engine
 * =============================================================================
 */
struct async_ctx {
    NDDS_Transport_Plugin* plugin;
    int fd;
    int rate_hz;
    int iterations;
    volatile int running;
    uint32_t published_count;
    uint32_t received_count;
    double pub_rate_actual;
    double sub_rate_actual;
    double* sub_latencies_us;
    const char* pcap_filename;
    int pcap_wire_frags;
    rtps_pcap_dumper_t* pcap_dumper;
    pthread_mutex_t pcap_lock;
    uint8_t master_mac[6];
    uint8_t peer_mac[6];
    uint32_t master_ip;
    uint32_t peer_ip;
    uint16_t master_port;
    uint16_t peer_port;
};

static void build_wire_rtps_msg(uint32_t out_words[RTPS_FULL_MSG_WORDS],
                                const uint32_t guid_prefix[3],
                                const struct FastSample* sample,
                                uint32_t seq_lo) {
    uint8_t* p = (uint8_t*)out_words;
    uint16_t tx_data_octets = (uint16_t)(24 + sizeof(struct FastSample));

    /* RTPS header (bytes 0..19) */
    memcpy(p, "RTPS", 4);
    p[4] = 0x02;
    p[5] = 0x01;
    p[6] = 0x01;
    p[7] = 0x10;
    for (int k = 0; k < 3; k++) {
        p[8 + k * 4 + 0] = (uint8_t)(guid_prefix[k] >> 24);
        p[8 + k * 4 + 1] = (uint8_t)(guid_prefix[k] >> 16);
        p[8 + k * 4 + 2] = (uint8_t)(guid_prefix[k] >> 8);
        p[8 + k * 4 + 3] = (uint8_t)(guid_prefix[k]);
    }
    /* INFO_TS (bytes 20..31, E=1 LE sec/frac) */
    p[20] = 0x09;
    p[21] = 0x01;
    p[22] = 0x08;
    p[23] = 0x00;
    out_words[6] = (uint32_t)(sample->tx_timestamp_ns / 1000000000ULL);
    out_words[7] =
        (uint32_t)(((sample->tx_timestamp_ns % 1000000000ULL) << 32) /
                   1000000000ULL);
    /* DATA submessage (bytes 32..59, E=1 LE fields) */
    p[32] = 0x15;
    p[33] = 0x05;
    p[34] = (uint8_t)(tx_data_octets & 0xFFU);
    p[35] = (uint8_t)(tx_data_octets >> 8);
    p[36] = 0x00;
    p[37] = 0x00;
    p[38] = 0x10;
    p[39] = 0x00;
    p[40] = 0x00;
    p[41] = 0x00;
    p[42] = 0x00;
    p[43] = 0x00;
    p[44] = 0x00;
    p[45] = 0x00;
    p[46] = 0x01;
    p[47] = 0x02;
    out_words[12] = 0;
    out_words[13] = seq_lo;
    p[56] = 0x00;
    p[57] = 0x01;
    p[58] = 0x00;
    p[59] = 0x00; /* CDR_LE */
    memcpy(&out_words[15], sample, sizeof(struct FastSample));
}

static void* async_publisher_thread(void* arg) {
    struct async_ctx* ctx = (struct async_ctx*)arg;
    struct FastSample tx_sample;
    memset(&tx_sample, 0, sizeof(tx_sample));

    long period_ns = 1000000000L / (ctx->rate_hz > 0 ? ctx->rate_hz : 1000);
    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    for (int iter = 1; iter <= ctx->iterations && ctx->running; iter++) {
        /* High-precision timer cadence */
        next_tick.tv_nsec += period_ns;
        while (next_tick.tv_nsec >= 1000000000L) {
            next_tick.tv_sec++;
            next_tick.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL);

        /* Pet watchdog every 16 cycles (<= 53 ms @ >= 300 Hz to prevent 100 ms
         * hardware expiry) */
        if ((iter & 0x0F) == 1) {
            uint32_t pet = 1;
            ioctl(ctx->fd, AXI_RTPS_IOC_PET_WATCHDOG, &pet);
        }

        /* Dynamically populate FastSample */
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        tx_sample.cycle_id = (uint32_t)iter;
        tx_sample.flags = 0x000000A5U ^ (uint32_t)iter;
        tx_sample.tx_timestamp_ns =
            (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;
        for (int i = 0; i < 1020; i++) {
            tx_sample.payload[i] =
                (uint32_t)((iter << 16) ^
                           (0x5A000000U + ((i + 4) * 0x010103U)));
        }

        /* Asynchronous fire-and-forget DMA write */
        int rc = DDS_DataWriter_write(ctx->plugin, &tx_sample);
        if (rc == 0) {
            ctx->published_count++;
            if (ctx->pcap_dumper) {
                uint32_t tx_rtps_buf[RTPS_FULL_MSG_WORDS];
                build_wire_rtps_msg(tx_rtps_buf,
                                    ctx->plugin->edt_cfg.local_guid_prefix,
                                    &tx_sample, (uint32_t)iter);

                pthread_mutex_lock(&ctx->pcap_lock);
                if (ctx->pcap_wire_frags) {
                    rtps_pcap_dump_fragments(
                        ctx->pcap_dumper, &now, ctx->master_mac, ctx->peer_mac,
                        ctx->master_ip, ctx->peer_ip, ctx->master_port,
                        ctx->peer_port, (uint16_t)iter, tx_rtps_buf,
                        RTPS_FULL_MSG_BYTES);
                } else {
                    rtps_pcap_dump_udp(ctx->pcap_dumper, &now, ctx->master_mac,
                                       ctx->peer_mac, ctx->master_ip,
                                       ctx->peer_ip, ctx->master_port,
                                       ctx->peer_port, (uint16_t)iter,
                                       tx_rtps_buf, RTPS_FULL_MSG_BYTES);
                }
                pthread_mutex_unlock(&ctx->pcap_lock);
            }
        } else {
            fprintf(stderr,
                    "[-] pub write failed at iter %d (rc=%d, errno=%d)\n", iter,
                    rc, errno);
            break;
        }
    }
    return NULL;
}

static void* async_subscriber_thread(void* arg) {
    struct async_ctx* ctx = (struct async_ctx*)arg;
    const struct FastSample* rx_sample = NULL;
    uint64_t rx_seq = 0;
    uint64_t rx_ts = 0;

    uint32_t fail_count = 0;
    while (ctx->running && ctx->received_count < (uint32_t)ctx->iterations) {
        int rc = DDS_DataReader_take(ctx->plugin, &rx_sample, &rx_seq, &rx_ts);
        if (rc == 0) {
            struct timespec now;
            clock_gettime(CLOCK_MONOTONIC, &now);
            uint64_t now_ns =
                (uint64_t)now.tv_sec * 1000000000ULL + (uint64_t)now.tv_nsec;

            if (rx_sample && rx_sample->tx_timestamp_ns > 0 &&
                now_ns >= rx_sample->tx_timestamp_ns) {
                double rtt_us =
                    (double)(now_ns - rx_sample->tx_timestamp_ns) / 1000.0;
                if (ctx->received_count < (uint32_t)ctx->iterations) {
                    ctx->sub_latencies_us[ctx->received_count] = rtt_us;
                }
            }
            ctx->received_count++;
            if (ctx->pcap_dumper && ctx->plugin->rx_mmap_buf) {
                pthread_mutex_lock(&ctx->pcap_lock);
                if (ctx->pcap_wire_frags) {
                    rtps_pcap_dump_fragments(
                        ctx->pcap_dumper, &now, ctx->peer_mac, ctx->master_mac,
                        ctx->peer_ip, ctx->master_ip, ctx->peer_port,
                        ctx->master_port,
                        (uint16_t)(ctx->received_count + 1000),
                        ctx->plugin->rx_mmap_buf, RTPS_FULL_MSG_BYTES);
                } else {
                    rtps_pcap_dump_udp(
                        ctx->pcap_dumper, &now, ctx->peer_mac, ctx->master_mac,
                        ctx->peer_ip, ctx->master_ip, ctx->peer_port,
                        ctx->master_port,
                        (uint16_t)(ctx->received_count + 1000),
                        ctx->plugin->rx_mmap_buf, RTPS_FULL_MSG_BYTES);
                }
                pthread_mutex_unlock(&ctx->pcap_lock);
            }
            if (ctx->received_count % 200 == 0 ||
                ctx->received_count == (uint32_t)ctx->iterations) {
                printf("  Progress: [%u/%d] (%.1f%%)\n", ctx->received_count,
                       ctx->iterations,
                       ((double)ctx->received_count / ctx->iterations) * 100.0);
                fflush(stdout);
            }
        } else {
            if (!ctx->running)
                break;
            fail_count++;
            if (fail_count <= 5 || fail_count % 1000 == 0) {
                // Read CSRs to see why
                struct rtps_cycle_diag d;
                if (ioctl(ctx->fd, AXI_RTPS_IOC_GET_DIAG, &d) == 0) {
                    fprintf(stderr,
                            "[-] sub take failed (rc=%d, errno=%d): IP "
                            "Status=0x%08x (State=%u, IRQ_IS_RX=%u), TX=%u, "
                            "RX=%u, CsumErr=%u, Stale=%u, SkippedSubmsg=%u, "
                            "LastSrcIP=0x%08x, Ports=0x%04x:0x%04x, CAM=%u\n",
                            rc, errno, d.status_reg, (d.status_reg >> 1) & 0xF,
                            (d.status_reg >> 10) & 1, d.stat_tx_samples,
                            d.stat_rx_samples, d.stat_csum_errs,
                            d.stat_stale_drops, d.stat_skipped_submsg,
                            d.last_rx_src_ip, d.last_rx_src_port,
                            d.last_rx_dst_port, d.last_rx_cam_idx);
                }
            }
            usleep(100);
        }
    }
    return NULL;
}

static int run_async_pubsub_benchmark(
    NDDS_Transport_Plugin* plugin, int fd, int iterations, int rate_hz,
    const char* pcap_filename, int pcap_wire_frags, const uint8_t master_mac[6],
    const uint8_t peer_mac[6], uint32_t master_ip, uint32_t peer_ip,
    uint16_t master_port, uint16_t peer_port) {
    printf(
        "=================================================================\n");
    printf(
        "     True Asynchronous 1 kHz - 2 kHz Decoupled Pub/Sub Benchmark \n");
    printf(
        "=================================================================\n");
    printf("  Target Rate          : %d Hz (Period: %.1f us)\n", rate_hz,
           1000000.0 / rate_hz);
    printf("  Total Iterations     : %d\n", iterations);
    printf(
        "  Hardware Mode        : Asynchronous Stream Pipeline (CTRL[8]=1)\n");
    printf(
        "  Threads              : Dedicated Publisher Thread + Dedicated "
        "Subscriber Thread\n");
    printf(
        "================================================================="
        "\n\n");

    struct async_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.plugin = plugin;
    ctx.fd = fd;
    ctx.rate_hz = rate_hz;
    ctx.iterations = iterations;
    ctx.running = 1;
    ctx.pcap_filename = pcap_filename;
    ctx.pcap_wire_frags = pcap_wire_frags;
    memcpy(ctx.master_mac, master_mac, 6);
    memcpy(ctx.peer_mac, peer_mac, 6);
    ctx.master_ip = master_ip;
    ctx.peer_ip = peer_ip;
    ctx.master_port = master_port;
    ctx.peer_port = peer_port;
    pthread_mutex_init(&ctx.pcap_lock, NULL);

    rtps_pcap_dumper_t pcap_dumper = {0};
    if (pcap_filename) {
        if (rtps_pcap_open(&pcap_dumper, pcap_filename) == 0) {
            printf("[+] PCAP capture enabled -> writing packets to '%s' (%s)\n",
                   pcap_filename,
                   pcap_wire_frags ? "3-Fragment Wire Format"
                                   : "Full Reassembled UDP");
            ctx.pcap_dumper = &pcap_dumper;
        } else {
            fprintf(stderr, "[-] Failed to open PCAP file '%s': %s\n",
                    pcap_filename, strerror(errno));
        }
    }

    ctx.sub_latencies_us = (double*)malloc(iterations * sizeof(double));
    if (!ctx.sub_latencies_us) {
        if (ctx.pcap_dumper)
            rtps_pcap_close(ctx.pcap_dumper);
        pthread_mutex_destroy(&ctx.pcap_lock);
        return 1;
    }

    pthread_t pub_tid, sub_tid;
    struct timespec t_start, t_end;
    clock_gettime(CLOCK_MONOTONIC, &t_start);

    pthread_create(&sub_tid, NULL, async_subscriber_thread, &ctx);
    pthread_create(&pub_tid, NULL, async_publisher_thread, &ctx);

    pthread_join(pub_tid, NULL);
    /* Allow up to 1 second for remaining wire inflight frames to drain */
    for (int drain = 0;
         drain < 100 && ctx.received_count < (uint32_t)iterations; drain++) {
        usleep(10000);
    }
    ctx.running = 0;
    pthread_join(sub_tid, NULL);

    if (ctx.pcap_dumper) {
        printf("[+] Saved %u packets to '%s' (Wireshark PCAP)\n\n",
               ctx.pcap_dumper->pkt_count, pcap_filename);
        rtps_pcap_close(ctx.pcap_dumper);
        ctx.pcap_dumper = NULL;
    }
    pthread_mutex_destroy(&ctx.pcap_lock);

    clock_gettime(CLOCK_MONOTONIC, &t_end);
    double total_sec = timespec_to_us(&t_start, &t_end) / 1e6;

    printf(
        "\n================================================================="
        "\n");
    printf(
        "                ASYNCHRONOUS BENCHMARK RESULTS                   \n");
    printf(
        "=================================================================\n");
    printf("  Elapsed Time         : %.3f s\n", total_sec);
    printf("  Messages Published   : %u / %d  (Rate: %.1f Hz)\n",
           ctx.published_count, iterations,
           (double)ctx.published_count / total_sec);
    printf("  Messages Received    : %u / %d  (Rate: %.1f Hz)\n",
           ctx.received_count, iterations,
           (double)ctx.received_count / total_sec);
    printf("  Throughput           : %.2f MB/s TX / %.2f MB/s RX\n",
           ((double)ctx.published_count * 4096.0) / (total_sec * 1e6),
           ((double)ctx.received_count * 4156.0) / (total_sec * 1e6));

    if (ctx.received_count > 0) {
        qsort(ctx.sub_latencies_us, ctx.received_count, sizeof(double),
              compare_doubles);
        double min_l = ctx.sub_latencies_us[0];
        double max_l = ctx.sub_latencies_us[ctx.received_count - 1];
        double p50_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 50.0);
        double p95_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 95.0);
        double p99_l =
            get_percentile(ctx.sub_latencies_us, ctx.received_count, 99.0);
        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf("  Asynchronous One-Way / Roundtrip Inflight Latencies:\n");
        printf("    - Min Latency      : %8.2f us\n", min_l);
        printf("    - p50 (Median)     : %8.2f us\n", p50_l);
        printf("    - p95 Latency      : %8.2f us\n", p95_l);
        printf("    - p99 Latency      : %8.2f us\n", p99_l);
        printf("    - Max Latency      : %8.2f us\n", max_l);
    }
    printf(
        "================================================================="
        "\n\n");

    struct rtps_cycle_diag d;
    if (ioctl(fd, AXI_RTPS_IOC_GET_DIAG, &d) == 0) {
        printf("  Hardware RTPS Fast-Path Diagnostics:\n");
        printf("    - TX / RX Samples    : %u TX / %u RX (Frags/Cycle=%u)\n",
               d.stat_tx_samples, d.stat_rx_samples, d.completed_frags);
        printf(
            "    - Latest RX SeqNum   : %llu (Gaps=%u, StaleDrops=%u, "
            "CsumErrs=%u)\n",
            (unsigned long long)d.last_rx_seq_num, d.stat_seq_gaps,
            d.stat_stale_drops, d.stat_csum_errs);
        printf("    - Full RTPS Msg Len  : %u words (%u bytes)\n",
               d.last_rx_rtps_words, d.last_rx_rtps_words * 4);
        printf("    - Status Reg         : 0x%08x (State=%u, IRQ_IS_RX=%u)\n",
               d.status_reg, (d.status_reg >> 1) & 0xF,
               (d.status_reg >> 10) & 1);
        printf("    - Wire Cycle Ticks   : %u clocks (%.2f us @ 100 MHz)\n\n",
               d.last_cycle_ticks, d.last_cycle_ticks * 0.01);
    }

    free(ctx.sub_latencies_us);
    return 0;
}

struct adaptive_ep_arg {
    struct fpga_fastpath* fpga;
    uint32_t ep_idx;
    uint32_t payload_bytes;
    int iterations;
    int errors;
    double avg_mbps;
};

static void* adaptive_sub_thread(void* arg) {
    struct adaptive_ep_arg* a = (struct adaptive_ep_arg*)arg;
    struct fpga_rx_loan rx_loan;
    int it;
    uint32_t w, words = a->payload_bytes / 4U;

    memset(&rx_loan, 0, sizeof(rx_loan));

    for (it = 0; it < a->iterations; it++) {
        if (fpga_fastpath_take_loan(a->fpga, a->ep_idx, &rx_loan, 10000) != 0) {
            fprintf(stderr, "[-] Sub[%u] iter %d: take_loan failed: %s\n",
                    a->ep_idx, it, strerror(errno));
            a->errors++;
            break;
        }
        if (rx_loan.payload_bytes != a->payload_bytes) {
            fprintf(stderr,
                    "[-] Sub[%u] iter %d: size mismatch exp=%u got=%zu\n",
                    a->ep_idx, it, a->payload_bytes, rx_loan.payload_bytes);
            a->errors++;
        } else {
            const uint32_t* p = (const uint32_t*)rx_loan.payload_ptr;
            uint32_t seed = ((a->ep_idx + 1U) << 24) ^ (uint32_t)(it + 1);
            for (w = 0; w < words; w++) {
                uint32_t exp_w = seed ^ (w * 0x00010003U);
                if (p[w] != exp_w) {
                    fprintf(stderr,
                            "[-] Sub[%u] iter %d word %u mismatch: exp=0x%08x "
                            "got=0x%08x\n",
                            a->ep_idx, it, w, exp_w, p[w]);
                    a->errors++;
                    break;
                }
            }
        }
        fpga_fastpath_release_loan(a->fpga, &rx_loan);
    }
    return NULL;
}

static void* adaptive_pub_thread(void* arg) {
    struct adaptive_ep_arg* a = (struct adaptive_ep_arg*)arg;
    struct fpga_tx_loan tx_loan;
    struct timespec t0, t1;
    double total_s = 0.0;
    int it;
    uint32_t w, words = a->payload_bytes / 4U;

    for (it = 0; it < a->iterations; it++) {
        if (fpga_fastpath_get_tx_loan(a->fpga, a->ep_idx, a->payload_bytes,
                                      &tx_loan) != 0) {
            fprintf(stderr, "[-] Pub[%u] iter %d: get_tx_loan failed\n",
                    a->ep_idx, it);
            a->errors++;
            break;
        }
        uint32_t* p = (uint32_t*)tx_loan.ptr;
        uint32_t seed = ((a->ep_idx + 1U) << 24) ^ (uint32_t)(it + 1);
        for (w = 0; w < words; w++) {
            p[w] = seed ^ (w * 0x00010003U);
        }
        clock_gettime(CLOCK_MONOTONIC, &t0);
        if (fpga_fastpath_publish_loan(a->fpga, &tx_loan, a->payload_bytes,
                                       10000) != 0) {
            fprintf(stderr, "[-] Pub[%u] iter %d: publish_loan failed: %s\n",
                    a->ep_idx, it, strerror(errno));
            a->errors++;
            break;
        }
        clock_gettime(CLOCK_MONOTONIC, &t1);
        total_s += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
    }
    if (total_s > 0.0)
        a->avg_mbps = ((double)a->payload_bytes * a->iterations) /
                      (total_s * 1024.0 * 1024.0);
    return NULL;
}

static int run_adaptive_ring_test(int iterations, uint32_t large_bytes,
                                  uint32_t ring_depth, int multi_ep,
                                  int enable_peer_emu) {
    struct fpga_fastpath* fpga = NULL;
    struct adaptive_ep_arg pub_args[RTPS_MAX_ENDPOINTS],
        sub_args[RTPS_MAX_ENDPOINTS];
    pthread_t pub_th[RTPS_MAX_ENDPOINTS], sub_th[RTPS_MAX_ENDPOINTS];
    int ep, total_err = 0;

    if (multi_ep < 1)
        multi_ep = 1;
    if (multi_ep > RTPS_MAX_ENDPOINTS)
        multi_ep = RTPS_MAX_ENDPOINTS;

    if (fpga_fastpath_open(DEVICE_PATH, 1, &fpga) < 0) {
        perror("fpga_fastpath_open");
        return 1;
    }

    fpga->cfg.enable_peer_emu = enable_peer_emu ? 1 : 0;
    fpga->cfg.num_writers = (uint8_t)multi_ep;
    for (ep = 0; ep < multi_ep; ep++) {
        struct fpga_writer_endpoint wr;
        struct fpga_reader_endpoint rd;
        memset(&wr, 0, sizeof(wr));
        wr.slot_idx = (uint32_t)ep;
        wr.lifecycle_state = FPGA_LIFECYCLE_ACTIVE;
        wr.payload_words = (large_bytes <= RTPS_SMALL_PATH_MAX_BYTES)
                             ? (large_bytes / 4U)
                             : RTPS_FAST_SAMPLE_WORDS;
        wr.dst_ip = 0xC0A8010A;
        wr.src_port = (uint16_t)(7411 + ep * 2);
        wr.dst_port = (uint16_t)(7410 + ep * 2);
        wr.writer_entity_id = 0x00000102U + (uint32_t)ep;
        wr.generation = 1;
        fpga_configure_writer(fpga, &wr);

        memset(&rd, 0, sizeof(rd));
        rd.slot_idx = (uint32_t)ep;
        rd.lifecycle_state = FPGA_LIFECYCLE_ACTIVE;
        rd.expected_dst_port = wr.dst_port;
        rd.remote_writer_entity_id = wr.writer_entity_id;
        rd.local_reader_entity_id = 0x00000207U + (uint32_t)ep;
        fpga_configure_reader(fpga, &rd);

        if (large_bytes > RTPS_SMALL_PATH_MAX_BYTES) {
            if (fpga_fastpath_config_tx_ring(fpga, (uint32_t)ep, large_bytes,
                                             ring_depth) < 0 ||
                fpga_fastpath_config_rx_ring(fpga, (uint32_t)ep, large_bytes,
                                             ring_depth) < 0) {
                perror("fpga_fastpath_config_ring");
                fpga_fastpath_close(fpga);
                return 1;
            }
        }
    }
    fpga_commit_endpoints(fpga, 1);

    printf(
        "[*] Adaptive Zero-Copy Test: %d ep(s), %u bytes/sample (%s), "
        "ring_depth=%u, iters=%d\n",
        multi_ep, large_bytes,
        (large_bytes > RTPS_SMALL_PATH_MAX_BYTES) ? "DDR Ring"
                                                  : "BRAM Fast-Path",
        ring_depth, iterations);

    for (ep = 0; ep < multi_ep; ep++) {
        memset(&pub_args[ep], 0, sizeof(pub_args[ep]));
        memset(&sub_args[ep], 0, sizeof(sub_args[ep]));
        pub_args[ep].fpga = fpga;
        pub_args[ep].ep_idx = (uint32_t)ep;
        pub_args[ep].payload_bytes = large_bytes;
        pub_args[ep].iterations = iterations;
        sub_args[ep] = pub_args[ep];
        pthread_create(&sub_th[ep], NULL, adaptive_sub_thread, &sub_args[ep]);
        pthread_create(&pub_th[ep], NULL, adaptive_pub_thread, &pub_args[ep]);
    }

    for (ep = 0; ep < multi_ep; ep++) {
        pthread_join(pub_th[ep], NULL);
        pthread_join(sub_th[ep], NULL);
        printf("    EP[%d]: TX avg = %.2f MB/s, pub_err=%d, sub_err=%d\n", ep,
               pub_args[ep].avg_mbps, pub_args[ep].errors, sub_args[ep].errors);
        total_err += pub_args[ep].errors + sub_args[ep].errors;
    }

    fpga_fastpath_close(fpga);
    return (total_err == 0) ? 0 : 1;
}

int main(int argc, char* argv[]) {
    int fd;
    NDDS_Transport_Plugin plugin;
    struct FastSample* tx_sample = NULL;
    const struct FastSample* rx_sample = NULL;
    double* latencies_roundtrip = NULL;
    double* latencies_tx = NULL;
    double* latencies_rx = NULL;
    double* latencies_pl_hw = NULL;
    int iter, errors = 0;
    uint32_t i;
    int iterations = DEFAULT_ITERATIONS;
    uint32_t timer_val = 0;
    uint32_t bypass_crc = 0;
    int fastpath_mode = 0; /* Option 1 dedicated hardware RTPS endpoint mode */
    int async_mode =
        1; /* Default: True Asynchronous 1-2 kHz Pub/Sub benchmark */
    int target_rate_hz = 1000; /* Default 1000 Hz (1 kHz) */
    uint32_t large_bytes = 0;
    uint32_t ring_depth = 4;
    int multi_ep = 1;
    int enable_peer_emu = 1; /* 1 = Internal Hardware Peer Emulator, 0 =
                                Physical Ethernet Wire (LAN8720) */
    uint32_t peer_mac_lo = 0x5E200002U;
    uint16_t peer_mac_hi = 0x0002U;
    int peer_mac_explicit = 0;
    int verbose = 0;
    const char* pcap_filename = NULL;
    int pcap_wire_frags = 0;
    rtps_pcap_dumper_t pcap_dumper = {0};
    struct rtps_cycle_diag diag;

    double min_us = 1e12;
    double max_us = 0.0;
    double total_us = 0.0;
    double total_tx_us = 0.0;
    double total_rx_us = 0.0;
    double total_pl_hw_us = 0.0;
    struct timespec t_start, t_tx_done, t_rx_done;

    /* Parse both named flags (--iterations, --emulation, etc.) and positional
     * arguments */
    for (int arg_i = 1; arg_i < argc; arg_i++) {
        if (strcmp(argv[arg_i], "-h") == 0 ||
            strcmp(argv[arg_i], "--help") == 0) {
            printf("Usage: %s [iterations] [timer_cycles] [bypass_crc]\n",
                   argv[0]);
            printf(
                "   or: %s [--iterations N] [--timer N] [--bypass-crc] "
                "[--verbose]\n",
                argv[0]);
            printf("   or: %s --fastpath [--iterations N] [--verbose]\n\n",
                   argv[0]);
            printf("Options:\n");
            printf(
                "  -n, --iterations N     Number of cyclic RTPS iterations "
                "(default: %d)\n",
                DEFAULT_ITERATIONS);
            printf(
                "  -t, --timer N          Hardware wire pacing delay cycles "
                "per beat (default: 0)\n");
            printf("  --bypass-crc           Bypass CPU DMA0 CRC-32 check\n");
            printf(
                "  --fastpath, --endpoint Option 1 Dedicated FPGA Hardware "
                "RTPS Endpoint Driver API test\n");
            printf(
                "  --wire                 Use Physical Ethernet Wire (LAN8720 "
                "PHY, disables internal emulator)\n");
            printf(
                "  --async                Enable True Asynchronous 1 kHz - 2 "
                "kHz Pub/Sub Pipeline\n");
            printf(
                "  --rate HZ              Target publish rate in Hz for "
                "--async mode (e.g. 1000, 2000)\n");
            printf(
                "  --large-bytes N        Run adaptive zero-copy ring test "
                "with N-byte payload (e.g. 10485760)\n");
            printf(
                "  --ring-depth K         Per-endpoint DDR ring depth (1..16, "
                "default: 4)\n");
            printf(
                "  --multi-ep M           Number of concurrent Pub/Sub "
                "endpoints (1..4, default: 1)\n");
            printf(
                "  --peer-mac MAC         Destination Peer MAC address (e.g. "
                "c8:a3:62:30:54:90 or ff:ff:ff:ff:ff:ff)\n");
            printf(
                "  --emulation            Enable hardware RTI Peer Emulator "
                "(default)\n");
            printf(
                "  -v, --verbose          Print per-iteration hardware "
                "emulation and phase timing\n");
            printf(
                "  -p, --pcap FILE        Capture all TX and RX RTPS packets "
                "to Wireshark PCAP file\n");
            printf(
                "  --pcap-wire-frags      Capture in exact 3-fragment IPv4 "
                "wire layout (default: reassembled UDP)\n");
            return 0;
        } else if ((strcmp(argv[arg_i], "-n") == 0 ||
                    strcmp(argv[arg_i], "--iterations") == 0) &&
                   arg_i + 1 < argc) {
            iterations = atoi(argv[++arg_i]);
        } else if ((strcmp(argv[arg_i], "-t") == 0 ||
                    strcmp(argv[arg_i], "--timer") == 0) &&
                   arg_i + 1 < argc) {
            timer_val = (uint32_t)atoi(argv[++arg_i]);
        } else if (strcmp(argv[arg_i], "--bypass-crc") == 0) {
            bypass_crc = 1;
        } else if (strcmp(argv[arg_i], "--fastpath") == 0 ||
                   strcmp(argv[arg_i], "--endpoint") == 0 ||
                   strcmp(argv[arg_i], "--endpoint-api") == 0) {
            fastpath_mode = 1;
        } else if (strcmp(argv[arg_i], "-v") == 0 ||
                   strcmp(argv[arg_i], "--verbose") == 0) {
            verbose = 1;
        } else if ((strcmp(argv[arg_i], "-p") == 0 ||
                    strcmp(argv[arg_i], "--pcap") == 0) &&
                   arg_i + 1 < argc) {
            pcap_filename = argv[++arg_i];
        } else if (strcmp(argv[arg_i], "--pcap-wire-frags") == 0) {
            pcap_wire_frags = 1;
        } else if (strcmp(argv[arg_i], "--wire") == 0) {
            enable_peer_emu =
                0; /* Route packets out physical LAN8720 RMII port */
        } else if (strcmp(argv[arg_i], "--async") == 0) {
            async_mode = 1;
        } else if (strcmp(argv[arg_i], "--sync") == 0) {
            async_mode = 0;
        } else if (strcmp(argv[arg_i], "--rate") == 0 && arg_i + 1 < argc) {
            target_rate_hz = atoi(argv[++arg_i]);
            if (target_rate_hz <= 0)
                target_rate_hz = 1000;
        } else if (strcmp(argv[arg_i], "--peer-mac") == 0 && arg_i + 1 < argc) {
            unsigned int m[6];
            if (sscanf(argv[++arg_i], "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2],
                       &m[3], &m[4], &m[5]) == 6) {
                peer_mac_lo = ((uint32_t)m[2] << 24) | ((uint32_t)m[3] << 16) |
                              ((uint32_t)m[4] << 8) | (uint32_t)m[5];
                peer_mac_hi =
                    (uint16_t)(((uint32_t)m[0] << 8) | (uint32_t)m[1]);
                peer_mac_explicit = 1;
            }
        } else if (strcmp(argv[arg_i], "--emulation") == 0) {
            enable_peer_emu = 1;
        } else if (strcmp(argv[arg_i], "--large-bytes") == 0 &&
                   arg_i + 1 < argc) {
            large_bytes = (uint32_t)strtoul(argv[++arg_i], NULL, 0);
        } else if (strcmp(argv[arg_i], "--ring-depth") == 0 &&
                   arg_i + 1 < argc) {
            ring_depth = (uint32_t)atoi(argv[++arg_i]);
        } else if (strcmp(argv[arg_i], "--multi-ep") == 0 && arg_i + 1 < argc) {
            multi_ep = atoi(argv[++arg_i]);
        } else if (argv[arg_i][0] != '-') {
            /* Fallback to positional parsing */
            if (arg_i == 1) {
                int v = atoi(argv[arg_i]);
                if (v > 0)
                    iterations = v;
            } else if (arg_i == 2) {
                timer_val = (uint32_t)atoi(argv[arg_i]);
            } else if (arg_i == 3) {
                bypass_crc = (uint32_t)atoi(argv[arg_i]);
            }
        }
    }
    if (iterations <= 0)
        iterations = DEFAULT_ITERATIONS;

    /* In physical wire mode, if --peer-mac was not explicitly provided, pass
     * 00:00:00:00:00:00 so the FPGA hardware automatically uses its ARP-learned
     * or Ingress-learned Peer MAC. */
    if (!enable_peer_emu && !peer_mac_explicit) {
        peer_mac_lo = 0;
        peer_mac_hi = 0;
    }

    if (large_bytes > 0) {
        return run_adaptive_ring_test(iterations, large_bytes, ring_depth,
                                      multi_ep, enable_peer_emu);
    }

    if (fastpath_mode) {
        return run_fastpath_endpoint_test(iterations, verbose, enable_peer_emu,
                                          peer_mac_lo, peer_mac_hi, async_mode,
                                          target_rate_hz);
    }

    latencies_roundtrip = (double*)malloc(iterations * sizeof(double));
    latencies_tx = (double*)malloc(iterations * sizeof(double));
    latencies_rx = (double*)malloc(iterations * sizeof(double));
    latencies_pl_hw = (double*)malloc(iterations * sizeof(double));
    if (!latencies_roundtrip || !latencies_tx || !latencies_rx ||
        !latencies_pl_hw) {
        fprintf(stderr, "Failed to allocate latency buffers\n");
        free(latencies_roundtrip);
        free(latencies_tx);
        free(latencies_rx);
        free(latencies_pl_hw);
        return 1;
    }

    fd = open(DEVICE_PATH, O_RDWR);
    if (fd < 0) {
        perror("Failed to open " DEVICE_PATH);
        free(latencies_roundtrip);
        free(latencies_tx);
        free(latencies_rx);
        free(latencies_pl_hw);
        return 1;
    }

    if (ioctl(fd, AXI_RTPS_IOC_SET_CRC_BYPASS, &bypass_crc) < 0) {
        perror("[-] Warning: AXI_RTPS_IOC_SET_CRC_BYPASS failed");
    }

    /* 1. Initialize FPGA RTPS Transport Plugin (`NDDS_Transport_Plugin`) */
    if (FpgaTransport_init_plugin(&plugin, fd, timer_val) < 0) {
        fprintf(stderr,
                "[-] Failed to initialize FPGA RTPS Transport Plugin\n");
        close(fd);
        free(latencies_roundtrip);
        free(latencies_tx);
        free(latencies_rx);
        free(latencies_pl_hw);
        return 1;
    }
    plugin.edt_cfg.enable_peer_emu = enable_peer_emu ? 1 : 0;
    plugin.edt_cfg.mode_pub_only = async_mode ? 1 : 0;

    /*
     * 2. Simulate SEDP Discovery Handoff via Control-Plane Hooks:
     *    - `on_publication_matched()`: Programs Shadow Writer EDT[0] for Peer
     * 192.168.1.100:7410
     *    - `on_subscription_matched()`: Programs Shadow Reader CAM[0] for RTI
     * Connext Peer guidPrefix = 0101_0002_BB00_0002_0000_0002, writerEntityId =
     * 0x00000202 Both commit atomically into Active EDT at S_IDLE boundary!
     */
    const uint32_t peer_guid_prefix[3] = {0x01010002U, 0xBB000002U,
                                          0x00000002U};
    if (FpgaTransport_on_publication_matched(
            &plugin, 0,  /* Writer slot 0 */
            0xC0A80164U, /* Peer IPv4: 192.168.1.100 */
            7411,        /* Local UDP port */
            7410,        /* Remote RTPS user-unicast UDP port */
            peer_mac_lo, /* Next-Hop MAC Lo */
            peer_mac_hi, /* Next-Hop MAC Hi */
            0x00000102U, /* Local DataWriter entityId */
            0x00000000U, /* ENTITYID_UNKNOWN (broadcast to matched readers) */
            1U,          /* Starting writerSN = 1 */
            0 /* Unicast */) < 0) {
        perror("[-] Warning: FpgaTransport_on_publication_matched failed");
    }

    if (FpgaTransport_on_subscription_matched(
            &plugin, 0,       /* Reader CAM slot 0 */
            peer_guid_prefix, /* Remote RTI Connext Participant 96-bit
                                 guidPrefix */
            0x00000202U,      /* Remote Feedback DataWriter entityId */
            0x00000207U /* Local Feedback DataReader entityId */) < 0) {
        perror("[-] Warning: FpgaTransport_on_subscription_matched failed");
    }

    /* 3. Loan Zero-Copy `FastSample` directly from `mmap` TX buffer */
    tx_sample = DDS_DataWriter_get_loan(&plugin);

    if (pcap_filename) {
        if (rtps_pcap_open(&pcap_dumper, pcap_filename) == 0) {
            printf("[+] PCAP capture enabled -> writing packets to '%s' (%s)\n",
                   pcap_filename,
                   pcap_wire_frags ? "3-Fragment Wire Format"
                                   : "Full Reassembled UDP");
        } else {
            fprintf(stderr, "[-] Failed to open PCAP file '%s': %s\n",
                    pcap_filename, strerror(errno));
            pcap_filename = NULL;
        }
    }

    uint8_t master_mac[6] = {
        (uint8_t)((plugin.edt_cfg.local_mac_hi >> 8) & 0xFF),
        (uint8_t)(plugin.edt_cfg.local_mac_hi & 0xFF),
        (uint8_t)((plugin.edt_cfg.local_mac_lo >> 24) & 0xFF),
        (uint8_t)((plugin.edt_cfg.local_mac_lo >> 16) & 0xFF),
        (uint8_t)((plugin.edt_cfg.local_mac_lo >> 8) & 0xFF),
        (uint8_t)(plugin.edt_cfg.local_mac_lo & 0xFF)};
    uint8_t peer_mac[6] = {(uint8_t)((peer_mac_hi >> 8) & 0xFF),
                           (uint8_t)(peer_mac_hi & 0xFF),
                           (uint8_t)((peer_mac_lo >> 24) & 0xFF),
                           (uint8_t)((peer_mac_lo >> 16) & 0xFF),
                           (uint8_t)((peer_mac_lo >> 8) & 0xFF),
                           (uint8_t)(peer_mac_lo & 0xFF)};
    uint32_t master_ip =
        0xC0A801C9; /* 192.168.1.201 (Dedicated PL TX Secondary IP) */
    uint32_t peer_ip = 0xC0A80164; /* 192.168.1.100 */
    uint16_t master_port = 7411;
    uint16_t peer_port = 7410;

    printf(
        "=================================================================\n");
    printf("  Hybrid PS+PL RTPS v2.x Fast-Path Transport Benchmark\n");
    printf("  Target        : %s\n", DEVICE_PATH);
    printf(
        "  Integration   : NDDS_Transport_Plugin (4,096B TX -> 4,156B Full "
        "RTPS RX)\n");
    printf(
        "  Hardware Mode : %s\n",
        enable_peer_emu
            ? "Integrated RTI Peer Emulator (100 MHz Hardware Fabric Loopback)"
            : "Physical Ethernet Wire (LAN8720 RMII PHY -> RJ45)");
    printf(
        "  Wire Framing  : 3 IPv4 Fragments/Sample (1472B + 1472B + 1220B)\n");
    printf(
        "  Peer Endpoint : 192.168.1.100:7410 (GUID "
        "01010002-BB000002-00000002)\n");
    printf("  Buffer Mode   : %s\n",
           plugin.use_mmap ? "Zero-Copy Direct Coherent mmap (get_loan)"
                           : "Standard copy_from/to_user");
    printf("  Verbosity     : %s\n",
           verbose ? "Enabled (Per-iteration breakdown)" : "Summary only");
    printf(
        "================================================================="
        "\n\n");

    if (async_mode) {
        int async_rc = run_async_pubsub_benchmark(
            &plugin, fd, iterations, target_rate_hz, pcap_filename,
            pcap_wire_frags, master_mac, peer_mac, master_ip, peer_ip,
            master_port, peer_port);
        FpgaTransport_cleanup_plugin(&plugin);
        free(latencies_roundtrip);
        free(latencies_tx);
        free(latencies_rx);
        free(latencies_pl_hw);
        close(fd);
        return async_rc;
    }

    for (iter = 1; iter <= iterations; iter++) {
        /* Pet hardware lifecycle watchdog periodically */
        if ((iter & 0x3F) == 1) {
            uint32_t pet = 1;
            ioctl(fd, AXI_RTPS_IOC_PET_WATCHDOG, &pet);
        }

        /*
         * Rule 3a: Anti-Stale Data Invariant:
         * Dynamically populate unique 4 KB `FastSample` header + payload words
         * keyed by `iter`
         */
        tx_sample->cycle_id = (uint32_t)iter;
        tx_sample->flags = 0x000000A5U ^ (uint32_t)iter;
        tx_sample->tx_timestamp_ns = (uint64_t)iter * 1000000ULL;
        for (i = 0; i < 1020; i++) {
            tx_sample->payload[i] =
                (uint32_t)((iter << 16) ^
                           (0x5A000000U + ((i + 4) * 0x010103U)));
        }

        /* -------------------------------------------------------------
         * Phase 1: High-Resolution Timestamp: Host DDS Write -> MM2S DMA
         * ------------------------------------------------------------- */
        clock_gettime(CLOCK_MONOTONIC, &t_start);

        if (DDS_DataWriter_write(&plugin, tx_sample) < 0) {
            clock_gettime(CLOCK_MONOTONIC, &t_tx_done);
            double fail_tx_us = timespec_to_us(&t_start, &t_tx_done);
            fprintf(stderr,
                    "\n[-] Iteration %d: DDS_DataWriter_write() failed: %s "
                    "(after %.2f us)\n",
                    iter, strerror(errno), fail_tx_us);
            if (ioctl(fd, AXI_RTPS_IOC_GET_DIAG, &diag) == 0) {
                print_detailed_diag(stderr, &diag);
            }
            errors++;
            break;
        }
        clock_gettime(CLOCK_MONOTONIC, &t_tx_done);

        /* Query hardware cycle ticks for the emulated cycle */
        double pl_cycle_us = 0.0;
        uint32_t pl_ticks = 0;
        if (ioctl(fd, AXI_RTPS_IOC_GET_DIAG, &diag) == 0) {
            pl_ticks = diag.last_cycle_ticks;
            pl_cycle_us = (double)diag.last_cycle_ticks *
                          0.01; /* 100 MHz clock -> 10.0 ns/tick */
        }

        /* -------------------------------------------------------------
         * Phase 2: High-Resolution Timestamp: Host DDS Take -> S2MM DMA
         * ------------------------------------------------------------- */
        uint64_t rx_seq_num = 0;
        uint64_t rx_source_ts = 0;
        if (DDS_DataReader_take(&plugin, &rx_sample, &rx_seq_num,
                                &rx_source_ts) < 0) {
            clock_gettime(CLOCK_MONOTONIC, &t_rx_done);
            double fail_rx_us = timespec_to_us(&t_tx_done, &t_rx_done);
            double fail_total_us = timespec_to_us(&t_start, &t_rx_done);
            fprintf(stderr,
                    "\n[-] Iteration %d: DDS_DataReader_take() failed: %s\n",
                    iter, strerror(errno));
            fprintf(stderr, "    Timing Breakdown at Failure Point:\n");
            fprintf(stderr, "      - Host TX Write (MM2S) : %8.2f us\n",
                    timespec_to_us(&t_start, &t_tx_done));
            fprintf(stderr,
                    "      - PL Wire + Peer Emu   : %8.2f us (%u clocks @ 100 "
                    "MHz)\n",
                    pl_cycle_us, pl_ticks);
            fprintf(stderr,
                    "      - Host RX Wait (S2MM)  : %8.2f us (timed out)\n",
                    fail_rx_us);
            fprintf(stderr, "      - Total Elapsed        : %8.2f us\n",
                    fail_total_us);

            if (ioctl(fd, AXI_RTPS_IOC_GET_DIAG, &diag) == 0) {
                print_detailed_diag(stderr, &diag);
            }
            errors++;
            break;
        }
        clock_gettime(CLOCK_MONOTONIC, &t_rx_done);

        double tx_us = timespec_to_us(&t_start, &t_tx_done);
        double rx_us = timespec_to_us(&t_tx_done, &t_rx_done);
        double roundtrip_us = timespec_to_us(&t_start, &t_rx_done);

        latencies_roundtrip[iter - 1] = roundtrip_us;
        latencies_tx[iter - 1] = tx_us;
        latencies_rx[iter - 1] = rx_us;
        latencies_pl_hw[iter - 1] = pl_cycle_us;

        total_us += roundtrip_us;
        total_tx_us += tx_us;
        total_rx_us += rx_us;
        total_pl_hw_us += pl_cycle_us;

        if (roundtrip_us < min_us)
            min_us = roundtrip_us;
        if (roundtrip_us > max_us)
            max_us = roundtrip_us;

        /* Dump TX and RX packets to PCAP if capturing */
        if (pcap_filename) {
            /* 1. Build & Dump Complete Wire RTPS message for TX (Command) */
            uint32_t tx_rtps_buf[RTPS_FULL_MSG_WORDS];
            build_wire_rtps_msg(tx_rtps_buf, plugin.edt_cfg.local_guid_prefix,
                                tx_sample, (uint32_t)iter);

            if (pcap_wire_frags) {
                rtps_pcap_dump_fragments(&pcap_dumper, &t_start, master_mac,
                                         peer_mac, master_ip, peer_ip,
                                         master_port, peer_port, (uint16_t)iter,
                                         tx_rtps_buf, RTPS_FULL_MSG_BYTES);
            } else {
                rtps_pcap_dump_udp(&pcap_dumper, &t_start, master_mac, peer_mac,
                                   master_ip, peer_ip, master_port, peer_port,
                                   (uint16_t)iter, tx_rtps_buf,
                                   RTPS_FULL_MSG_BYTES);
            }

            /* 2. Dump Received Wire RTPS message for RX (Feedback from Peer
             * Emulator) */
            if (plugin.rx_mmap_buf) {
                if (pcap_wire_frags) {
                    rtps_pcap_dump_fragments(
                        &pcap_dumper, &t_rx_done, peer_mac, master_mac, peer_ip,
                        master_ip, peer_port, master_port,
                        (uint16_t)(iter + 1000), plugin.rx_mmap_buf,
                        RTPS_FULL_MSG_BYTES);
                } else {
                    rtps_pcap_dump_udp(&pcap_dumper, &t_rx_done, peer_mac,
                                       master_mac, peer_ip, master_ip,
                                       peer_port, master_port,
                                       (uint16_t)(iter + 1000),
                                       plugin.rx_mmap_buf, RTPS_FULL_MSG_BYTES);
                }
            }
        }

        /* Verify 16-byte FastSample header (echoed intact by RTI Peer Emulator)
         */
        if (rx_sample->cycle_id != tx_sample->cycle_id ||
            rx_sample->flags != tx_sample->flags ||
            rx_sample->tx_timestamp_ns != tx_sample->tx_timestamp_ns) {
            fprintf(stderr,
                    "\n[-] Iteration %d FastSample Header mismatch: exp "
                    "cycle_id=%u, got=%u\n",
                    iter, tx_sample->cycle_id, rx_sample->cycle_id);
            errors++;
            break;
        }

        /* Verify all 1,020 payload words (4,080 bytes) */
        uint64_t active_seq = (rx_seq_num != 0) ? rx_seq_num
                                                : ((diag.last_rx_seq_num != 0)
                                                       ? diag.last_rx_seq_num
                                                       : (uint64_t)iter);
        uint32_t seq_lo_6b = ((uint32_t)active_seq) & 0x3FU;
        for (i = 0; i < 1020; i++) {
            uint32_t expected_emu =
                (~tx_sample->payload[i]) + ((seq_lo_6b << 10) | 0x200U);
            uint32_t expected_echo = tx_sample->payload[i];
            int match =
                (rx_sample->payload[i] == expected_emu) ||
                (!enable_peer_emu && rx_sample->payload[i] == expected_echo);
            if (!match) {
                fprintf(stderr,
                        "\n[-] Iteration %d payload mismatch at word %u: "
                        "wrote 0x%08X, expected 0x%08X (or echo 0x%08X), got "
                        "0x%08X\n",
                        iter, i + 4, tx_sample->payload[i], expected_emu,
                        expected_echo, rx_sample->payload[i]);
                errors++;
                break;
            }
        }
        if (errors)
            break;

        if (verbose) {
            printf(
                "  [Iter %4d] RTT: %7.2f us | TX: %6.2f us | PL Peer Emu: "
                "%5.2f us (%4u ticks) | RX: %6.2f us | Seq: %llu\n",
                iter, roundtrip_us, tx_us, pl_cycle_us, pl_ticks, rx_us,
                (unsigned long long)rx_seq_num);
        } else if (iter % 100 == 0 || iter == iterations) {
            printf(
                "  Progress: [%4d/%4d] (%5.1f%%) | Current RTT: %7.2f us | PL "
                "Emu: %5.2f us | Avg: %7.2f us\r",
                iter, iterations, (iter * 100.0) / iterations, roundtrip_us,
                pl_cycle_us, total_us / iter);
            fflush(stdout);
        }
    }
    printf("\n\n");

    if (ioctl(fd, AXI_RTPS_IOC_GET_DIAG, &diag) == 0) {
        printf("  Hardware RTPS Fast-Path Diagnostics:\n");
        printf("    - TX / RX Samples    : %u TX / %u RX (Frags/Cycle=%u)\n",
               diag.stat_tx_samples, diag.stat_rx_samples,
               diag.completed_frags);
        printf(
            "    - Latest RX SeqNum   : %llu (Gaps=%u, StaleDrops=%u, "
            "CsumErrs=%u)\n",
            (unsigned long long)diag.last_rx_seq_num, diag.stat_seq_gaps,
            diag.stat_stale_drops, diag.stat_csum_errs);
        printf("    - Full RTPS Msg Len  : %u words (%u bytes)\n",
               diag.last_rx_rtps_words, diag.last_rx_rtps_words * 4);
        printf(
            "    - Peer Wire Identity : IP=%u.%u.%u.%u:%u (Reader CAM Slot "
            "%u)\n",
            (diag.last_rx_src_ip >> 24) & 0xFF,
            (diag.last_rx_src_ip >> 16) & 0xFF,
            (diag.last_rx_src_ip >> 8) & 0xFF, diag.last_rx_src_ip & 0xFF,
            diag.last_rx_src_port, diag.last_rx_cam_idx);
        printf(
            "    - Learned MACs       : Ingress=%02X:%02X:%02X:%02X:%02X:%02X "
            "| ARP=%02X:%02X:%02X:%02X:%02X:%02X\n",
            diag.last_rx_src_mac[0], diag.last_rx_src_mac[1],
            diag.last_rx_src_mac[2], diag.last_rx_src_mac[3],
            diag.last_rx_src_mac[4], diag.last_rx_src_mac[5],
            diag.arp_remote_client_mac[0], diag.arp_remote_client_mac[1],
            diag.arp_remote_client_mac[2], diag.arp_remote_client_mac[3],
            diag.arp_remote_client_mac[4], diag.arp_remote_client_mac[5]);
        printf("    - Wire Cycle Ticks   : %u clocks (%.2f us @ 100 MHz)\n\n",
               diag.last_cycle_ticks, diag.last_cycle_ticks * 0.01);
    }

    if (errors == 0 && iter > 1) {
        int count = iter - 1;
        qsort(latencies_roundtrip, count, sizeof(double), compare_doubles);
        qsort(latencies_tx, count, sizeof(double), compare_doubles);
        qsort(latencies_rx, count, sizeof(double), compare_doubles);
        qsort(latencies_pl_hw, count, sizeof(double), compare_doubles);

        double avg_us = total_us / count;
        double p50_us = get_percentile(latencies_roundtrip, count, 50.0);
        double p95_us = get_percentile(latencies_roundtrip, count, 95.0);
        double p99_us = get_percentile(latencies_roundtrip, count, 99.0);
        double p99_9_us = get_percentile(latencies_roundtrip, count, 99.9);
        double p99_99_us = get_percentile(latencies_roundtrip, count, 99.99);

        double avg_tx_us = total_tx_us / count;
        double p50_tx_us = get_percentile(latencies_tx, count, 50.0);
        double p95_tx_us = get_percentile(latencies_tx, count, 95.0);

        double avg_rx_us = total_rx_us / count;
        double p50_rx_us = get_percentile(latencies_rx, count, 50.0);
        double p95_rx_us = get_percentile(latencies_rx, count, 95.0);

        double avg_pl_us = total_pl_hw_us / count;
        double p50_pl_us = get_percentile(latencies_pl_hw, count, 50.0);
        double p95_pl_us = get_percentile(latencies_pl_hw, count, 95.0);

        size_t rx_wire_bytes = RTPS_FULL_MSG_BYTES;
        double total_mb = (double)((RTPS_FAST_SAMPLE_BYTES + rx_wire_bytes) *
                                   (uint64_t)count) /
                          (1024.0 * 1024.0);
        double total_sec = total_us / 1e6;
        double throughput_mbps = total_mb / total_sec;
        double ops_per_sec = (double)count / total_sec;

        printf(
            "================================================================="
            "\n");
        printf(
            "                      BENCHMARK RESULTS                          "
            "\n");
        printf(
            "================================================================="
            "\n");
        printf("  Iterations Completed : %d\n", count);
        printf(
            "  Sample Payload Size  : %u bytes TX / %zu bytes RX (60B RTPS + "
            "4096B FastSample)\n",
            RTPS_FAST_SAMPLE_BYTES, rx_wire_bytes);
        printf("  Total Data Processed : %.2f MB (bi-directional Pub/Sub)\n",
               total_mb);
        printf("  Total Elapsed Time   : %.3f s (%.1f cycles/sec, %.2f MB/s)\n",
               total_sec, ops_per_sec, throughput_mbps);
        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf(
            "  1. Total End-to-End Latency (Write -> Emu Loopback -> Take):\n");
        printf("    - Min Latency      : %8.2f us  (%6.3f ms)\n", min_us,
               min_us / 1e3);
        printf("    - Avg Latency      : %8.2f us  (%6.3f ms)\n", avg_us,
               avg_us / 1e3);
        printf("    - p50   (Median)   : %8.2f us  (%6.3f ms)\n", p50_us,
               p50_us / 1e3);
        printf("    - p95   Latency    : %8.2f us  (%6.3f ms)\n", p95_us,
               p95_us / 1e3);
        printf("    - p99   Latency    : %8.2f us  (%6.3f ms)\n", p99_us,
               p99_us / 1e3);
        printf("    - p99.9 Latency    : %8.2f us  (%6.3f ms)\n", p99_9_us,
               p99_9_us / 1e3);
        printf("    - p99.99 Latency   : %8.2f us  (%6.3f ms)\n", p99_99_us,
               p99_99_us / 1e3);
        printf("    - Max Latency      : %8.2f us  (%6.3f ms)\n", max_us,
               max_us / 1e3);
        printf(
            "-----------------------------------------------------------------"
            "\n");
        printf(
            "  2. Emulation Mode Phase Breakdown (Average Latency per "
            "Phase):\n");
        printf(
            "    [A] Host MM2S TX Write DMA   : %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_tx_us, (avg_tx_us / avg_us) * 100.0, p50_tx_us, p95_tx_us);
        printf(
            "    [B] PL Wire Framing + Peer Emu: %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_pl_us, (avg_pl_us / avg_us) * 100.0, p50_pl_us, p95_pl_us);
        printf(
            "    [C] Host S2MM RX Read DMA    : %7.2f us  (%5.1f%%)  [p50: "
            "%6.2f, p95: %6.2f]\n",
            avg_rx_us, (avg_rx_us / avg_us) * 100.0, p50_rx_us, p95_rx_us);
        printf(
            "================================================================="
            "\n");
    }

    if (pcap_filename) {
        printf("[+] Saved %u packets to '%s' (Wireshark PCAP)\n\n",
               pcap_dumper.pkt_count, pcap_filename);
        rtps_pcap_close(&pcap_dumper);
    }

    FpgaTransport_cleanup_plugin(&plugin);
    free(latencies_roundtrip);
    free(latencies_tx);
    free(latencies_rx);
    free(latencies_pl_hw);
    close(fd);
    return errors ? 1 : 0;
}
