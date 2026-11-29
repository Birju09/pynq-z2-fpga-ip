#include "axi_rtps.h"

#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/wait.h>

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Birju Vachhani");
MODULE_DESCRIPTION(
    "Hybrid PS+PL RTPS v2.x Cyclic Fast-Path & RTI Transport Plugin DMA Driver "
    "for PYNQ-Z2");
MODULE_VERSION("1.0");

struct rtps_ddr_ring {
    void* buf;
    dma_addr_t phys;
    size_t total_size;
    u32 slot_size;
    u32 depth;
    u32 cons_idx;
    bool active;
    struct file* owner_file;
};

struct axi_rtps_file_ctx {
    struct axi_rtps_dev* dev;
    u8 owned_tx_rings;
    u8 owned_rx_rings;
};

struct axi_rtps_dev {
    dev_t dev_num;
    struct cdev cdev;
    struct class* class;
    struct device* device;
    struct platform_device* pdev;

    void __iomem* regs;     /* AXI DMA0 registers (Sample Path) */
    void __iomem* ip_regs;  /* Custom RTPS Fast-Path IP CSRs & EDT */
    bool ip_regs_allocated; /* True if manual ioremap was used */

    /* Coherent DMA buffers (Rule 2b) */
    struct axi_dma_bd*
        tx_bd; /* Virtual address of MM2S Scatter-Gather buffer descriptor */
    dma_addr_t tx_bd_phys; /* Physical/DMA address of MM2S buffer descriptor */
    void* tx_buf; /* Virtual address of coherent MM2S TX payload buffer */
    dma_addr_t tx_buf_phys; /* Physical/DMA address of MM2S TX payload buffer */

    struct axi_dma_bd*
        rx_bd; /* Virtual address of S2MM Scatter-Gather buffer descriptor */
    dma_addr_t rx_bd_phys; /* Physical/DMA address of S2MM buffer descriptor */
    void* rx_buf; /* Virtual address of coherent S2MM RX payload buffer */
    dma_addr_t rx_buf_phys; /* Physical/DMA address of S2MM RX payload buffer */

    /* Zero-copy mmap user virtual addresses & runtime mode flags */
    unsigned long tx_user_addr; /* User-space VMA start for mmap'd TX buffer
                                   (bypasses copy_from_user) */
    unsigned long rx_user_addr; /* User-space VMA start for mmap'd RX buffer
                                   (bypasses copy_to_user) */
    u32 bypass_crc; /* 1 = skip software CRC-32 (write 0 to EXPECTED_CRC), 0 =
                       compute CRC-32 */
    u32 tx_ip_frag_mode; /* 1 = legacy IPv4 fragmentation, 0 = RTPS DATA_FRAG
                            (0x16) */
    u32 frag_size_bytes; /* Configured DATA_FRAG fragmentSize in bytes (default
                            1400) */

    /* Synchronization & Completion State */
    struct mutex tx_lock;     /* Serializes concurrent write() syscalls */
    struct mutex rx_lock;     /* Serializes concurrent read() syscalls */
    struct mutex dma_hw_lock; /* Protects Xilinx AXI DMA dual-channel reset
                                 against in-flight MM2S */
    wait_queue_head_t
        tx_waitq; /* Woken when MM2S DMA IOC/error IRQ completes */
    wait_queue_head_t
        rx_waitq; /* Woken when S2MM DMA IOC/error IRQ completes */
    wait_queue_head_t tx_ip_waitq; /* Woken when PL TX FSM finishes wire TX &
                                      raises tx_done_irq */
    wait_queue_head_t rx_packet_waitq; /* Woken when PL RX egress FSM has a
                                          sample ready (rx_done_irq) */

    /* Per-Endpoint Adaptive DDR Rings (up to 4 Pub / 4 Sub) */
    struct mutex ring_cfg_lock;
    struct mutex ep_tx_lock[RTPS_MAX_ENDPOINTS];
    struct mutex ep_rx_lock[RTPS_MAX_ENDPOINTS];
    wait_queue_head_t large_tx_waitq[RTPS_MAX_ENDPOINTS];
    wait_queue_head_t sub_rx_waitq[RTPS_MAX_ENDPOINTS];
    struct rtps_ddr_ring tx_rings[RTPS_MAX_ENDPOINTS];
    struct rtps_ddr_ring rx_rings[RTPS_MAX_ENDPOINTS];
    atomic_t open_count;
    volatile int tx_in_flight; /* 1 while MM2S DMA burst is active (guards S2MM
                                  reset fallback) */
    int tx_done;               /* 1 when MM2S DMA transfer has completed */
    int rx_done;               /* 1 when S2MM DMA transfer has completed */
    int tx_ip_done;      /* 1 when PL TX FSM has completed wire transmission */
    int rx_packet_avail; /* 1 when a validated RX sample is waiting in PL BRAM
                            for read() */
    int tx_err;          /* 1 if MM2S DMA reported a hardware transfer error */
    int rx_err;          /* 1 if S2MM DMA reported a hardware transfer error */
    int crc_err;         /* 1 if PL IP reported MM2S ingress CRC-32 mismatch */
    int no_match_err;    /* 1 if PL IP reported ERR_NO_MATCH (disabled/watchdog
                            expired) */
    int csum_err;        /* 1 if PL IP reported an RX IPv4/UDP checksum error */
    u32 last_ip_status;  /* Most recent STATUS_ADDR snapshot captured in ISR */

    /* Extended Phase & DMA Hardware Diagnostics */
    u32 pre_write_ip_status;   /* STATUS_ADDR read at start of write() before
                                  arming MM2S */
    u32 isr_pre_ack_ip_status; /* STATUS_ADDR read in ISR before writing IRQ ACK
                                  bits */
    u32 isr_post_ack_ip_status; /* STATUS_ADDR read in ISR after IRQ ACK flush
                                 */
    u32 isr_ack_polls; /* Number of AXI-Lite reads needed for ip_done_irq to
                          clear in ISR */
    u32 post_write_ip_status; /* STATUS_ADDR read at end of write() after TX
                                 completion */
    u32 pre_read_ip_status;   /* STATUS_ADDR read at start of read() before
                                 waiting/kicking */
    u32 post_kick_ip_status;  /* STATUS_ADDR read immediately after writing
                                 KICK_EGRESS */
    u32 post_50us_ip_status;  /* STATUS_ADDR snapshot after S2MM completion poll
                                 loop */
    u32 post_50us_s2mm_dmasr; /* S2MM_DMASR snapshot after S2MM completion poll
                                 loop */
    u32 post_50us_bd_status;  /* rx_bd->status snapshot after S2MM completion
                                 poll loop */
    u32 last_s2mm_dmacr;      /* S2MM_DMACR register snapshot for diagnostics */
    u32 last_s2mm_dmasr;      /* S2MM_DMASR register snapshot for diagnostics */
    u32 last_s2mm_curdesc;  /* S2MM_CURDESC register snapshot for diagnostics */
    u32 last_s2mm_taildesc; /* S2MM_TAILDESC register snapshot for diagnostics
                             */
    u32 last_rx_bd_control; /* rx_bd->control snapshot from last read() */
    u32 last_rx_bd_status;  /* rx_bd->status snapshot from last read() */
    u32 rx_buf_words_written; /* Diagnostic count of non-zero/modified words in
                                 rx_buf */
    u32 rx_buf_total_words;   /* Total words expected in last read() */
    u32 rx_buf_first_mod_idx; /* First modified word index in rx_buf */
    u32 rx_buf_last_mod_idx;  /* Last modified word index in rx_buf */
    u32 rx_buf_sample_words[7]; /* First 7 words of rx_buf captured for debug */
    u32 irq_cnt_tx;             /* Cumulative MM2S DMA interrupts handled */
    u32 irq_cnt_rx;             /* Cumulative S2MM DMA interrupts handled */
    u32 irq_cnt_ip; /* Cumulative RTPS Fast-Path IP interrupts handled */

    /* Learned Peer MAC Addresses */
    u8 last_logged_ingress_mac[6]; /* Last remote peer MAC logged to dmesg
                                      (deduplicates prints) */
    u8 last_logged_arp_mac[6];

    /* Mapped Linux Virtual IRQs */
    int tx_virq;
    int rx_virq;
    int ip_virq;

    /* Bottom-half tasklets for RTPS IP TX/RX completion bookkeeping */
    struct tasklet_struct tx_ip_tasklet;
    struct tasklet_struct rx_ip_tasklet;
    u32 tx_bh_ip_status;
    u32 tx_bh_post_ack;
    u32 tx_bh_ack_polls;
    u32 rx_bh_ip_status;
    u32 rx_bh_post_ack;
    u32 rx_bh_ack_polls;
};

static struct axi_rtps_dev rtps_device;

static inline void dma_write(struct axi_rtps_dev* dev, u32 offset, u32 val) {
    iowrite32(val, dev->regs + offset);
}

static inline u32 dma_read(struct axi_rtps_dev* dev, u32 offset) {
    return ioread32(dev->regs + offset);
}

/* Fast 32-bit Additive Checksum for strictly DMA ingress validation (Option 1)
 */
static u32 calc_crc32(const u32* data, size_t num_words) {
    u32 sum = 0;
    size_t i;
    for (i = 0; i < num_words; i++) {
        sum += data[i];
    }
    return sum;
}

/* Dynamic ARM GIC SPI IRQ mapper (fallback when not in device tree) */
static int map_gic_spi(int irq_val) {
    struct of_phandle_args oirq;
    int spi_num = (irq_val >= 32) ? (irq_val - 32) : irq_val;

    oirq.np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-gic");
    if (!oirq.np)
        return -ENODEV;

    oirq.args_count = 3;
    oirq.args[0] = 0;       /* 0 = SPI */
    oirq.args[1] = spi_num; /* 29, 30, or 31 */
    oirq.args[2] = 4;       /* 4 = IRQ_TYPE_LEVEL_HIGH */

    return irq_create_of_mapping(&oirq);
}

static int axi_dma_reset_mm2s(struct axi_rtps_dev* dev) {
    int timeout = 1000;
    dma_write(dev, XAXIDMA_MM2S_DMACR_OFFSET, XAXIDMA_CR_RESET_MASK);
    while (timeout--) {
        u32 mm2s_cr = dma_read(dev, XAXIDMA_MM2S_DMACR_OFFSET);
        if (!(mm2s_cr & XAXIDMA_CR_RESET_MASK))
            return 0;
        udelay(1);
    }
    pr_err("axi_rtps: MM2S reset timeout\n");
    return -ETIMEDOUT;
}

static int axi_dma_reset_s2mm(struct axi_rtps_dev* dev) {
    int timeout = 1000;
    dma_write(dev, XAXIDMA_S2MM_DMACR_OFFSET, XAXIDMA_CR_RESET_MASK);
    while (timeout--) {
        u32 s2mm_cr = dma_read(dev, XAXIDMA_S2MM_DMACR_OFFSET);
        if (!(s2mm_cr & XAXIDMA_CR_RESET_MASK)) {
            /*
             * In Xilinx AXI DMA (PG021), S2MM_DMACR.Reset is a shared core
             * reset that also resets the MM2S channel. If an MM2S transfer was
             * armed and waiting on s_axis_tready (tx_in_flight == 1), re-arm
             * MM2S immediately so the publisher transfer seamlessly resumes!
             */
            rmb();
            if (dev->tx_in_flight && !dev->tx_done) {
                if (dev->tx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK) {
                    dev->tx_done = 1;
                    dev->tx_in_flight = 0;
                    wake_up_interruptible(&dev->tx_waitq);
                } else {
                    wmb();
                    dma_write(dev, XAXIDMA_MM2S_DMASR_OFFSET,
                              XAXIDMA_SR_IRQ_ALL_MASK);
                    dma_write(dev, XAXIDMA_MM2S_CURDESC_OFFSET,
                              (u32)dev->tx_bd_phys);
                    dma_write(dev, XAXIDMA_MM2S_DMACR_OFFSET,
                              XAXIDMA_CR_RUNSTOP_MASK |
                                  XAXIDMA_CR_IRQ_IOC_MASK |
                                  XAXIDMA_CR_IRQ_ERR_MASK);
                    wmb();
                    dma_write(dev, XAXIDMA_MM2S_TAILDESC_OFFSET,
                              (u32)dev->tx_bd_phys);
                }
            }
            return 0;
        }
        udelay(1);
    }
    pr_err("axi_rtps: S2MM reset timeout\n");
    return -ETIMEDOUT;
}

static int axi_dma_reset(struct axi_rtps_dev* dev) {
    int timeout = 10000;

    dma_write(dev, XAXIDMA_MM2S_DMACR_OFFSET, XAXIDMA_CR_RESET_MASK);
    dma_write(dev, XAXIDMA_S2MM_DMACR_OFFSET, XAXIDMA_CR_RESET_MASK);

    while (timeout--) {
        u32 mm2s_cr = dma_read(dev, XAXIDMA_MM2S_DMACR_OFFSET);
        u32 s2mm_cr = dma_read(dev, XAXIDMA_S2MM_DMACR_OFFSET);
        if (!(mm2s_cr & XAXIDMA_CR_RESET_MASK) &&
            !(s2mm_cr & XAXIDMA_CR_RESET_MASK))
            return 0;
        udelay(1);
    }

    pr_err("axi_rtps: DMA reset timeout\n");
    return -ETIMEDOUT;
}

/* Unified Interrupt Service Routine for S2MM, MM2S, and RTPS Fast-Path IP (Rule
 * 2c) */
/* Bottom-half tasklet for TX IP completion diagnostics & error logging */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 9, 0)
static void axi_rtps_tx_ip_tasklet(struct tasklet_struct* t) {
    struct axi_rtps_dev* dev = from_tasklet(dev, t, tx_ip_tasklet);
#else
static void axi_rtps_tx_ip_tasklet(unsigned long data) {
    struct axi_rtps_dev* dev = (struct axi_rtps_dev*)data;
#endif
    u32 ip_status = READ_ONCE(dev->tx_bh_ip_status);

    dev->last_ip_status = ip_status;
    dev->isr_pre_ack_ip_status = ip_status;
    dev->isr_post_ack_ip_status = READ_ONCE(dev->tx_bh_post_ack);
    dev->isr_ack_polls = READ_ONCE(dev->tx_bh_ack_polls);
    dev->irq_cnt_ip++;

    if ((ip_status & RTPS_STATUS_ERR_CRC) && dev->ip_regs) {
        u32 calc_crc = ioread32(dev->ip_regs + RTPS_IP_CRC_OFFSET);
        pr_err(
            "axi_rtps: DMA0 ingress CRC-32 mismatch! Calc: 0x%08x, Status: "
            "0x%08x\n",
            calc_crc, ip_status);
    }
}

/* Bottom-half tasklet for RX IP completion diagnostics */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 9, 0)
static void axi_rtps_rx_ip_tasklet(struct tasklet_struct* t) {
    struct axi_rtps_dev* dev = from_tasklet(dev, t, rx_ip_tasklet);
#else
static void axi_rtps_rx_ip_tasklet(unsigned long data) {
    struct axi_rtps_dev* dev = (struct axi_rtps_dev*)data;
#endif
    u32 ip_status = READ_ONCE(dev->rx_bh_ip_status);

    dev->last_ip_status = ip_status;
    dev->isr_pre_ack_ip_status = ip_status;
    dev->isr_post_ack_ip_status = READ_ONCE(dev->rx_bh_post_ack);
    dev->isr_ack_polls = READ_ONCE(dev->rx_bh_ack_polls);
    dev->irq_cnt_ip++;
}

/* 1. MM2S DMA Completion ISR (SPI 29) */
static irqreturn_t axi_rtps_dma_tx_isr(int irq, void* dev_id) {
    struct axi_rtps_dev* dev = (struct axi_rtps_dev*)dev_id;
    u32 tx_status = dev->regs ? dma_read(dev, XAXIDMA_MM2S_DMASR_OFFSET) : 0;

    if (!(tx_status & XAXIDMA_SR_IRQ_ALL_MASK))
        return IRQ_NONE;

    dma_write(dev, XAXIDMA_MM2S_DMASR_OFFSET,
              tx_status & XAXIDMA_SR_IRQ_ALL_MASK);
    dev->irq_cnt_tx++;
    if (tx_status & XAXIDMA_SR_ERR_ALL_MASK) {
        dev->tx_err = 1;
        pr_err("axi_rtps: MM2S error status: 0x%08x\n", tx_status);
    }
    smp_wmb();
    dev->tx_done = 1;
    wake_up_interruptible(&dev->tx_waitq);
    return IRQ_HANDLED;
}

/* 2. S2MM DMA Completion ISR (SPI 30) */
static irqreturn_t axi_rtps_dma_rx_isr(int irq, void* dev_id) {
    struct axi_rtps_dev* dev = (struct axi_rtps_dev*)dev_id;
    u32 rx_status = dev->regs ? dma_read(dev, XAXIDMA_S2MM_DMASR_OFFSET) : 0;

    if (!(rx_status & XAXIDMA_SR_IRQ_ALL_MASK))
        return IRQ_NONE;

    dma_write(dev, XAXIDMA_S2MM_DMASR_OFFSET,
              rx_status & XAXIDMA_SR_IRQ_ALL_MASK);
    dev->irq_cnt_rx++;
    if (rx_status & XAXIDMA_SR_ERR_ALL_MASK) {
        dev->rx_err = 1;
        pr_err("axi_rtps: S2MM error status: 0x%08x\n", rx_status);
    }
    smp_wmb();
    dev->rx_done = 1;
    wake_up_interruptible(&dev->rx_waitq);
    return IRQ_HANDLED;
}

/* 3. RTPS Fast-Path IP Completion Top-Half ISR (SPI 31) */
static irqreturn_t axi_rtps_ip_isr(int irq, void* dev_id) {
    struct axi_rtps_dev* dev = (struct axi_rtps_dev*)dev_id;
    u32 ip_status;
    u32 large_irq = 0;
    int ack_polls;
    u32 post_ack;
    bool is_rx;
    bool is_tx;
    u32 ack_bits;
    int ep;

    if (!dev->ip_regs)
        return IRQ_NONE;

    ip_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
    if (ip_status &
        (RTPS_STATUS_LARGE_TX_IRQ_ANY | RTPS_STATUS_LARGE_RX_IRQ_ANY)) {
        large_irq = ioread32(dev->ip_regs + RTPS_IP_LARGE_IRQ_STATUS_OFFSET);
    }

    if (!(ip_status & (RTPS_STATUS_IRQ_MASK | RTPS_STATUS_ERR_ALL_MASK)) &&
        !(large_irq & 0xFFU))
        return IRQ_NONE;

    if (large_irq & 0xFFU) {
        iowrite32(large_irq & 0xFFU,
                  dev->ip_regs + RTPS_IP_LARGE_IRQ_STATUS_OFFSET);
        (void)ioread32(dev->ip_regs + RTPS_IP_LARGE_IRQ_STATUS_OFFSET);
        for (ep = 0; ep < RTPS_MAX_ENDPOINTS; ep++) {
            if (large_irq & (1U << ep)) {
                wake_up_interruptible(&dev->large_tx_waitq[ep]);
            }
            if (large_irq & (1U << (ep + 4))) {
                wake_up_interruptible(&dev->sub_rx_waitq[ep]);
            }
        }
        if (!(ip_status & (RTPS_STATUS_IRQ_MASK | RTPS_STATUS_ERR_ALL_MASK))) {
            dev->irq_cnt_ip++;
            return IRQ_HANDLED;
        }
    }

    is_rx = (ip_status & RTPS_STATUS_IRQ_IS_RX) != 0;
    is_tx = (((ip_status & RTPS_STATUS_STATE_MASK) >> 1) == 5) ||
            ((ip_status & RTPS_STATUS_ERR_ALL_MASK) != 0) ||
            ((ip_status & RTPS_STATUS_IRQ_MASK) && !is_rx);
    ack_bits = (is_tx ? RTPS_STATUS_ACK_IRQ : 0U) |
               (is_rx ? RTPS_STATUS_ACK_RX_IRQ : 0U);
    if (ack_bits == 0U)
        ack_bits = RTPS_STATUS_ACK_IRQ;

    /* Rule 2c: Acknowledge and drop PL Level-High interrupt lines immediately
     */
    iowrite32(ack_bits, dev->ip_regs + RTPS_IP_STATUS_OFFSET);

    dev->crc_err = (ip_status & RTPS_STATUS_ERR_CRC) ? 1 : 0;
    dev->no_match_err = (ip_status & RTPS_STATUS_ERR_NO_MATCH) ? 1 : 0;
    dev->csum_err = (ip_status & RTPS_STATUS_ERR_CSUM) ? 1 : 0;

    if (is_rx) {
        smp_wmb();
        dev->rx_packet_avail = 1;
        wake_up_interruptible(&dev->rx_packet_waitq);
    }
    if (is_tx) {
        smp_wmb();
        dev->tx_ip_done = 1;
        wake_up_interruptible(&dev->tx_ip_waitq);
    }

    /* Single AXI-Lite read to flush the posted ACK write across M_AXI_GP0
     * before GIC EOI */
    post_ack = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
    ack_polls = 1;

    if (is_rx) {
        WRITE_ONCE(dev->rx_bh_ip_status, ip_status);
        WRITE_ONCE(dev->rx_bh_post_ack, post_ack);
        WRITE_ONCE(dev->rx_bh_ack_polls, (u32)ack_polls);
        tasklet_schedule(&dev->rx_ip_tasklet);
    }
    if (is_tx) {
        WRITE_ONCE(dev->tx_bh_ip_status, ip_status);
        WRITE_ONCE(dev->tx_bh_post_ack, post_ack);
        WRITE_ONCE(dev->tx_bh_ack_polls, (u32)ack_polls);
        tasklet_schedule(&dev->tx_ip_tasklet);
    }

    return IRQ_HANDLED;
}

static long axi_rtps_handle_ring_ioctls(struct file* file, unsigned int cmd,
                                        unsigned long arg);
static ssize_t axi_rtps_read(struct file* file, char __user* buf, size_t count,
                             loff_t* ppos);
static ssize_t axi_rtps_write(struct file* file, const char __user* buf,
                              size_t count, loff_t* ppos);

static long axi_rtps_unlocked_ioctl(struct file* file, unsigned int cmd,
                                    unsigned long arg) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx->dev;
    u32 val;
    u32 ctrl_word;
    struct rtps_endpoint_cfg cfg;
    struct rtps_cycle_diag diag;
    int i;

    if (!dev->ip_regs)
        return -ENODEV;

    switch (cmd) {
        case AXI_RTPS_IOC_CONFIG_ENDPOINTS:
            if (copy_from_user(&cfg, (void __user*)arg, sizeof(cfg)))
                return -EFAULT;
            if (cfg.num_writers == 0 || cfg.num_writers > RTPS_MAX_ENDPOINTS)
                return -EINVAL;
            if (cfg.payload_words == 0 || cfg.payload_words > RTPS_IP_MAX_WORDS)
                return -EINVAL;

            /* Program Local Participant Identity CSRs (does NOT trigger S_IDLE
             * transition) */
            {
                u32 mac_hi =
                    ((u32)(cfg.local_vendor_id ? cfg.local_vendor_id : 0x0101)
                     << 16) |
                    ((u32)cfg.local_mac_hi & 0xFFFFU);
                u32 type_prof = cfg.type_profile
                                  ? cfg.type_profile
                                  : RTPS_TYPE_PROFILE_RTI_DEFAULT;
                u32 id_ctrl =
                    (cfg.local_identity_valid ? RTPS_IDENTITY_LOCAL_VALID
                                              : 0U) |
                    (cfg.writer_context_valid ? RTPS_IDENTITY_WRITER_VALID
                                              : 0U);

                iowrite32(cfg.local_guid_prefix[0],
                          dev->ip_regs + RTPS_IP_LOCAL_GUID_0_OFFSET);
                iowrite32(cfg.local_guid_prefix[1],
                          dev->ip_regs + RTPS_IP_LOCAL_GUID_1_OFFSET);
                iowrite32(cfg.local_guid_prefix[2],
                          dev->ip_regs + RTPS_IP_LOCAL_GUID_2_OFFSET);
                iowrite32(cfg.local_ip, dev->ip_regs + RTPS_IP_LOCAL_IP_OFFSET);
                iowrite32(cfg.local_mac_lo,
                          dev->ip_regs + RTPS_IP_LOCAL_MAC_LO_OFFSET);
                iowrite32(mac_hi, dev->ip_regs + RTPS_IP_LOCAL_MAC_HI_OFFSET);
                iowrite32(cfg.pacing_timer_ticks,
                          dev->ip_regs + RTPS_IP_PACING_TIMER_OFFSET);
                iowrite32(cfg.payload_words,
                          dev->ip_regs + RTPS_IP_PAYLOAD_WORDS_OFFSET);
                if (cfg.rx_timeout_ticks > 0)
                    iowrite32(cfg.rx_timeout_ticks,
                              dev->ip_regs + RTPS_IP_RX_TIMEOUT_OFFSET);
                dev->frag_size_bytes =
                    cfg.frag_size_bytes ? cfg.frag_size_bytes : 1400U;
                iowrite32(dev->frag_size_bytes,
                          dev->ip_regs + RTPS_IP_FRAG_SIZE_OFFSET);

                /* Program Type Profile & Strict Payload Contract (Section 8) */
                iowrite32(type_prof,
                          dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);

                /* Program Shadow Generation (Section 2) */
                iowrite32(cfg.generation,
                          dev->ip_regs + RTPS_IP_GENERATION_OFFSET);

                /* Program Identity Control (Section 1) */
                iowrite32(id_ctrl, dev->ip_regs + RTPS_IP_IDENTITY_CTRL_OFFSET);
            }

            /* Program Shadow Writer EDT [0..3] */
            for (i = 0; i < RTPS_MAX_ENDPOINTS; i++) {
                u8 wr_state =
                    cfg.writers[i].lifecycle_state
                        ? cfg.writers[i].lifecycle_state
                        : (cfg.writers[i].valid ? FPGA_LIFECYCLE_ACTIVE
                                                : FPGA_LIFECYCLE_DISABLED);
                u32 wr_ctrl =
                    ((u32)(cfg.writers[i].payload_words & 0x0FFFU) << 4) |
                    ((u32)(wr_state & 0x7U) << 1) |
                    (cfg.writers[i].valid ? 1U : 0U);
                u32 wr_ports = ((u32)cfg.writers[i].src_port << 16) |
                               ((u32)cfg.writers[i].dst_port);

                iowrite32(wr_ctrl, dev->ip_regs + RTPS_WR_CTRL(i));
                iowrite32(cfg.writers[i].dst_ip,
                          dev->ip_regs + RTPS_WR_DST_IP(i));
                iowrite32(wr_ports, dev->ip_regs + RTPS_WR_PORTS(i));
                iowrite32(cfg.writers[i].dst_mac_lo,
                          dev->ip_regs + RTPS_WR_DST_MAC_LO(i));
                iowrite32(cfg.writers[i].dst_mac_hi,
                          dev->ip_regs + RTPS_WR_DST_MAC_HI(i));
                iowrite32(cfg.writers[i].writer_entity_id,
                          dev->ip_regs + RTPS_WR_ENTITY_ID(i));
                iowrite32(cfg.writers[i].reader_entity_id,
                          dev->ip_regs + RTPS_WR_READER_ID(i));
                iowrite32(cfg.writers[i].seq_seed,
                          dev->ip_regs + RTPS_WR_SEQ_SEED(i));
            }

            /* Program Shadow Reader CAM [0..3] */
            for (i = 0; i < RTPS_MAX_ENDPOINTS; i++) {
                u8 rd_state =
                    cfg.readers[i].lifecycle_state
                        ? cfg.readers[i].lifecycle_state
                        : (cfg.readers[i].valid ? FPGA_LIFECYCLE_ACTIVE
                                                : FPGA_LIFECYCLE_DISABLED);
                u32 rd_ctrl = ((u32)cfg.readers[i].expected_dst_port << 16) |
                              ((u32)(rd_state & 0x7U) << 1) |
                              (cfg.readers[i].valid ? 1U : 0U);
                iowrite32(rd_ctrl, dev->ip_regs + RTPS_RD_CTRL(i));
                iowrite32(cfg.readers[i].guid_prefix[0],
                          dev->ip_regs + RTPS_RD_GUID_0(i));
                iowrite32(cfg.readers[i].guid_prefix[1],
                          dev->ip_regs + RTPS_RD_GUID_1(i));
                iowrite32(cfg.readers[i].guid_prefix[2],
                          dev->ip_regs + RTPS_RD_GUID_2(i));
                iowrite32(cfg.readers[i].writer_entity_id,
                          dev->ip_regs + RTPS_RD_WRITER_ID(i));
                iowrite32(cfg.readers[i].reader_entity_id,
                          dev->ip_regs + RTPS_RD_READER_ID(i));
                iowrite32(cfg.readers[i].expected_src_ip,
                          dev->ip_regs + RTPS_RD_SRC_IP(i));
            }

            /* Ensure watchdog is freshly petted and FSM is in S_IDLE before EDT
             * commit */
            iowrite32(1, dev->ip_regs + RTPS_IP_WDOG_HEARTBEAT_OFFSET);
            {
                u32 st = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
                u8 cur_state = (st & RTPS_STATUS_STATE_MASK) >> 1;
                u8 rx_egress_st = (st & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                                  RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
                if (cur_state != 0 || rx_egress_st != RTPS_RX_EGRESS_IDLE) {
                    iowrite32(1, dev->ip_regs + RTPS_IP_TRIGGER_OFFSET);
                    dev->tx_ip_done = 1;
                }
            }

            /* Atomically commit Shadow -> Active EDT at S_IDLE boundary */
            dev->tx_ip_frag_mode = cfg.tx_ip_frag_mode ? 1U : 0U;
            ctrl_word =
                RTPS_CTRL_ENABLE |
                ((cfg.num_writers & 0x07U) << RTPS_CTRL_NUM_WRITERS_SHIFT) |
                (cfg.enable_peer_emu ? RTPS_CTRL_EMU_EN : 0U) |
                RTPS_CTRL_COMMIT_EDT |
                (dev->tx_ip_frag_mode ? RTPS_CTRL_TX_IP_FRAG_MODE : 0U);
            iowrite32(ctrl_word, dev->ip_regs + RTPS_IP_CTRL_OFFSET);

            /* Poll COMMIT_STATUS until active generation matches cfg.generation
             * (Section 10) */
            if (cfg.generation > 0) {
                int poll_i;
                for (poll_i = 0; poll_i < 100; poll_i++) {
                    if (ioread32(dev->ip_regs + RTPS_IP_COMMIT_STATUS_OFFSET) ==
                        cfg.generation)
                        break;
                    udelay(5);
                }
            }
            return 0;

        case AXI_RTPS_IOC_GET_DIAG:
            memset(&diag, 0, sizeof(diag));
            diag.status_reg = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
            diag.ctrl_reg = ioread32(dev->ip_regs + RTPS_IP_CTRL_OFFSET);
            diag.last_cycle_ticks =
                ioread32(dev->ip_regs + RTPS_IP_CYCLE_TICKS_OFFSET);
            diag.stat_tx_samples =
                ioread32(dev->ip_regs + RTPS_IP_STAT_TX_SAMPLES_OFFSET);
            diag.stat_rx_samples =
                ioread32(dev->ip_regs + RTPS_IP_STAT_RX_SAMPLES_OFFSET);
            diag.stat_seq_gaps =
                ioread32(dev->ip_regs + RTPS_IP_STAT_SEQ_GAPS_OFFSET);
            diag.stat_stale_drops =
                ioread32(dev->ip_regs + RTPS_IP_STAT_STALE_DROPS_OFFSET);
            diag.stat_csum_errs =
                ioread32(dev->ip_regs + RTPS_IP_STAT_CSUM_ERRS_OFFSET);
            diag.stat_skipped_submsg =
                ioread32(dev->ip_regs + RTPS_IP_STAT_SKIP_SUBMSG_OFFSET);
            diag.last_rx_seq_num =
                ((u64)ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SEQ_HI_OFFSET)
                 << 32) |
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SEQ_LO_OFFSET);
            diag.last_rx_timestamp =
                ((u64)ioread32(dev->ip_regs + RTPS_IP_LAST_RX_TS_HI_OFFSET)
                 << 32) |
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_TS_LO_OFFSET);
            diag.last_rx_rtps_words =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_RTPS_WORDS);
            diag.last_rx_src_ip =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_IP_OFFSET);
            {
                u32 ports_word =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_PORTS_OFFSET);
                u32 meta_word =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_META_OFFSET);
                diag.last_rx_src_port = (u16)(ports_word >> 16);
                diag.last_rx_dst_port = (u16)(ports_word & 0xFFFFU);
                diag.last_rx_cam_idx = meta_word & 0x03U;
            }
            {
                u32 rx_mac_lo =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_LO_OFFSET);
                u32 rx_mac_hi =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_HI_OFFSET);
                u32 arp_mac_lo =
                    ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_LO_OFFSET);
                u32 arp_mac_hi =
                    ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_HI_OFFSET);

                diag.last_rx_src_mac[0] = (u8)(rx_mac_hi >> 8);
                diag.last_rx_src_mac[1] = (u8)(rx_mac_hi & 0xFF);
                diag.last_rx_src_mac[2] = (u8)(rx_mac_lo >> 24);
                diag.last_rx_src_mac[3] = (u8)(rx_mac_lo >> 16);
                diag.last_rx_src_mac[4] = (u8)(rx_mac_lo >> 8);
                diag.last_rx_src_mac[5] = (u8)(rx_mac_lo & 0xFF);

                diag.arp_remote_client_mac[0] = (u8)(arp_mac_hi >> 8);
                diag.arp_remote_client_mac[1] = (u8)(arp_mac_hi & 0xFF);
                diag.arp_remote_client_mac[2] = (u8)(arp_mac_lo >> 24);
                diag.arp_remote_client_mac[3] = (u8)(arp_mac_lo >> 16);
                diag.arp_remote_client_mac[4] = (u8)(arp_mac_lo >> 8);
                diag.arp_remote_client_mac[5] = (u8)(arp_mac_lo & 0xFF);
            }
            diag.active_generation =
                ioread32(dev->ip_regs + RTPS_IP_COMMIT_STATUS_OFFSET);
            diag.commit_status = diag.active_generation;
            diag.type_profile =
                ioread32(dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);
            diag.identity_ctrl =
                ioread32(dev->ip_regs + RTPS_IP_IDENTITY_CTRL_OFFSET);
            diag.completed_frags =
                (u8)((diag.status_reg & RTPS_STATUS_FRAGS_MASK) >>
                     RTPS_STATUS_FRAGS_SHIFT);
            diag.err_crc = (diag.status_reg & RTPS_STATUS_ERR_CRC) ? 1 : 0;
            diag.err_no_match =
                (diag.status_reg & RTPS_STATUS_ERR_NO_MATCH) ? 1 : 0;
            diag.err_rx_timeout = 0;
            diag.err_csum = (diag.status_reg & RTPS_STATUS_ERR_CSUM) ? 1 : 0;
            {
                u32 icmp_info =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_ICMP_ERR_INFO_OFFSET);
                u32 icmp_ports =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_ICMP_ERR_PORTS_OFFSET);
                diag.last_icmp_type = (u8)(icmp_info >> 24);
                diag.last_icmp_code = (u8)((icmp_info >> 16) & 0xFF);
                diag.last_icmp_next_hop_mtu = (u16)(icmp_info & 0xFFFF);
                diag.last_icmp_offending_dst_ip = ioread32(
                    dev->ip_regs + RTPS_IP_LAST_ICMP_ERR_DST_IP_OFFSET);
                diag.last_icmp_offending_src_port = (u16)(icmp_ports >> 16);
                diag.last_icmp_offending_dst_port = (u16)(icmp_ports & 0xFFFF);
                diag.last_icmp_offending_ip_id = (u16)ioread32(
                    dev->ip_regs + RTPS_IP_LAST_ICMP_ERR_IP_ID_OFFSET);
                diag.stat_icmp_echo_replies = ioread32(
                    dev->ip_regs + RTPS_IP_STAT_ICMP_ECHO_REPLIES_OFFSET);
                diag.stat_icmp_errors =
                    ioread32(dev->ip_regs + RTPS_IP_STAT_ICMP_ERRORS_OFFSET);
                diag.err_icmp =
                    (diag.stat_icmp_errors > 0 || diag.last_icmp_type != 0) ? 1
                                                                            : 0;
            }

            /* Populate Extended Phase & DMA Hardware Diagnostics */
            diag.pre_write_ip_status = dev->pre_write_ip_status;
            diag.isr_pre_ack_ip_status = dev->isr_pre_ack_ip_status;
            diag.isr_post_ack_ip_status = dev->isr_post_ack_ip_status;
            diag.isr_ack_polls = dev->isr_ack_polls;
            diag.post_write_ip_status = dev->post_write_ip_status;
            diag.pre_read_ip_status = dev->pre_read_ip_status;
            diag.post_kick_ip_status = dev->post_kick_ip_status;
            diag.post_50us_ip_status = dev->post_50us_ip_status;
            diag.post_50us_s2mm_dmasr = dev->post_50us_s2mm_dmasr;
            diag.post_50us_bd_status = dev->post_50us_bd_status;
            diag.s2mm_dmacr = dev->last_s2mm_dmacr;
            diag.s2mm_dmasr = dev->last_s2mm_dmasr;
            diag.s2mm_curdesc = dev->last_s2mm_curdesc;
            diag.s2mm_taildesc = dev->last_s2mm_taildesc;
            diag.rx_bd_phys = (u32)dev->rx_bd_phys;
            diag.rx_buf_phys = (u32)dev->rx_buf_phys;
            diag.rx_bd_control = dev->last_rx_bd_control;
            diag.rx_bd_status = dev->last_rx_bd_status;
            diag.rx_buf_words_written = dev->rx_buf_words_written;
            diag.rx_buf_total_words = dev->rx_buf_total_words;
            diag.rx_buf_first_mod_idx = dev->rx_buf_first_mod_idx;
            diag.rx_buf_last_mod_idx = dev->rx_buf_last_mod_idx;
            for (i = 0; i < 7; i++)
                diag.rx_buf_sample_words[i] = dev->rx_buf_sample_words[i];
            diag.irq_cnt_tx = dev->irq_cnt_tx;
            diag.irq_cnt_rx = dev->irq_cnt_rx;
            diag.irq_cnt_ip = dev->irq_cnt_ip;
            diag.tx_virq = dev->tx_virq;
            diag.rx_virq = dev->rx_virq;
            diag.ip_virq = dev->ip_virq;
            diag.frag_size_bytes =
                ioread32(dev->ip_regs + RTPS_IP_FRAG_SIZE_OFFSET);

            if (copy_to_user((void __user*)arg, &diag, sizeof(diag)))
                return -EFAULT;
            return 0;

        case AXI_RTPS_IOC_PET_WATCHDOG:
            iowrite32(1, dev->ip_regs + RTPS_IP_WDOG_HEARTBEAT_OFFSET);
            return 0;

        case AXI_RTPS_IOC_SET_CRC_BYPASS:
            if (copy_from_user(&val, (u32 __user*)arg, sizeof(u32)))
                return -EFAULT;
            dev->bypass_crc = val ? 1 : 0;
            return 0;

        case AXI_RTPS_IOC_SET_FAULT_INJECT:
            if (copy_from_user(&val, (u32 __user*)arg, sizeof(u32)))
                return -EFAULT;
            iowrite32(val & 0x0FU, dev->ip_regs + RTPS_IP_FAULT_INJECT_OFFSET);
            return 0;

        case AXI_RTPS_IOC_CONFIGURE_WRITER: {
            struct fpga_writer_endpoint wep;
            u32 wr_ctrl, wr_ports, dst_mac_lo, dst_mac_hi, id_ctrl;
            if (copy_from_user(&wep, (void __user*)arg, sizeof(wep)))
                return -EFAULT;
            if (wep.slot_idx >= RTPS_MAX_ENDPOINTS)
                return -EINVAL;
            i = wep.slot_idx;
            wr_ctrl =
                ((u32)(wep.payload_words & 0x0FFFU) << 4) |
                ((u32)(wep.lifecycle_state & 0x7U) << 1) |
                (wep.lifecycle_state != FPGA_LIFECYCLE_DISABLED ? 1U : 0U);
            wr_ports = ((u32)wep.src_port << 16) | ((u32)wep.dst_port);
            dst_mac_hi = ((u32)wep.dst_mac[0] << 8) | ((u32)wep.dst_mac[1]);
            dst_mac_lo = ((u32)wep.dst_mac[2] << 24) |
                         ((u32)wep.dst_mac[3] << 16) |
                         ((u32)wep.dst_mac[4] << 8) | ((u32)wep.dst_mac[5]);

            iowrite32(wr_ctrl, dev->ip_regs + RTPS_WR_CTRL(i));
            iowrite32(wep.dst_ip, dev->ip_regs + RTPS_WR_DST_IP(i));
            iowrite32(wr_ports, dev->ip_regs + RTPS_WR_PORTS(i));
            iowrite32(dst_mac_lo, dev->ip_regs + RTPS_WR_DST_MAC_LO(i));
            iowrite32(dst_mac_hi, dev->ip_regs + RTPS_WR_DST_MAC_HI(i));
            iowrite32(wep.writer_entity_id,
                      dev->ip_regs + RTPS_WR_ENTITY_ID(i));
            iowrite32(wep.reader_entity_id,
                      dev->ip_regs + RTPS_WR_READER_ID(i));
            iowrite32(wep.seq_seed, dev->ip_regs + RTPS_WR_SEQ_SEED(i));
            if (wep.generation > 0)
                iowrite32(wep.generation,
                          dev->ip_regs + RTPS_IP_GENERATION_OFFSET);

            /* Ensure local identity and writer context flags match writer state
             */
            id_ctrl = ioread32(dev->ip_regs + RTPS_IP_IDENTITY_CTRL_OFFSET);
            id_ctrl |= RTPS_IDENTITY_LOCAL_VALID;
            if (wep.lifecycle_state == FPGA_LIFECYCLE_ACTIVE)
                id_ctrl |= RTPS_IDENTITY_WRITER_VALID;
            else if (wep.lifecycle_state == FPGA_LIFECYCLE_DISABLED && i == 0)
                id_ctrl &= ~RTPS_IDENTITY_WRITER_VALID;
            iowrite32(id_ctrl, dev->ip_regs + RTPS_IP_IDENTITY_CTRL_OFFSET);

            /* Ensure Type Profile is set to valid contract if uninitialized */
            val = ioread32(dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);
            if ((val & 0x000F0000U) == 0)
                iowrite32(RTPS_TYPE_PROFILE_RTI_DEFAULT,
                          dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);

            return 0;
        }

        case AXI_RTPS_IOC_CONFIGURE_READER: {
            struct fpga_reader_endpoint rep;
            u32 rd_ctrl, g0, g1, g2;
            if (copy_from_user(&rep, (void __user*)arg, sizeof(rep)))
                return -EFAULT;
            if (rep.slot_idx >= RTPS_MAX_ENDPOINTS)
                return -EINVAL;
            i = rep.slot_idx;
            rd_ctrl =
                ((u32)rep.expected_dst_port << 16) |
                ((u32)(rep.lifecycle_state & 0x7U) << 1) |
                (rep.lifecycle_state != FPGA_LIFECYCLE_DISABLED ? 1U : 0U);
            g0 = ((u32)rep.remote_guid_prefix[0] << 24) |
                 ((u32)rep.remote_guid_prefix[1] << 16) |
                 ((u32)rep.remote_guid_prefix[2] << 8) |
                 ((u32)rep.remote_guid_prefix[3]);
            g1 = ((u32)rep.remote_guid_prefix[4] << 24) |
                 ((u32)rep.remote_guid_prefix[5] << 16) |
                 ((u32)rep.remote_guid_prefix[6] << 8) |
                 ((u32)rep.remote_guid_prefix[7]);
            g2 = ((u32)rep.remote_guid_prefix[8] << 24) |
                 ((u32)rep.remote_guid_prefix[9] << 16) |
                 ((u32)rep.remote_guid_prefix[10] << 8) |
                 ((u32)rep.remote_guid_prefix[11]);

            iowrite32(rd_ctrl, dev->ip_regs + RTPS_RD_CTRL(i));
            iowrite32(g0, dev->ip_regs + RTPS_RD_GUID_0(i));
            iowrite32(g1, dev->ip_regs + RTPS_RD_GUID_1(i));
            iowrite32(g2, dev->ip_regs + RTPS_RD_GUID_2(i));
            iowrite32(rep.remote_writer_entity_id,
                      dev->ip_regs + RTPS_RD_WRITER_ID(i));
            iowrite32(rep.local_reader_entity_id,
                      dev->ip_regs + RTPS_RD_READER_ID(i));
            iowrite32(rep.expected_remote_src_ip,
                      dev->ip_regs + RTPS_RD_SRC_IP(i));
            if (rep.generation > 0)
                iowrite32(rep.generation,
                          dev->ip_regs + RTPS_IP_GENERATION_OFFSET);
            return 0;
        }

        case AXI_RTPS_IOC_COMMIT_ENDPOINTS: {
            u32 gen, id_ctrl;
            int poll_i;
            if (copy_from_user(&gen, (u32 __user*)arg, sizeof(u32)))
                return -EFAULT;
            if (gen > 0)
                iowrite32(gen, dev->ip_regs + RTPS_IP_GENERATION_OFFSET);

            /* Ensure Identity Control reflects active writer 0 */
            id_ctrl = RTPS_IDENTITY_LOCAL_VALID;
            val = ioread32(dev->ip_regs + RTPS_WR_CTRL(0));
            if ((val & 1U) && (((val >> 1) & 7U) == FPGA_LIFECYCLE_ACTIVE))
                id_ctrl |= RTPS_IDENTITY_WRITER_VALID;
            iowrite32(id_ctrl, dev->ip_regs + RTPS_IP_IDENTITY_CTRL_OFFSET);

            /* Ensure Type Profile is set to valid contract if uninitialized */
            val = ioread32(dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);
            if ((val & 0x000F0000U) == 0)
                iowrite32(RTPS_TYPE_PROFILE_RTI_DEFAULT,
                          dev->ip_regs + RTPS_IP_TYPE_PROFILE_OFFSET);

            iowrite32(1, dev->ip_regs + RTPS_IP_WDOG_HEARTBEAT_OFFSET);
            {
                u32 st = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
                u8 cur_state = (st & RTPS_STATUS_STATE_MASK) >> 1;
                u8 rx_egress_st = (st & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                                  RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
                if (cur_state != 0 || rx_egress_st != RTPS_RX_EGRESS_IDLE) {
                    iowrite32(1, dev->ip_regs + RTPS_IP_TRIGGER_OFFSET);
                    dev->tx_ip_done = 1;
                }
            }

            ctrl_word = ioread32(dev->ip_regs + RTPS_IP_CTRL_OFFSET);
            ctrl_word |= RTPS_CTRL_ENABLE | RTPS_CTRL_COMMIT_EDT;
            if (dev->tx_ip_frag_mode)
                ctrl_word |= RTPS_CTRL_TX_IP_FRAG_MODE;
            else
                ctrl_word &= ~RTPS_CTRL_TX_IP_FRAG_MODE;
            iowrite32(dev->frag_size_bytes ? dev->frag_size_bytes : 1400U,
                      dev->ip_regs + RTPS_IP_FRAG_SIZE_OFFSET);
            iowrite32(ctrl_word, dev->ip_regs + RTPS_IP_CTRL_OFFSET);

            if (gen > 0) {
                for (poll_i = 0; poll_i < 100; poll_i++) {
                    if (ioread32(dev->ip_regs + RTPS_IP_COMMIT_STATUS_OFFSET) ==
                        gen)
                        break;
                    udelay(5);
                }
            }
            return 0;
        }

        default:
            return axi_rtps_handle_ring_ioctls(file, cmd, arg);
    }
}

static void axi_rtps_free_ring_locked(struct axi_rtps_dev* dev, u32 ep,
                                      bool is_rx) {
    struct rtps_ddr_ring* r = is_rx ? &dev->rx_rings[ep] : &dev->tx_rings[ep];
    if (dev->ip_regs) {
        if (is_rx) {
            iowrite32(RTPS_RING_CFG_RESET, dev->ip_regs + RTPS_RX_RING_CFG(ep));
            iowrite32(0, dev->ip_regs + RTPS_RX_RING_BASE(ep));
            iowrite32(0, dev->ip_regs + RTPS_RX_RING_SLOT_SIZE(ep));
        } else {
            iowrite32(RTPS_RING_CFG_RESET, dev->ip_regs + RTPS_TX_RING_CFG(ep));
            iowrite32(0, dev->ip_regs + RTPS_TX_RING_BASE(ep));
            iowrite32(0, dev->ip_regs + RTPS_TX_RING_SLOT_SIZE(ep));
        }
    }
    if (r->buf) {
        dma_free_coherent(&dev->pdev->dev, r->total_size, r->buf, r->phys);
        r->buf = NULL;
    }
    r->phys = 0;
    r->total_size = 0;
    r->slot_size = 0;
    r->depth = 0;
    r->cons_idx = 0;
    r->active = false;
    r->owner_file = NULL;
}

static long axi_rtps_handle_ring_ioctls(struct file* file, unsigned int cmd,
                                        unsigned long arg) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx->dev;

    switch (cmd) {
        case AXI_RTPS_IOC_CONFIG_RING: {
            struct rtps_ring_cfg rcfg;
            struct rtps_ddr_ring* r;
            size_t total;
            u32 slot_sz;

            if (copy_from_user(&rcfg, (void __user*)arg, sizeof(rcfg)))
                return -EFAULT;
            if (rcfg.ep_slot >= RTPS_MAX_ENDPOINTS)
                return -EINVAL;
            if (rcfg.slot_size != 0 &&
                (rcfg.ring_depth == 0 || rcfg.ring_depth > RTPS_MAX_RING_DEPTH))
                return -EINVAL;

            mutex_lock(&dev->ring_cfg_lock);
            r = rcfg.is_rx ? &dev->rx_rings[rcfg.ep_slot]
                           : &dev->tx_rings[rcfg.ep_slot];
            if (r->active && r->owner_file && r->owner_file != file) {
                mutex_unlock(&dev->ring_cfg_lock);
                return -EBUSY;
            }

            /* Free any existing ring on this endpoint first */
            axi_rtps_free_ring_locked(dev, rcfg.ep_slot, rcfg.is_rx != 0);
            if (rcfg.is_rx)
                fctx->owned_rx_rings &= ~(1U << rcfg.ep_slot);
            else
                fctx->owned_tx_rings &= ~(1U << rcfg.ep_slot);

            if (rcfg.slot_size == 0) {
                rcfg.mmap_offset = 0;
                rcfg.mmap_size = 0;
                mutex_unlock(&dev->ring_cfg_lock);
                if (copy_to_user((void __user*)arg, &rcfg, sizeof(rcfg)))
                    return -EFAULT;
                return 0;
            }

            slot_sz = PAGE_ALIGN(rcfg.slot_size);
            total = (size_t)slot_sz * (size_t)rcfg.ring_depth;
            r->buf = dma_alloc_coherent(&dev->pdev->dev, total, &r->phys,
                                        GFP_KERNEL);
            if (!r->buf) {
                mutex_unlock(&dev->ring_cfg_lock);
                return -ENOMEM;
            }
            r->total_size = total;
            r->slot_size = slot_sz;
            r->depth = rcfg.ring_depth;
            r->cons_idx = 0;
            r->active = true;
            r->owner_file = file;

            if (rcfg.is_rx) {
                fctx->owned_rx_rings |= (1U << rcfg.ep_slot);
                iowrite32((u32)r->phys,
                          dev->ip_regs + RTPS_RX_RING_BASE(rcfg.ep_slot));
                iowrite32(slot_sz,
                          dev->ip_regs + RTPS_RX_RING_SLOT_SIZE(rcfg.ep_slot));
                iowrite32(RTPS_RING_CFG_ENABLE | RTPS_RING_CFG_RESET |
                              rcfg.ring_depth,
                          dev->ip_regs + RTPS_RX_RING_CFG(rcfg.ep_slot));
                iowrite32(0,
                          dev->ip_regs + RTPS_RX_RING_CONS_IDX(rcfg.ep_slot));
                rcfg.mmap_offset = AXI_DMA_MMAP_RX_RING_OFFSET(rcfg.ep_slot);
            } else {
                fctx->owned_tx_rings |= (1U << rcfg.ep_slot);
                iowrite32((u32)r->phys,
                          dev->ip_regs + RTPS_TX_RING_BASE(rcfg.ep_slot));
                iowrite32(slot_sz,
                          dev->ip_regs + RTPS_TX_RING_SLOT_SIZE(rcfg.ep_slot));
                iowrite32(RTPS_RING_CFG_ENABLE | RTPS_RING_CFG_RESET |
                              rcfg.ring_depth,
                          dev->ip_regs + RTPS_TX_RING_CFG(rcfg.ep_slot));
                rcfg.mmap_offset = AXI_DMA_MMAP_TX_RING_OFFSET(rcfg.ep_slot);
            }
            rcfg.slot_size = slot_sz;
            rcfg.mmap_size = total;
            mutex_unlock(&dev->ring_cfg_lock);

            if (copy_to_user((void __user*)arg, &rcfg, sizeof(rcfg)))
                return -EFAULT;
            return 0;
        }

        case AXI_RTPS_IOC_TX_SUBMIT: {
            struct rtps_tx_submit sub;
            unsigned long tout;
            long wret;

            if (copy_from_user(&sub, (void __user*)arg, sizeof(sub)))
                return -EFAULT;
            if (sub.writer_slot >= RTPS_MAX_ENDPOINTS ||
                sub.payload_bytes == 0 || (sub.payload_bytes & 3U))
                return -EINVAL;

            tout = msecs_to_jiffies(sub.timeout_ms ? sub.timeout_ms : 5000U);

            if (sub.payload_bytes <= RTPS_SMALL_PATH_MAX_BYTES) {
                /* Adaptive Small Path (<= 8 KB): route through existing MM2S ->
                 * BRAM */
                if (mutex_lock_interruptible(&dev->tx_lock))
                    return -ERESTARTSYS;
                iowrite32(sub.writer_slot,
                          dev->ip_regs + RTPS_IP_TX_ACTIVE_WRITER_OFFSET);
                mutex_unlock(&dev->tx_lock);
                {
                    ssize_t w = axi_rtps_write(
                        file, (const char __user*)dev->tx_user_addr,
                        sub.payload_bytes, NULL);
                    return (w < 0) ? (long)w : 0;
                }
            } else {
                struct rtps_ddr_ring* r = &dev->tx_rings[sub.writer_slot];
                u32 prod, next_prod, cons;

                if (mutex_lock_interruptible(&dev->ep_tx_lock[sub.writer_slot]))
                    return -ERESTARTSYS;
                if (!r->active || sub.payload_bytes > r->slot_size) {
                    mutex_unlock(&dev->ep_tx_lock[sub.writer_slot]);
                    return -EINVAL;
                }
                prod = ioread32(dev->ip_regs +
                                RTPS_TX_RING_PROD_IDX(sub.writer_slot));
                next_prod = (prod + 1U >= r->depth) ? 0U : (prod + 1U);
                /* Wait if ring is full */
                wret = wait_event_interruptible_timeout(
                    dev->large_tx_waitq[sub.writer_slot],
                    ioread32(dev->ip_regs + RTPS_TX_RING_CONS_IDX(
                                                sub.writer_slot)) != next_prod,
                    tout);
                if (wret <= 0) {
                    mutex_unlock(&dev->ep_tx_lock[sub.writer_slot]);
                    return (wret == 0) ? -ETIMEDOUT : wret;
                }
                wmb();
                iowrite32(
                    sub.payload_bytes,
                    dev->ip_regs + RTPS_TX_RING_SUBMIT_LEN(sub.writer_slot));
                wmb();
                iowrite32(next_prod, dev->ip_regs + RTPS_TX_RING_PROD_IDX(
                                                        sub.writer_slot));

                /* Wait for complete-payload IRQ (cons_idx catches up to
                 * next_prod) */
                wret = wait_event_interruptible_timeout(
                    dev->large_tx_waitq[sub.writer_slot],
                    (cons = ioread32(dev->ip_regs +
                                     RTPS_TX_RING_CONS_IDX(sub.writer_slot))) ==
                        next_prod,
                    tout);
                mutex_unlock(&dev->ep_tx_lock[sub.writer_slot]);
                if (wret == 0)
                    return -ETIMEDOUT;
                if (wret < 0)
                    return wret;
                return 0;
            }
        }

        case AXI_RTPS_IOC_RX_TAKE: {
            struct rtps_rx_take tk;
            struct rtps_ddr_ring* r;
            unsigned long tout;
            long wret;

            if (copy_from_user(&tk, (void __user*)arg, sizeof(tk)))
                return -EFAULT;
            if (tk.reader_slot >= RTPS_MAX_ENDPOINTS)
                return -EINVAL;

            r = &dev->rx_rings[tk.reader_slot];
            tout = msecs_to_jiffies(tk.timeout_ms ? tk.timeout_ms : 5000U);

            if (mutex_lock_interruptible(&dev->ep_rx_lock[tk.reader_slot]))
                return -ERESTARTSYS;

            if (r->active) {
                wret = wait_event_interruptible_timeout(
                    dev->sub_rx_waitq[tk.reader_slot],
                    (ioread32(dev->ip_regs +
                              RTPS_RX_RING_PROD_IDX(tk.reader_slot)) !=
                     r->cons_idx) ||
                        READ_ONCE(dev->rx_packet_avail),
                    tout);
                if (wret == 0) {
                    mutex_unlock(&dev->ep_rx_lock[tk.reader_slot]);
                    return -ETIMEDOUT;
                }
                if (wret < 0) {
                    mutex_unlock(&dev->ep_rx_lock[tk.reader_slot]);
                    return wret;
                }

                if (ioread32(dev->ip_regs +
                             RTPS_RX_RING_PROD_IDX(tk.reader_slot)) !=
                    r->cons_idx) {
                    u32 ports_w = ioread32(
                        dev->ip_regs + RTPS_RX_RING_COMP_PORTS(tk.reader_slot));
                    rmb();
                    tk.is_large_ring = 1;
                    tk.ring_slot_idx = r->cons_idx;
                    tk.payload_bytes = ioread32(
                        dev->ip_regs + RTPS_RX_RING_COMP_BYTES(tk.reader_slot));
                    tk.meta.reader_slot = tk.reader_slot;
                    tk.meta.writer_sequence_number =
                        ((u64)ioread32(dev->ip_regs +
                                       RTPS_RX_RING_COMP_SEQ_HI(tk.reader_slot))
                         << 32) |
                        ioread32(dev->ip_regs +
                                 RTPS_RX_RING_COMP_SEQ_LO(tk.reader_slot));
                    tk.meta.source_timestamp =
                        ((u64)ioread32(dev->ip_regs +
                                       RTPS_RX_RING_COMP_TS_HI(tk.reader_slot))
                         << 32) |
                        ioread32(dev->ip_regs +
                                 RTPS_RX_RING_COMP_TS_LO(tk.reader_slot));
                    tk.meta.source_ipv4 =
                        ioread32(dev->ip_regs +
                                 RTPS_RX_RING_COMP_SRC_IP(tk.reader_slot));
                    tk.meta.source_udp_port = (u16)(ports_w >> 16);
                    tk.meta.destination_udp_port = (u16)(ports_w & 0xFFFFU);
                    tk.meta.flags = 0;
                    mutex_unlock(&dev->ep_rx_lock[tk.reader_slot]);
                    if (copy_to_user((void __user*)arg, &tk, sizeof(tk)))
                        return -EFAULT;
                    return 0;
                }
            }
            mutex_unlock(&dev->ep_rx_lock[tk.reader_slot]);

            /* Fallback / Small BRAM path (<= 8 KB) */
            {
                ssize_t nr =
                    axi_rtps_read(file, (char __user*)dev->rx_user_addr,
                                  RTPS_FULL_MSG_BYTES, NULL);
                if (nr < 0)
                    return (long)nr;
                tk.is_large_ring = 0;
                tk.ring_slot_idx = 0;
                tk.payload_bytes = (u32)nr;
                tk.meta.reader_slot =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_META_OFFSET) &
                    0x03U;
                tk.meta.writer_sequence_number =
                    ((u64)ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SEQ_HI_OFFSET)
                     << 32) |
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SEQ_LO_OFFSET);
                tk.meta.source_timestamp =
                    ((u64)ioread32(dev->ip_regs + RTPS_IP_LAST_RX_TS_HI_OFFSET)
                     << 32) |
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_TS_LO_OFFSET);
                tk.meta.source_ipv4 =
                    ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_IP_OFFSET);
                {
                    u32 pw =
                        ioread32(dev->ip_regs + RTPS_IP_LAST_RX_PORTS_OFFSET);
                    tk.meta.source_udp_port = (u16)(pw >> 16);
                    tk.meta.destination_udp_port = (u16)(pw & 0xFFFFU);
                }
                tk.meta.flags = 0;
                if (copy_to_user((void __user*)arg, &tk, sizeof(tk)))
                    return -EFAULT;
                return 0;
            }
        }

        case AXI_RTPS_IOC_RX_RELEASE: {
            struct rtps_rx_release rel;
            struct rtps_ddr_ring* r;

            if (copy_from_user(&rel, (void __user*)arg, sizeof(rel)))
                return -EFAULT;
            if (rel.reader_slot >= RTPS_MAX_ENDPOINTS)
                return -EINVAL;
            if (!rel.is_large_ring)
                return 0;

            r = &dev->rx_rings[rel.reader_slot];
            mutex_lock(&dev->ep_rx_lock[rel.reader_slot]);
            if (r->active && rel.ring_slot_idx == r->cons_idx) {
                r->cons_idx =
                    (r->cons_idx + 1U >= r->depth) ? 0U : (r->cons_idx + 1U);
                iowrite32(r->cons_idx, dev->ip_regs + RTPS_RX_RING_CONS_IDX(
                                                          rel.reader_slot));
            }
            mutex_unlock(&dev->ep_rx_lock[rel.reader_slot]);
            return 0;
        }

        default:
            return axi_rtps_handle_ring_ioctls(file, cmd, arg);
    }
}

static int axi_rtps_open(struct inode* inode, struct file* file) {
    struct axi_rtps_dev* dev = &rtps_device;
    struct axi_rtps_file_ctx* fctx;

    fctx = kzalloc(sizeof(*fctx), GFP_KERNEL);
    if (!fctx)
        return -ENOMEM;
    fctx->dev = dev;
    file->private_data = fctx;

    if (atomic_inc_return(&dev->open_count) == 1) {
        dev->crc_err = 0;
        dev->no_match_err = 0;
        dev->csum_err = 0;
        dev->tx_err = 0;
        dev->rx_err = 0;
        dev->rx_packet_avail = 0;
        dev->tx_ip_done = 1; /* Ready for first write() */
        dev->tx_in_flight = 0;
        dev->bypass_crc = 1;

        if (dev->ip_regs) {
            u32 st = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
            u8 cur_state = (st & RTPS_STATUS_STATE_MASK) >> 1;
            u8 rx_egress_st = (st & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                              RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
            iowrite32(1, dev->ip_regs + RTPS_IP_WDOG_HEARTBEAT_OFFSET);
            if (cur_state != 0 || rx_egress_st != RTPS_RX_EGRESS_IDLE) {
                iowrite32(1, dev->ip_regs + RTPS_IP_TRIGGER_OFFSET);
            }
        }
    }
    return 0;
}

static int axi_rtps_release(struct inode* inode, struct file* file) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx ? fctx->dev : NULL;
    int ep;

    if (dev) {
        mutex_lock(&dev->ring_cfg_lock);
        for (ep = 0; ep < RTPS_MAX_ENDPOINTS; ep++) {
            if (fctx->owned_tx_rings & (1U << ep))
                axi_rtps_free_ring_locked(dev, ep, false);
            if (fctx->owned_rx_rings & (1U << ep))
                axi_rtps_free_ring_locked(dev, ep, true);
        }
        mutex_unlock(&dev->ring_cfg_lock);

        if (atomic_dec_and_test(&dev->open_count)) {
            dev->tx_user_addr = 0;
            dev->rx_user_addr = 0;
            dev->tx_in_flight = 0;
            if (dev->ip_regs) {
                u32 st = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
                u8 cur_state = (st & RTPS_STATUS_STATE_MASK) >> 1;
                u8 rx_egress_st = (st & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                                  RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
                if (cur_state != 0 || rx_egress_st != RTPS_RX_EGRESS_IDLE) {
                    iowrite32(1, dev->ip_regs + RTPS_IP_TRIGGER_OFFSET);
                }
            }
            mutex_lock(&dev->dma_hw_lock);
            axi_dma_reset(dev);
            mutex_unlock(&dev->dma_hw_lock);
        }
    }
    kfree(fctx);
    return 0;
}

static void axi_rtps_snapshot_s2mm_and_rxbuf(struct axi_rtps_dev* dev,
                                             size_t transfer_len) {
    const u32* rx_words = (const u32*)dev->rx_buf;
    u32 num_words = (u32)(transfer_len / sizeof(u32));
    u32 written = 0;
    u32 first_idx = 0xFFFFFFFFU;
    u32 last_idx = 0xFFFFFFFFU;
    u32 i;

    rmb();
    dev->last_s2mm_dmacr =
        dev->regs ? dma_read(dev, XAXIDMA_S2MM_DMACR_OFFSET) : 0;
    dev->last_s2mm_dmasr =
        dev->regs ? dma_read(dev, XAXIDMA_S2MM_DMASR_OFFSET) : 0;
    dev->last_s2mm_curdesc =
        dev->regs ? dma_read(dev, XAXIDMA_S2MM_CURDESC_OFFSET) : 0;
    dev->last_s2mm_taildesc =
        dev->regs ? dma_read(dev, XAXIDMA_S2MM_TAILDESC_OFFSET) : 0;
    dev->last_rx_bd_control = dev->rx_bd ? dev->rx_bd->control : 0;
    dev->last_rx_bd_status = dev->rx_bd ? dev->rx_bd->status : 0;
    dev->rx_buf_total_words = num_words;

    (void)rx_words;
    (void)i;
    (void)written;
    (void)first_idx;
    (void)last_idx;
    dev->rx_buf_words_written = written;
    dev->rx_buf_first_mod_idx = first_idx;
    dev->rx_buf_last_mod_idx = last_idx;
}

static void axi_rtps_check_learned_macs(struct axi_rtps_dev* dev) {
    u32 rx_mac_lo, rx_mac_hi, arp_mac_lo, arp_mac_hi;
    u32 src_ip, ports;
    u8 rx_mac[6], arp_mac[6];
    bool rx_changed = false, arp_changed = false;

    if (!dev->ip_regs)
        return;

    rx_mac_lo = ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_LO_OFFSET);
    rx_mac_hi = ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_HI_OFFSET);
    arp_mac_lo = ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_LO_OFFSET);
    arp_mac_hi = ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_HI_OFFSET);

    rx_mac[0] = (u8)(rx_mac_hi >> 8);
    rx_mac[1] = (u8)(rx_mac_hi & 0xFF);
    rx_mac[2] = (u8)(rx_mac_lo >> 24);
    rx_mac[3] = (u8)(rx_mac_lo >> 16);
    rx_mac[4] = (u8)(rx_mac_lo >> 8);
    rx_mac[5] = (u8)(rx_mac_lo & 0xFF);

    arp_mac[0] = (u8)(arp_mac_hi >> 8);
    arp_mac[1] = (u8)(arp_mac_hi & 0xFF);
    arp_mac[2] = (u8)(arp_mac_lo >> 24);
    arp_mac[3] = (u8)(arp_mac_lo >> 16);
    arp_mac[4] = (u8)(arp_mac_lo >> 8);
    arp_mac[5] = (u8)(arp_mac_lo & 0xFF);

    if ((rx_mac_lo != 0 || rx_mac_hi != 0) &&
        memcmp(rx_mac, dev->last_logged_ingress_mac, 6) != 0) {
        memcpy(dev->last_logged_ingress_mac, rx_mac, 6);
        rx_changed = true;
    }

    if ((arp_mac_lo != 0 || arp_mac_hi != 0) &&
        memcmp(arp_mac, dev->last_logged_arp_mac, 6) != 0) {
        memcpy(dev->last_logged_arp_mac, arp_mac, 6);
        arp_changed = true;
    }

    if (rx_changed || arp_changed) {
        src_ip = ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_IP_OFFSET);
        ports = ioread32(dev->ip_regs + RTPS_IP_LAST_RX_PORTS_OFFSET);
        pr_info(
            "axi_rtps: [Peer Discovery] Ingress MAC: %pM, ARP MAC: %pM (Peer "
            "IP: %pI4h:%u)\n",
            dev->last_logged_ingress_mac, dev->last_logged_arp_mac, &src_ip,
            (u16)(ports >> 16));
    }
}

/*
 * S2MM Egress Transfer:
 *   Streams the full hardware-validated RTPS wire message starting at the
 * "RTPS" magic (Word 2 of the reassembly BRAM) — e.g., 4,156 B (1,039 words:
 * 60B RTPS header + 4,096B FastSample payload) — directly into the RX DMA
 * buffer.
 */
static ssize_t axi_rtps_read(struct file* file, char __user* buf, size_t count,
                             loff_t* ppos) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx->dev;
    size_t transfer_len;
    long ret;
    u32 rx_bytes;

    if (count == 0)
        return 0;

    transfer_len = min_t(size_t, count, RTPS_IP_MAX_BYTES);

    if (mutex_lock_interruptible(&dev->rx_lock))
        return -ERESTARTSYS;

    dev->pre_read_ip_status =
        dev->ip_regs ? ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET) : 0;

    /*
     * In decoupled subscriber mode, wait for an incoming packet if the RX
     * egress FSM is not already holding a completed sample in RX_EGRESS_IRQ (1)
     * or RX_EGRESS_WAIT (2).
     */
    if (dev->ip_regs) {
        u32 initial_status = dev->pre_read_ip_status;
        u8 initial_rx_st =
            (initial_status & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
            RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
        bool sample_ready = dev->rx_packet_avail ||
                            (initial_rx_st == RTPS_RX_EGRESS_WAIT) ||
                            (initial_rx_st == RTPS_RX_EGRESS_IRQ);
        if (!sample_ready) {
            ret = wait_event_interruptible_timeout(
                dev->rx_packet_waitq,
                dev->rx_packet_avail != 0 ||
                    (((ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET) &
                       RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                      RTPS_STATUS_RX_EGRESS_STATE_SHIFT) ==
                     RTPS_RX_EGRESS_WAIT) ||
                    (((ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET) &
                       RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                      RTPS_STATUS_RX_EGRESS_STATE_SHIFT) == RTPS_RX_EGRESS_IRQ),
                msecs_to_jiffies(1000));
            if (ret == 0) {
                mutex_unlock(&dev->rx_lock);
                return -ETIMEDOUT;
            } else if (ret < 0) {
                mutex_unlock(&dev->rx_lock);
                return ret;
            }
        }
        dev->rx_packet_avail = 0;
    }

    /*
     * Acquire dma_hw_lock around the ~10.4 us S2MM hardware burst and reset
     * so that XAXIDMA_CR_RESET_MASK (which resets both channels in Xilinx AXI
     * DMA) never collides with an active MM2S transfer in axi_rtps_write().
     */
    mutex_lock(&dev->dma_hw_lock);

    /* Setup S2MM Buffer Descriptor */
    memset(dev->rx_bd, 0, sizeof(*dev->rx_bd));
    dev->rx_bd->next_desc = (u32)dev->rx_bd_phys;
    dev->rx_bd->buf_addr = (u32)dev->rx_buf_phys;
    dev->rx_bd->control = transfer_len & XAXIDMA_BD_CTRL_LENGTH_MASK;
    dev->rx_bd->status = 0;

    /* Ensure memory writes to descriptor and sentinel buffer are visible to DMA
     */
    wmb();

    dev->rx_done = 0;
    dev->rx_err = 0;

    /* Rule 2a.1: Clear pending channel interrupts in DMASR before starting */
    dma_write(dev, XAXIDMA_S2MM_DMASR_OFFSET, XAXIDMA_SR_IRQ_ALL_MASK);

    /* Rule 2a.2: Program CURDESC before setting DMACR.RS = 1 */
    dma_write(dev, XAXIDMA_S2MM_CURDESC_OFFSET, (u32)dev->rx_bd_phys);

    /* Rule 2a.3: Set DMACR.RS = 1 and enable interrupts */
    dma_write(dev, XAXIDMA_S2MM_DMACR_OFFSET,
              XAXIDMA_CR_RUNSTOP_MASK | XAXIDMA_CR_IRQ_IOC_MASK |
                  XAXIDMA_CR_IRQ_ERR_MASK);

    /* Rule 2a.4: Flush memory barrier before writing TAILDESC */
    wmb();
    dma_write(dev, XAXIDMA_S2MM_TAILDESC_OFFSET, (u32)dev->rx_bd_phys);

    /* Guarantee DMA descriptor commit to memory before signalling IP */
    mb();

    /* Kick S2MM egress streaming from RTPS Fast-Path IP */
    if (dev->ip_regs) {
        int poll_us;
        u32 live_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
        u8 cur_rx_st = (live_status & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                       RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
        if (cur_rx_st == RTPS_RX_EGRESS_IRQ) {
            int ack_wait;
            /* If RX egress FSM is still holding RX_EGRESS_IRQ, ACK RX IRQ first
             * to transition to RX_EGRESS_WAIT */
            iowrite32(RTPS_STATUS_ACK_RX_IRQ,
                      dev->ip_regs + RTPS_IP_STATUS_OFFSET);
            for (ack_wait = 0; ack_wait < 32; ack_wait++) {
                live_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
                cur_rx_st = (live_status & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                            RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
                if (cur_rx_st != RTPS_RX_EGRESS_IRQ)
                    break;
            }
        }
        /*
         * Kick egress streaming using strictly Bit 1 (RTPS_STATUS_KICK_EGRESS =
         * 0x2). Never assert Bit 0 here so that if the TX FSM is in S_IDLE it
         * cannot accidentally trigger a new manual TX cycle!
         */
        iowrite32(RTPS_STATUS_KICK_EGRESS,
                  dev->ip_regs + RTPS_IP_STATUS_OFFSET);
        dev->post_kick_ip_status =
            ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);

        /*
         * Poll for S2MM completion (up to 2000 us in 1 us steps; 1039 words @
         * 100MHz = 10.4 us). Any rx_egress_state other than RX_EGRESS_RUN (3)
         * indicates egress has completed!
         */
        for (poll_us = 0; poll_us < 2000; poll_us++) {
            rmb();
            live_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
            cur_rx_st = (live_status & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                        RTPS_STATUS_RX_EGRESS_STATE_SHIFT;

            if (dev->rx_done ||
                (dev->rx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK)) {
                dev->rx_done = 1;
                break;
            }
            if (cur_rx_st != RTPS_RX_EGRESS_RUN) {
                /* IP has completed egress streaming (RX_EGRESS_RUN ->
                 * RX_EGRESS_IDLE / RX_EGRESS_IRQ) */
                break;
            }
            udelay(1);
        }

        live_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
        cur_rx_st = (live_status & RTPS_STATUS_RX_EGRESS_STATE_MASK) >>
                    RTPS_STATUS_RX_EGRESS_STATE_SHIFT;
        dev->post_50us_ip_status = live_status;
        dev->post_50us_s2mm_dmasr = dma_read(dev, XAXIDMA_S2MM_DMASR_OFFSET);
        dev->post_50us_bd_status = dev->rx_bd->status;

        if (!dev->rx_done) {
            if ((dev->post_50us_bd_status & XAXIDMA_BD_STS_CMPLT_MASK) ||
                (dev->post_50us_s2mm_dmasr & XAXIDMA_SR_IRQ_IOC_MASK)) {
                dma_write(dev, XAXIDMA_S2MM_DMASR_OFFSET,
                          dev->post_50us_s2mm_dmasr & XAXIDMA_SR_IRQ_ALL_MASK);
                dev->rx_done = 1;
            } else if (cur_rx_st != RTPS_RX_EGRESS_RUN) {
                /*
                 * TLAST-unwired fallback: IP has completed egress streaming to
                 * DDR. Wait for any in-flight MM2S burst to complete before
                 * issuing XAXIDMA_CR_RESET_MASK (which is a global dual-channel
                 * reset in Xilinx AXI DMA hardware).
                 */
                if (dev->tx_in_flight) {
                    int tx_wait_us;
                    for (tx_wait_us = 0; tx_wait_us < 100; tx_wait_us++) {
                        rmb();
                        if (dev->tx_done ||
                            (dev->tx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK)) {
                            dev->tx_done = 1;
                            dev->tx_in_flight = 0;
                            wake_up_interruptible(&dev->tx_waitq);
                            break;
                        }
                        udelay(1);
                    }
                }
                axi_dma_reset_s2mm(dev);
                dev->rx_done = 1;
            }
        }

        if (cur_rx_st == RTPS_RX_EGRESS_WAIT ||
            cur_rx_st == RTPS_RX_EGRESS_IRQ) {
            dev->rx_packet_avail = 1;
        }
        axi_rtps_snapshot_s2mm_and_rxbuf(dev, transfer_len);
    }

    mutex_unlock(&dev->dma_hw_lock);

    /* Wait for S2MM completion interrupt if not already completed above */
    if (!dev->rx_done) {
        ret = wait_event_interruptible_timeout(dev->rx_waitq, dev->rx_done != 0,
                                               msecs_to_jiffies(3000));
        axi_rtps_snapshot_s2mm_and_rxbuf(dev, transfer_len);
    } else {
        ret = 1;
    }

    if (ret == 0) {
        u32 live_ip_status =
            dev->ip_regs ? ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET) : 0;
        u32 live_ip_ctrl =
            dev->ip_regs ? ioread32(dev->ip_regs + RTPS_IP_CTRL_OFFSET) : 0;
        u32 tx_samples =
            dev->ip_regs
                ? ioread32(dev->ip_regs + RTPS_IP_STAT_TX_SAMPLES_OFFSET)
                : 0;
        u32 rx_samples =
            dev->ip_regs
                ? ioread32(dev->ip_regs + RTPS_IP_STAT_RX_SAMPLES_OFFSET)
                : 0;
        u32 rtps_words = dev->ip_regs
                           ? ioread32(dev->ip_regs + RTPS_IP_LAST_RX_RTPS_WORDS)
                           : 0;

        pr_err(
            "axi_rtps: ==================== S2MM WAIT TIMED OUT "
            "====================\n");
        pr_err(
            "axi_rtps: [Timeline] PreWrite=0x%08x(S%u) -> ISR_Pre=0x%08x(S%u) "
            "-> ISR_Post=0x%08x(S%u,polls=%u) -> PostWrite=0x%08x(S%u)\n",
            dev->pre_write_ip_status,
            (dev->pre_write_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            dev->isr_pre_ack_ip_status,
            (dev->isr_pre_ack_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            dev->isr_post_ack_ip_status,
            (dev->isr_post_ack_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            dev->isr_ack_polls, dev->post_write_ip_status,
            (dev->post_write_ip_status & RTPS_STATUS_STATE_MASK) >> 1);
        pr_err(
            "axi_rtps: [Timeline] PreRead=0x%08x(S%u) -> PostKick=0x%08x(S%u) "
            "-> Post50us=0x%08x(S%u) -> Timeout=0x%08x(S%u)\n",
            dev->pre_read_ip_status,
            (dev->pre_read_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            dev->post_kick_ip_status,
            (dev->post_kick_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            dev->post_50us_ip_status,
            (dev->post_50us_ip_status & RTPS_STATUS_STATE_MASK) >> 1,
            live_ip_status, (live_ip_status & RTPS_STATUS_STATE_MASK) >> 1);
        pr_err(
            "axi_rtps: [IP CSRs ] CTRL=0x%08x, TX_Samples=%u, RX_Samples=%u, "
            "Latest_RTPS_Words=%u\n",
            live_ip_ctrl, tx_samples, rx_samples, rtps_words);
        if (dev->ip_regs) {
            u32 rx_mac_lo =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_LO_OFFSET);
            u32 rx_mac_hi =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_HI_OFFSET);
            u32 arp_mac_lo =
                ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_LO_OFFSET);
            u32 arp_mac_hi =
                ioread32(dev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_HI_OFFSET);
            u32 last_src_ip =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_SRC_IP_OFFSET);
            u32 last_ports =
                ioread32(dev->ip_regs + RTPS_IP_LAST_RX_PORTS_OFFSET);
            u8 rx_mac[6], arp_mac[6];
            rx_mac[0] = (u8)(rx_mac_hi >> 8);
            rx_mac[1] = (u8)(rx_mac_hi & 0xFF);
            rx_mac[2] = (u8)(rx_mac_lo >> 24);
            rx_mac[3] = (u8)(rx_mac_lo >> 16);
            rx_mac[4] = (u8)(rx_mac_lo >> 8);
            rx_mac[5] = (u8)(rx_mac_lo & 0xFF);
            arp_mac[0] = (u8)(arp_mac_hi >> 8);
            arp_mac[1] = (u8)(arp_mac_hi & 0xFF);
            arp_mac[2] = (u8)(arp_mac_lo >> 24);
            arp_mac[3] = (u8)(arp_mac_lo >> 16);
            arp_mac[4] = (u8)(arp_mac_lo >> 8);
            arp_mac[5] = (u8)(arp_mac_lo & 0xFF);
            pr_err(
                "axi_rtps: [Peer Info] Ingress MAC: %pM, ARP MAC: %pM, Peer "
                "IP: %pI4h:%u\n",
                rx_mac, arp_mac, &last_src_ip, (u16)(last_ports >> 16));
        }
        pr_err(
            "axi_rtps: [S2MM DMA] DMACR=0x%08x, DMASR=0x%08x (50us: 0x%08x), "
            "CURDESC=0x%08x, TAILDESC=0x%08x (bd_phys=0x%08x)\n",
            dev->last_s2mm_dmacr, dev->last_s2mm_dmasr,
            dev->post_50us_s2mm_dmasr, dev->last_s2mm_curdesc,
            dev->last_s2mm_taildesc, (u32)dev->rx_bd_phys);
        pr_err(
            "axi_rtps: [S2MM BD ] CTRL=0x%08x (%zu B), STS=0x%08x (50us: "
            "0x%08x), IRQs(tx=%u[v%d], rx=%u[v%d], ip=%u[v%d])\n",
            dev->last_rx_bd_control, transfer_len, dev->last_rx_bd_status,
            dev->post_50us_bd_status, dev->irq_cnt_tx, dev->tx_virq,
            dev->irq_cnt_rx, dev->rx_virq, dev->irq_cnt_ip, dev->ip_virq);
        pr_err(
            "axi_rtps: [DDR Scan] Written=%u/%u words (first_idx=%u, "
            "last_idx=%u) w[0]=0x%08x w[1]=0x%08x w[2]=0x%08x w[8]=0x%08x "
            "w[14]=0x%08x w[15]=0x%08x w[last]=0x%08x\n",
            dev->rx_buf_words_written, dev->rx_buf_total_words,
            dev->rx_buf_first_mod_idx, dev->rx_buf_last_mod_idx,
            dev->rx_buf_sample_words[0], dev->rx_buf_sample_words[1],
            dev->rx_buf_sample_words[2], dev->rx_buf_sample_words[3],
            dev->rx_buf_sample_words[4], dev->rx_buf_sample_words[5],
            dev->rx_buf_sample_words[6]);
        pr_err(
            "axi_rtps: "
            "=============================================================\n");

        axi_dma_reset_s2mm(dev);
        mutex_unlock(&dev->rx_lock);
        return -ETIMEDOUT;
    } else if (ret < 0) {
        mutex_unlock(&dev->rx_lock);
        return ret;
    }

    if (dev->rx_err || (dev->rx_bd->status & XAXIDMA_BD_STS_ERROR_MASK)) {
        pr_err("axi_rtps: S2MM hardware transfer error\n");
        mutex_unlock(&dev->rx_lock);
        return -EIO;
    }

    rmb();
    rx_bytes = dev->rx_bd->status & XAXIDMA_BD_STS_ACTUAL_LEN_MASK;
    if (rx_bytes == 0)
        rx_bytes = transfer_len;

    /* Check and log learned MACs if updated from peer */
    axi_rtps_check_learned_macs(dev);

    /* Rule 2b: Zero-Copy check: bypass copy_to_user() if user pointer is inside
     * mmap'd VMA */
    if (buf != NULL &&
        !(dev->rx_user_addr && (unsigned long)buf >= dev->rx_user_addr &&
          (unsigned long)buf < dev->rx_user_addr + XAXIDMA_DEFAULT_BUF_SIZE)) {
        if (copy_to_user(buf, dev->rx_buf, rx_bytes)) {
            mutex_unlock(&dev->rx_lock);
            return -EFAULT;
        }
    }

    mutex_unlock(&dev->rx_lock);
    return rx_bytes;
}

/*
 * MM2S Ingress Transfer:
 *   Streams 4,096 B (1,024 words) FastSample payload from FpgaTransport_send()
 * into tx_sample_bram -> hardware prepends RTPS + INFO_TS + DATA + CDR_LE,
 * fragments into 3 IPv4 packets, reassembles & filters peer Feedback, and
 * raises ip_done_irq.
 */
static ssize_t axi_rtps_write(struct file* file, const char __user* buf,
                              size_t count, loff_t* ppos) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx->dev;
    size_t transfer_len;
    size_t num_words;
    u32 crc;
    long ret;

    if (count == 0)
        return 0;

    transfer_len = min_t(size_t, count, RTPS_IP_MAX_BYTES);
    num_words = transfer_len / sizeof(u32);

    if (mutex_lock_interruptible(&dev->tx_lock))
        return -ERESTARTSYS;

    /* Rule 2b: Zero-Copy check: bypass copy_from_user() if user pointer is
     * inside mmap'd VMA */
    if (buf != NULL &&
        !(dev->tx_user_addr && (unsigned long)buf >= dev->tx_user_addr &&
          (unsigned long)buf < dev->tx_user_addr + XAXIDMA_DEFAULT_BUF_SIZE)) {
        if (copy_from_user(dev->tx_buf, buf, transfer_len)) {
            mutex_unlock(&dev->tx_lock);
            return -EFAULT;
        }
    }

    if (!dev->ip_regs) {
        pr_err("axi_rtps: RTPS Fast-Path IP registers not mapped\n");
        mutex_unlock(&dev->tx_lock);
        return -ENODEV;
    }

    /* Block subsequent writes until the previous PL TX wire cycle completes
     * (tx_ip_done) */
    if (!READ_ONCE(dev->tx_ip_done)) {
        ret = wait_event_interruptible_timeout(dev->tx_ip_waitq,
                                               READ_ONCE(dev->tx_ip_done) != 0,
                                               msecs_to_jiffies(1000));
        if (ret == 0) {
            u32 status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
            u8 cur_st = (status & RTPS_STATUS_STATE_MASK) >> 1;
            pr_err(
                "axi_rtps: previous RTPS cycle wait timed out (status: 0x%08x "
                "[State %u], pre_write: 0x%08x)\n",
                status, cur_st, dev->pre_write_ip_status);
            if (cur_st != 0)
                iowrite32(1, dev->ip_regs + RTPS_IP_TRIGGER_OFFSET);
            dev->tx_ip_done = 1;
            mutex_unlock(&dev->tx_lock);
            return -ETIMEDOUT;
        } else if (ret < 0) {
            mutex_unlock(&dev->tx_lock);
            return ret;
        }
    }

    if (!dev->bypass_crc) {
        crc = calc_crc32((const u32*)dev->tx_buf, num_words);
    } else {
        crc = 0;
    }

    mutex_lock(&dev->dma_hw_lock);

    dev->last_ip_status = 0;
    dev->pre_write_ip_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);
    dev->isr_pre_ack_ip_status = 0;
    dev->isr_post_ack_ip_status = 0;
    dev->isr_ack_polls = 0;
    dev->post_write_ip_status = 0;
    dev->tx_ip_done = 0;
    dev->crc_err = 0;
    dev->no_match_err = 0;
    dev->csum_err = 0;
    dev->tx_done = 0;
    dev->tx_err = 0;
    dev->tx_in_flight = 1;

    /* Rule 1a: Program expected CRC into IP (does NOT leave S_IDLE) */
    iowrite32(crc, dev->ip_regs + RTPS_IP_CRC_OFFSET);

    /* Setup MM2S Buffer Descriptor */
    memset(dev->tx_bd, 0, sizeof(*dev->tx_bd));
    dev->tx_bd->next_desc = (u32)dev->tx_bd_phys;
    dev->tx_bd->buf_addr = (u32)dev->tx_buf_phys;
    dev->tx_bd->control = (transfer_len & XAXIDMA_BD_CTRL_LENGTH_MASK) |
                          XAXIDMA_BD_CTRL_TXSOF_MASK |
                          XAXIDMA_BD_CTRL_TXEOF_MASK;
    dev->tx_bd->status = 0;
    wmb();

    /* Rule 2a.1: Clear pending TX interrupts in DMASR before starting */
    dma_write(dev, XAXIDMA_MM2S_DMASR_OFFSET, XAXIDMA_SR_IRQ_ALL_MASK);

    /* Rule 2a.2: Program CURDESC before DMACR.RS = 1 */
    dma_write(dev, XAXIDMA_MM2S_CURDESC_OFFSET, (u32)dev->tx_bd_phys);

    /* Rule 2a.3: Set DMACR.RS = 1 and enable interrupts */
    dma_write(dev, XAXIDMA_MM2S_DMACR_OFFSET,
              XAXIDMA_CR_RUNSTOP_MASK | XAXIDMA_CR_IRQ_IOC_MASK |
                  XAXIDMA_CR_IRQ_ERR_MASK);

    /* Rule 2a.4: Flush memory barrier before writing TAILDESC */
    wmb();
    dma_write(dev, XAXIDMA_MM2S_TAILDESC_OFFSET, (u32)dev->tx_bd_phys);

    /*
     * Poll up to 50 us for the 10.2 us MM2S burst (1,024 words @ 100 MHz) to
     * complete while holding dma_hw_lock.
     */
    {
        int poll_us;
        for (poll_us = 0; poll_us < 50; poll_us++) {
            rmb();
            if (dev->tx_done ||
                (dev->tx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK)) {
                dev->tx_done = 1;
                dev->tx_in_flight = 0;
                break;
            }
            udelay(1);
        }
    }

    mutex_unlock(&dev->dma_hw_lock);

    /* Wait for MM2S DMA transfer completion if not already finished above */
    if (!dev->tx_done) {
        ret = wait_event_interruptible_timeout(
            dev->tx_waitq,
            dev->tx_done != 0 ||
                (dev->tx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK),
            msecs_to_jiffies(3000));
        if (dev->tx_bd->status & XAXIDMA_BD_STS_CMPLT_MASK)
            ret = 1;
    } else {
        ret = 1;
    }
    dev->tx_in_flight = 0;

    if (ret == 0) {
        pr_err(
            "axi_rtps: MM2S TX DMA timed out (DMASR: 0x%08x, BD STS: 0x%08x)\n",
            dma_read(dev, XAXIDMA_MM2S_DMASR_OFFSET), dev->tx_bd->status);
        mutex_lock(&dev->dma_hw_lock);
        axi_dma_reset_mm2s(dev);
        mutex_unlock(&dev->dma_hw_lock);
        dev->tx_ip_done = 1;
        mutex_unlock(&dev->tx_lock);
        return -ETIMEDOUT;
    } else if (ret < 0) {
        dev->tx_ip_done = 1;
        mutex_unlock(&dev->tx_lock);
        return ret;
    }

    if (dev->tx_err || (dev->tx_bd->status & XAXIDMA_BD_STS_ERROR_MASK)) {
        pr_err("axi_rtps: MM2S hardware transfer error\n");
        dev->tx_ip_done = 1;
        mutex_unlock(&dev->tx_lock);
        return -EIO;
    }

    /* Return immediately after MM2S DMA completes; next write() waits on
     * tx_ip_done */
    dev->post_write_ip_status = ioread32(dev->ip_regs + RTPS_IP_STATUS_OFFSET);

    if (dev->crc_err) {
        pr_err("axi_rtps: RTPS IP reported DMA0 CRC-32 error\n");
        mutex_unlock(&dev->tx_lock);
        return -EBADMSG;
    }
    if (dev->no_match_err) {
        pr_err(
            "axi_rtps: RTPS IP reported ERR_NO_MATCH (endpoint disabled or "
            "watchdog expired)\n");
        mutex_unlock(&dev->tx_lock);
        return -ENOTCONN;
    }

    mutex_unlock(&dev->tx_lock);
    return transfer_len;
}

/* Rule 2b: MMAP Interface: Map small TX/RX or per-endpoint DDR rings directly
 * to user space */
static int axi_rtps_mmap(struct file* file, struct vm_area_struct* vma) {
    struct axi_rtps_file_ctx* fctx = file->private_data;
    struct axi_rtps_dev* dev = fctx->dev;
    unsigned long size = vma->vm_end - vma->vm_start;
    unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;
    int ep;

    if (offset == AXI_DMA_MMAP_TX_OFFSET) {
        if (size > XAXIDMA_DEFAULT_BUF_SIZE)
            return -EINVAL;
        dev->tx_user_addr = vma->vm_start;
        return dma_mmap_coherent(&dev->pdev->dev, vma, dev->tx_buf,
                                 dev->tx_buf_phys, XAXIDMA_DEFAULT_BUF_SIZE);
    } else if (offset == AXI_DMA_MMAP_RX_OFFSET) {
        if (size > XAXIDMA_DEFAULT_BUF_SIZE)
            return -EINVAL;
        dev->rx_user_addr = vma->vm_start;
        vma->vm_pgoff = 0;
        return dma_mmap_coherent(&dev->pdev->dev, vma, dev->rx_buf,
                                 dev->rx_buf_phys, XAXIDMA_DEFAULT_BUF_SIZE);
    }

    for (ep = 0; ep < RTPS_MAX_ENDPOINTS; ep++) {
        if (offset == AXI_DMA_MMAP_TX_RING_OFFSET(ep)) {
            struct rtps_ddr_ring* r = &dev->tx_rings[ep];
            if (!r->active || size > r->total_size)
                return -EINVAL;
            vma->vm_pgoff = 0;
            return dma_mmap_coherent(&dev->pdev->dev, vma, r->buf, r->phys,
                                     r->total_size);
        }
        if (offset == AXI_DMA_MMAP_RX_RING_OFFSET(ep)) {
            struct rtps_ddr_ring* r = &dev->rx_rings[ep];
            if (!r->active || size > r->total_size)
                return -EINVAL;
            vma->vm_pgoff = 0;
            return dma_mmap_coherent(&dev->pdev->dev, vma, r->buf, r->phys,
                                     r->total_size);
        }
    }

    dev_err(&dev->pdev->dev, "mmap: invalid offset 0x%lx\n", offset);
    return -EINVAL;
}

static const struct file_operations axi_rtps_fops = {
    .owner = THIS_MODULE,
    .open = axi_rtps_open,
    .release = axi_rtps_release,
    .read = axi_rtps_read,
    .write = axi_rtps_write,
    .mmap = axi_rtps_mmap,
    .unlocked_ioctl = axi_rtps_unlocked_ioctl,
};

/* Sysfs attribute: /sys/class/axi_dma/axi_dma_dev/learned_macs */
static ssize_t learned_macs_show(struct device* dev,
                                 struct device_attribute* attr, char* buf) {
    struct axi_rtps_dev* dmadev = dev_get_drvdata(dev->parent);
    u32 rx_mac_lo, rx_mac_hi, arp_mac_lo, arp_mac_hi;
    u32 src_ip, ports, meta;
    u8 rx_mac[6], arp_mac[6];

    if (!dmadev || !dmadev->ip_regs)
        return -ENODEV;

    rx_mac_lo = ioread32(dmadev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_LO_OFFSET);
    rx_mac_hi = ioread32(dmadev->ip_regs + RTPS_IP_LAST_RX_SRC_MAC_HI_OFFSET);
    arp_mac_lo = ioread32(dmadev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_LO_OFFSET);
    arp_mac_hi = ioread32(dmadev->ip_regs + RTPS_IP_ARP_CLIENT_MAC_HI_OFFSET);
    src_ip = ioread32(dmadev->ip_regs + RTPS_IP_LAST_RX_SRC_IP_OFFSET);
    ports = ioread32(dmadev->ip_regs + RTPS_IP_LAST_RX_PORTS_OFFSET);
    meta = ioread32(dmadev->ip_regs + RTPS_IP_LAST_RX_META_OFFSET);

    rx_mac[0] = (u8)(rx_mac_hi >> 8);
    rx_mac[1] = (u8)(rx_mac_hi & 0xFF);
    rx_mac[2] = (u8)(rx_mac_lo >> 24);
    rx_mac[3] = (u8)(rx_mac_lo >> 16);
    rx_mac[4] = (u8)(rx_mac_lo >> 8);
    rx_mac[5] = (u8)(rx_mac_lo & 0xFF);

    arp_mac[0] = (u8)(arp_mac_hi >> 8);
    arp_mac[1] = (u8)(arp_mac_hi & 0xFF);
    arp_mac[2] = (u8)(arp_mac_lo >> 24);
    arp_mac[3] = (u8)(arp_mac_lo >> 16);
    arp_mac[4] = (u8)(arp_mac_lo >> 8);
    arp_mac[5] = (u8)(arp_mac_lo & 0xFF);

    return scnprintf(buf, PAGE_SIZE,
                     "Ingress Learned MAC: %pM\n"
                     "ARP Learned MAC:     %pM\n"
                     "Last RX Peer IP:     %pI4h:%u (Reader CAM Slot %u)\n",
                     rx_mac, arp_mac, &src_ip, (u16)(ports >> 16),
                     meta & 0x03U);
}
static DEVICE_ATTR_RO(learned_macs);

static int axi_rtps_probe(struct platform_device* pdev) {
    struct device* dev = &pdev->dev;
    struct axi_rtps_dev* dmadev = &rtps_device;
    struct resource* res0;
    struct resource* res1;
    int ret;

    dmadev->pdev = pdev;

    mutex_init(&dmadev->tx_lock);
    mutex_init(&dmadev->rx_lock);
    mutex_init(&dmadev->dma_hw_lock);
    mutex_init(&dmadev->ring_cfg_lock);
    atomic_set(&dmadev->open_count, 0);
    init_waitqueue_head(&dmadev->tx_waitq);
    init_waitqueue_head(&dmadev->rx_waitq);
    init_waitqueue_head(&dmadev->tx_ip_waitq);
    init_waitqueue_head(&dmadev->rx_packet_waitq);
    {
        int ep_i;
        for (ep_i = 0; ep_i < RTPS_MAX_ENDPOINTS; ep_i++) {
            mutex_init(&dmadev->ep_tx_lock[ep_i]);
            mutex_init(&dmadev->ep_rx_lock[ep_i]);
            init_waitqueue_head(&dmadev->large_tx_waitq[ep_i]);
            init_waitqueue_head(&dmadev->sub_rx_waitq[ep_i]);
        }
    }

    res0 = platform_get_resource(pdev, IORESOURCE_MEM, 0);
    if (!res0) {
        dev_err(dev, "failed to get DMA memory resource\n");
        return -ENODEV;
    }

    dmadev->regs = devm_ioremap_resource(dev, res0);
    if (IS_ERR(dmadev->regs)) {
        dev_err(dev, "failed to ioremap DMA registers\n");
        return PTR_ERR(dmadev->regs);
    }

    res1 = platform_get_resource(pdev, IORESOURCE_MEM, 1);
    if (res1) {
        dmadev->ip_regs = devm_ioremap_resource(dev, res1);
        if (IS_ERR(dmadev->ip_regs)) {
            dev_err(dev, "failed to ioremap RTPS Fast-Path IP registers\n");
            return PTR_ERR(dmadev->ip_regs);
        }
        dmadev->ip_regs_allocated = false;
    } else {
        dmadev->ip_regs =
            ioremap(RTPS_IP_DEFAULT_BASEADDR, RTPS_IP_DEFAULT_REG_SIZE);
        if (!dmadev->ip_regs) {
            dev_err(dev, "failed to ioremap static RTPS IP window\n");
            return -ENOMEM;
        }
        dmadev->ip_regs_allocated = true;
    }

    dmadev->rx_virq = platform_get_irq_byname(pdev, "rx");
    if (dmadev->rx_virq < 0) {
        dmadev->rx_virq = platform_get_irq(pdev, 0);
        if (dmadev->rx_virq < 0) {
            dmadev->rx_virq = map_gic_spi(XAXIDMA_DEFAULT_RX_IRQ);
            if (dmadev->rx_virq < 0) {
                ret = dmadev->rx_virq;
                goto err_unmap_ip;
            }
        }
    }

    dmadev->tx_virq = platform_get_irq_byname(pdev, "tx");
    if (dmadev->tx_virq < 0) {
        dmadev->tx_virq = platform_get_irq(pdev, 1);
        if (dmadev->tx_virq < 0) {
            dmadev->tx_virq = map_gic_spi(XAXIDMA_DEFAULT_TX_IRQ);
        }
    }

    dmadev->ip_virq = platform_get_irq_byname(pdev, "ip_done");
    if (dmadev->ip_virq < 0) {
        dmadev->ip_virq = platform_get_irq(pdev, 2);
        if (dmadev->ip_virq < 0) {
            dmadev->ip_virq = map_gic_spi(RTPS_IP_DEFAULT_IRQ);
            if (dmadev->ip_virq < 0) {
                ret = dmadev->ip_virq;
                goto err_unmap_ip;
            }
        }
    }

    ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
    if (ret) {
        pdev->dev.coherent_dma_mask = DMA_BIT_MASK(32);
        pdev->dev.dma_mask = &pdev->dev.coherent_dma_mask;
    }

    dmadev->tx_bd = dma_alloc_coherent(dev, sizeof(struct axi_dma_bd),
                                       &dmadev->tx_bd_phys, GFP_KERNEL);
    dmadev->rx_bd = dma_alloc_coherent(dev, sizeof(struct axi_dma_bd),
                                       &dmadev->rx_bd_phys, GFP_KERNEL);
    dmadev->tx_buf = dma_alloc_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE,
                                        &dmadev->tx_buf_phys, GFP_KERNEL);
    dmadev->rx_buf = dma_alloc_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE,
                                        &dmadev->rx_buf_phys, GFP_KERNEL);

    if (!dmadev->tx_bd || !dmadev->rx_bd || !dmadev->tx_buf ||
        !dmadev->rx_buf) {
        ret = -ENOMEM;
        goto err_free_dma_buffers;
    }

    ret = alloc_chrdev_region(&dmadev->dev_num, 0, 1, XILINX_RTPS_DEV_NAME);
    if (ret < 0)
        goto err_free_dma_buffers;

    cdev_init(&dmadev->cdev, &axi_rtps_fops);
    dmadev->cdev.owner = THIS_MODULE;
    ret = cdev_add(&dmadev->cdev, dmadev->dev_num, 1);
    if (ret < 0)
        goto err_unregister_chrdev;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 4, 0)
    dmadev->class = class_create(XILINX_RTPS_CLASS_NAME);
#else
    dmadev->class = class_create(THIS_MODULE, XILINX_RTPS_CLASS_NAME);
#endif
    if (IS_ERR(dmadev->class)) {
        ret = PTR_ERR(dmadev->class);
        goto err_cdev_del;
    }

    dmadev->device = device_create(dmadev->class, dev, dmadev->dev_num, NULL,
                                   XILINX_RTPS_DEV_NAME);
    if (IS_ERR(dmadev->device)) {
        ret = PTR_ERR(dmadev->device);
        goto err_class_destroy;
    }

    if (device_create_file(dmadev->device, &dev_attr_learned_macs))
        dev_warn(dev, "failed to create learned_macs sysfs attribute\n");

#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 9, 0)
    tasklet_setup(&dmadev->tx_ip_tasklet, axi_rtps_tx_ip_tasklet);
    tasklet_setup(&dmadev->rx_ip_tasklet, axi_rtps_rx_ip_tasklet);
#else
    tasklet_init(&dmadev->tx_ip_tasklet, axi_rtps_tx_ip_tasklet,
                 (unsigned long)dmadev);
    tasklet_init(&dmadev->rx_ip_tasklet, axi_rtps_rx_ip_tasklet,
                 (unsigned long)dmadev);
#endif

    ret = request_irq(dmadev->rx_virq, axi_rtps_dma_rx_isr, IRQF_SHARED,
                      "axi_rtps_dma_rx", dmadev);
    if (ret)
        goto err_device_destroy;

    if (dmadev->tx_virq > 0) {
        ret = request_irq(dmadev->tx_virq, axi_rtps_dma_tx_isr, IRQF_SHARED,
                          "axi_rtps_dma_tx", dmadev);
        if (ret)
            dev_warn(dev, "could not request TX IRQ %d\n", dmadev->tx_virq);
    }

    if (dmadev->ip_virq > 0) {
        ret = request_irq(dmadev->ip_virq, axi_rtps_ip_isr, IRQF_SHARED,
                          "rtps_ip_done", dmadev);
        if (ret)
            goto err_free_rx_irq;
    }

    ret = axi_dma_reset(dmadev);
    if (ret)
        goto err_free_ip_irq;

    /* Default to asynchronous decoupled Pub/Sub mode & full RTPS wire-message
     * ingress */
    dmadev->tx_ip_frag_mode = 0;
    dmadev->frag_size_bytes = 1400U;
    dmadev->bypass_crc = 1;
    dmadev->tx_ip_done = 1;
    if (dmadev->ip_regs) {
        /* Default to physical wire enabled (RTPS_CTRL_EMU_EN = 0) so ARP and
         * Ping work immediately */
        u32 default_ctrl =
            RTPS_CTRL_ENABLE | (1U << RTPS_CTRL_NUM_WRITERS_SHIFT);
        iowrite32(default_ctrl, dmadev->ip_regs + RTPS_IP_CTRL_OFFSET);
        iowrite32(dmadev->frag_size_bytes,
                  dmadev->ip_regs + RTPS_IP_FRAG_SIZE_OFFSET);

        /* Initialize Local Participant Identity: IP 192.168.1.10 and MAC
         * 02:00:5E:10:00:01 */
        iowrite32(0xC0A8010AU, dmadev->ip_regs + RTPS_IP_LOCAL_IP_OFFSET);
        iowrite32(0x5E100001U, dmadev->ip_regs + RTPS_IP_LOCAL_MAC_LO_OFFSET);
        iowrite32((0x0101U << 16) | 0x0200U,
                  dmadev->ip_regs + RTPS_IP_LOCAL_MAC_HI_OFFSET);
    }

    platform_set_drvdata(pdev, dmadev);

    dev_info(dev,
             "Hybrid RTPS v2.x Fast-Path & Transport Plugin DMA Driver "
             "initialized: DMA at 0x%pa, IP at 0x%p\n",
             &res0->start, dmadev->ip_regs);
    return 0;

err_free_ip_irq:
    if (dmadev->ip_virq > 0)
        free_irq(dmadev->ip_virq, dmadev);
err_free_rx_irq:
    if (dmadev->tx_virq > 0)
        free_irq(dmadev->tx_virq, dmadev);
    free_irq(dmadev->rx_virq, dmadev);
    tasklet_kill(&dmadev->tx_ip_tasklet);
    tasklet_kill(&dmadev->rx_ip_tasklet);
err_device_destroy:
    device_remove_file(dmadev->device, &dev_attr_learned_macs);
    device_destroy(dmadev->class, dmadev->dev_num);
err_class_destroy:
    class_destroy(dmadev->class);
err_cdev_del:
    cdev_del(&dmadev->cdev);
err_unregister_chrdev:
    unregister_chrdev_region(dmadev->dev_num, 1);
err_free_dma_buffers:
    if (dmadev->tx_bd)
        dma_free_coherent(dev, sizeof(struct axi_dma_bd), dmadev->tx_bd,
                          dmadev->tx_bd_phys);
    if (dmadev->rx_bd)
        dma_free_coherent(dev, sizeof(struct axi_dma_bd), dmadev->rx_bd,
                          dmadev->rx_bd_phys);
    if (dmadev->tx_buf)
        dma_free_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE, dmadev->tx_buf,
                          dmadev->tx_buf_phys);
    if (dmadev->rx_buf)
        dma_free_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE, dmadev->rx_buf,
                          dmadev->rx_buf_phys);
err_unmap_ip:
    if (dmadev->ip_regs && dmadev->ip_regs_allocated)
        iounmap(dmadev->ip_regs);
    return ret;
}

static int axi_rtps_remove(struct platform_device* pdev) {
    struct axi_rtps_dev* dmadev = platform_get_drvdata(pdev);
    struct device* dev = &pdev->dev;

    axi_dma_reset(dmadev);

    if (dmadev->ip_virq > 0)
        free_irq(dmadev->ip_virq, dmadev);
    if (dmadev->tx_virq > 0)
        free_irq(dmadev->tx_virq, dmadev);
    if (dmadev->rx_virq > 0)
        free_irq(dmadev->rx_virq, dmadev);

    tasklet_kill(&dmadev->tx_ip_tasklet);
    tasklet_kill(&dmadev->rx_ip_tasklet);

    device_remove_file(dmadev->device, &dev_attr_learned_macs);
    device_destroy(dmadev->class, dmadev->dev_num);
    class_destroy(dmadev->class);
    cdev_del(&dmadev->cdev);
    unregister_chrdev_region(dmadev->dev_num, 1);

    if (dmadev->tx_bd)
        dma_free_coherent(dev, sizeof(struct axi_dma_bd), dmadev->tx_bd,
                          dmadev->tx_bd_phys);
    if (dmadev->rx_bd)
        dma_free_coherent(dev, sizeof(struct axi_dma_bd), dmadev->rx_bd,
                          dmadev->rx_bd_phys);
    if (dmadev->tx_buf)
        dma_free_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE, dmadev->tx_buf,
                          dmadev->tx_buf_phys);
    if (dmadev->rx_buf)
        dma_free_coherent(dev, XAXIDMA_DEFAULT_BUF_SIZE, dmadev->rx_buf,
                          dmadev->rx_buf_phys);

    if (dmadev->ip_regs && dmadev->ip_regs_allocated)
        iounmap(dmadev->ip_regs);

    return 0;
}

static const struct of_device_id axi_rtps_of_match[] = {
    {.compatible = "xlnx,axi-dma-custom"},
    {},
};
MODULE_DEVICE_TABLE(of, axi_rtps_of_match);

static struct platform_driver axi_rtps_driver = {
    .driver =
        {
            .name = "axi_dma_custom",
            .of_match_table = axi_rtps_of_match,
        },
    .probe = axi_rtps_probe,
    .remove = axi_rtps_remove,
};

module_platform_driver(axi_rtps_driver);
