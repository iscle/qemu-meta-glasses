/*
 * Qualcomm SAR2130P ("Aurora", Snapdragon AR2 class) SoC emulation
 *
 * Addresses and interrupt numbers come from the device tree and boot
 * firmware shipped for the part and from the upstream Linux sar2130p.dtsi.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "hw/arm/bsa.h"
#include "hw/arm/qcom_sar2130p.h"
#include "hw/char/qcom_geni_se.h"
#include "hw/dma/qcom_gpi.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/intc/arm_gicv3.h"
#include "hw/misc/qcom_clkctl.h"
#include "hw/pci-host/qcom_pcie.h"
#include "hw/misc/qcom_regbank.h"
#include "hw/misc/qcom_simple.h"
#include "hw/gpio/qcom_tlmm.h"
#include "hw/misc/qcom_pdc.h"
#include "hw/misc/qcom_rpmh.h"
#include "hw/misc/qcom_ice.h"
#include "hw/misc/qcom_rpmh_rsc.h"
#include "hw/misc/qcom_apss.h"
#include "hw/misc/qcom_hwkm.h"
#include "hw/misc/qcom_tme.h"
#include "hw/misc/qcom_ipcc.h"
#include "hw/misc/qcom_qdsp6ss.h"
#include "hw/misc/qcom_tcsr_mutex.h"
#include "hw/misc/qcom_tsens.h"
#include "hw/display/qcom_adreno.h"
#include "hw/display/qcom_mdss.h"
#include "hw/misc/qcom_vmidmt.h"
#include "hw/misc/qcom_xpu.h"
#include "hw/sd/qcom_sdhci.h"
#include "hw/core/split-irq.h"
#include "hw/timer/arm_mmio_gtimer.h"
#include "hw/watchdog/wdt_qcom_kpss.h"
#include "hw/usb/qcom_dwc3.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/arm/cpu-qom.h"
#include "target/arm/gtimer.h"

#include "qcom_sar2130p_clk.h.inc"

/* Clock of the always-on processor, assumed */
#define AOP_HZ                  100000000
#define GPU_BASE                0x03d00000
/* The lower one of the rates in the device tree */
#define GMU_HZ                  220000000
#define GPUCC_CX_GDSCR          0x9108

#define GICD_BASE               0x17200000
#define GICA_BASE               0x17210000
#define GICR_BASE               0x17260000
#define MEMTIMER_BASE           0x17420000
#define PCIE_PARF_BASE          0x01c00000
#define PCIE_PHY_BASE           0x01c06000
#define PCIE_CORE_BASE          0x60000000
#define PCIE_CONFIG_BASE        0x60100000
#define PCIE_MEM_BASE           0x60200000
#define PCIE_MEM_SIZE           0x03e00000
#define SPMI_BASE               0x0c400000
#define SPMI_CHANNELS_BASE      0x0c500000

/* CPU cluster clocks: core and L3 PLLs, each followed by its source select */
static const QcomClkEntry sar2130p_apss_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0000, .opmode = 0x30 },
    { .type = QCOM_CLK_RCG, .reg = 0x1018 },
    { .type = QCOM_CLK_PLL, .reg = 0x4000, .opmode = 0x4 },
    { .type = QCOM_CLK_RCG, .reg = 0x5018 },
};

/* Adaptive clock distribution of the L3 cache and the cores */
static const QcomClkEntry sar2130p_acd_clks[] = {
    { .type = QCOM_CLK_ACD_STATUS, .reg = 0x0094, .vote_reg = 0x0090 },
    { .type = QCOM_CLK_ACD_STATUS, .reg = 0x4094, .vote_reg = 0x4090 },
};

/* Always-on subsystem clock controller */
static const QcomClkEntry sar2130p_aoss_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0000, .opmode = 0x4 },
    { .type = QCOM_CLK_PLL, .reg = 0x1000, .opmode = 0x4 },
    { .type = QCOM_CLK_RCG, .reg = 0x8080 },
    { .type = QCOM_CLK_RCG, .reg = 0x809c },
    { .type = QCOM_CLK_RCG, .reg = 0x80b4 },
    { .type = QCOM_CLK_RCG, .reg = 0x80d0 },
    { .type = QCOM_CLK_RCG, .reg = 0x8154 },
    { .type = QCOM_CLK_RCG, .reg = 0x816c },
    { .type = QCOM_CLK_RCG, .reg = 0x8194 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8044 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8048 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x80e8 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x80ec },
    { .type = QCOM_CLK_BRANCH, .reg = 0x80f0 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x80f4 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x81b8 },
    { .type = QCOM_CLK_GDSC, .reg = 0x811c },
};

/* Audio subsystem top level clock controller */
static const QcomClkEntry sar2130p_lpass_clks[] = {
    { .type = QCOM_CLK_GDSC, .reg = 0x0 },
    { .type = QCOM_CLK_GDSC_ACK, .reg = 0xb8, .vote_reg = 0x0 },
};

/* Compute DSP clock controller, as far as the hypervisor uses it */
static const QcomClkEntry sar2130p_turing_clks[] = {
    { .type = QCOM_CLK_GDSC, .reg = 0x080 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x220 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x22c },
    { .type = QCOM_CLK_BRANCH, .reg = 0x404 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x414 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x418 },
};

/* Clock controllers for the cores of the DSPs */
static const QcomClkEntry sar2130p_adsp_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0000, .opmode = 0x4 },
    { .type = QCOM_CLK_RCG, .reg = 0x8000 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8020 },
};

static const QcomClkEntry sar2130p_cdsp_clks[] = {
    { .type = QCOM_CLK_PLL, .reg = 0x0000, .opmode = 0x4 },
    { .type = QCOM_CLK_RCG, .reg = 0x8020 },
    { .type = QCOM_CLK_BRANCH, .reg = 0x8040 },
};

/*
 * Top control and status: chip family 10, device 6, version 1.0.
 */
static const QcomRegReset sar2130p_tcsr_reset[] = {
    { 0x08000, 0xa0060100 },    /* SOC_HW_VERSION */
};

/* Reference generators for the PHYs, running from power-on */
static const QcomRegReset sar2130p_refgen_reset[] = {
    { 0x44, BIT(7) },           /* REFGEN_STATUS: ready */
};

/* QUPv3 wrapper common registers */
static const QcomRegReset sar2130p_qup_reset[] = {
    { 0x4, 0x300a0000 },        /* hardware version; qupfw is for this one */
};

/*
 * Serial engines: six on each wrapper, with consecutive interrupts, and the
 * DMA controller of the wrapper
 */
static const struct {
    hwaddr base;
    int spi;
    hwaddr gpi_base;
    int gpi_spi;
    uint16_t gpi_sid;
    uint16_t se_sid;            /* of the DMA in the engines */
} sar2130p_qup[] = {
    { 0x00980000, 0x259, 0x00900000, 0xf4, 0x76, 0x63 },
    { 0x00a80000, 0x161, 0x00a00000, 0x24c, 0x16, 0x03 },
};
#define CPUCP_TCM_BASE          0x17d00000
#define CPUCP_CTRL_BASE         0x17d80000
#define CPUCP_DOORBELL          0x17400008
#define TME_DOORBELL            0x17400014
#define CPUCP_IRQ_TIMER         4
#define CPUCP_TIMER_FRAME       6

#define CRYPTO_BASE             0x01dfa000
#define CRYPTO_BAM_BASE         0x01dc4000

/* PDC pin of the PMIC interrupts for the application cores */
#define PDC_PIN_SPMI            1
/* Number of the application cores as a target of GPIO interrupts */
#define TLMM_TARGET_APSS        4

#define SE_PER_QUP              6
#define SE_CONSOLE              11
#define SE_BLUETOOTH            7

/*
 * Access protection units. The types follow from the region tables of XBL
 * and TZ; the group counts are the smallest multiple of 16 which holds every
 * group those tables use.
 */
static const struct {
    hwaddr base;
    QcomXpuType type;
    uint32_t groups;
} sar2130p_xpus[] = {
    { 0x002f0000, QCOM_XPU_APU, 208 },
    { 0x003fe000, QCOM_XPU_MPU, 16 },
    { 0x004fe000, QCOM_XPU_MPU, 16 },
    { 0x00614000, QCOM_XPU_APU, 16 },
    { 0x00616000, QCOM_XPU_MPU, 16 },
    { 0x0061a000, QCOM_XPU_APU, 16 },
    { 0x0061c000, QCOM_XPU_MPU, 16 },
    { 0x007ca000, QCOM_XPU_APU, 16 },
    { 0x007d8000, QCOM_XPU_APU, 16 },
    { 0x00900000, QCOM_XPU_APU, 48 },
    { 0x00a00000, QCOM_XPU_APU, 48 },
    { 0x010bc000, QCOM_XPU_MPU, 16 },
    { 0x010d0000, QCOM_XPU_APU, 16 },
    { 0x01520000, QCOM_XPU_MPU, 80 },
    { 0x01524000, QCOM_XPU_MPU, 48 },
    { 0x01528000, QCOM_XPU_MPU, 96 },
    { 0x0152c000, QCOM_XPU_MPU, 32 },
    { 0x01530000, QCOM_XPU_MPU, 32 },
    { 0x01534000, QCOM_XPU_MPU, 32 },
    { 0x01dc1000, QCOM_XPU_APU, 48 },
    { 0x01dec000, QCOM_XPU_APU, 48 },
    { 0x01df8000, QCOM_XPU_APU, 16 },
    { 0x01f00000, QCOM_XPU_APU, 64 },
    { 0x01f80000, QCOM_XPU_APU, 48 },
    { 0x0316a000, QCOM_XPU_MPU, 16 },
    { 0x031aa000, QCOM_XPU_MPU, 16 },
    { 0x0327e000, QCOM_XPU_MPU, 16 },
    { 0x032be000, QCOM_XPU_MPU, 16 },
    { 0x032fe000, QCOM_XPU_MPU, 16 },
    { 0x033f4000, QCOM_XPU_MPU, 16 },
    { 0x03494000, QCOM_XPU_MPU, 16 },
    { 0x03498000, QCOM_XPU_MPU, 16 },
    { 0x03690000, QCOM_XPU_MPU, 16 },
    { 0x03700000, QCOM_XPU_APU, 48 },
    { 0x03c20000, QCOM_XPU_MPU, 16 },
    { 0x088de000, QCOM_XPU_APU, 16 },
    { 0x08b14000, QCOM_XPU_MPU, 32 },
    { 0x0ac11000, QCOM_XPU_APU, 16 },
    { 0x0ac1d000, QCOM_XPU_APU, 16 },
    { 0x0ac1f000, QCOM_XPU_APU, 16 },
    { 0x0aec8000, QCOM_XPU_APU, 16 },
    { 0x0c290000, QCOM_XPU_MPU, 16 },
    { 0x0c292000, QCOM_XPU_MPU, 32 },
    { 0x0c294000, QCOM_XPU_MPU, 32 },
    { 0x0c296000, QCOM_XPU_MPU, 16 },
    { 0x0c404000, QCOM_XPU_MPU, 32 },
    { 0x0ee0e000, QCOM_XPU_MPU, 16 },
    { 0x0f000000, QCOM_XPU_APU, 272 },
    { 0x100e0000, QCOM_XPU_APU, 48 },
    { 0x17c44000, QCOM_XPU_MPU, 32 },
    { 0x190c0000, QCOM_XPU_MPU, 48 },
    { 0x190c4000, QCOM_XPU_MPU, 48 },
    { 0x190c8000, QCOM_XPU_MPU, 32 },
    { 0x19c30000, QCOM_XPU_MPU, 80 },
};

/*
 * VMID mapping tables, with the sizes that TrustZone has in a table. The one
 * of the crypto engine has 40 entries for the stream IDs 0-19 and 32-51.
 */
static const struct {
    hwaddr base;
    uint8_t contexts;
    uint8_t id_bits;
    bool stream_match;
} sar2130p_vmidmts[] = {
    { 0x009c6000, 48, 6 },
    { 0x00ac6000, 48, 6 },
    { 0x01dc0000, 21, 5 },
    { 0x01def000, 40, 6, true },
    { 0x03169000, 5, 3 },
    { 0x031a9000, 2, 1 },
    { 0x0327d000, 14, 4 },
    { 0x032bd000, 5, 3 },
    { 0x03300000, 14, 4 },
    { 0x033f2000, 4, 2 },
    { 0x037c6000, 48, 6 },
    { 0x088dd000, 1, 0 },
    { 0x0b0c0000, 1, 0 },
    { 0x10049000, 2, 1 },
    { 0x10108000, 2, 1 },
};

static void sar2130p_ram(QcomSar2130pState *s, MemoryRegion *mr,
                         const char *name, hwaddr base, uint64_t size)
{
    memory_region_init_ram(mr, OBJECT(s), name, size, &error_fatal);
    memory_region_add_subregion(get_system_memory(), base, mr);
}

/* Create a device without configuration, map it and wire its interrupts */
static DeviceState *sar2130p_add(QcomSar2130pState *s, const char *type,
                                 const char *name, hwaddr base, int spi)
{
    DeviceState *dev = qdev_new(type);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), name, OBJECT(dev));
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, base);
    if (spi >= 0) {
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), spi));
    }
    return dev;
}

/* The stream ID of the audio DSP's buffers in DRAM */
#define SMMU_SID_AUDIO 0x1801

/* The Hexagon DSPs for audio and for computing */
static void sar2130p_create_dsps(QcomSar2130pState *s, DeviceState *ipcc)
{
    static const struct {
        const char *name;
        hwaddr base;
        uint8_t client;
        uint16_t host, smp2p_in, smp2p_out;
        uint32_t node;
    } dsps[] = {
        { "adsp", 0x03000000, QCOM_IPCC_LPASS, 2, 429, 443, 5 },
        { "cdsp", 0x32300000, QCOM_IPCC_CDSP, 5, 432, 94, 10 },
    };
    DeviceState *mutex = sar2130p_add(s, TYPE_QCOM_TCSR_MUTEX, "tcsr-mutex",
                                      0x01f40000, -1);
    DeviceState *spf = qdev_new(TYPE_QCOM_SPF);

    object_property_add_child(OBJECT(s), "audio", OBJECT(spf));
    object_property_set_link(OBJECT(spf), "dma",
                             OBJECT(qcom_smmu500_master(s->apps_smmu, "audio",
                                                        SMMU_SID_AUDIO)),
                             &error_abort);
    if (s->audiodev) {
        qdev_prop_set_string(spf, "audiodev", s->audiodev);
    }
    qdev_realize_and_unref(spf, NULL, &error_fatal);
    for (size_t i = 0; i < ARRAY_SIZE(dsps); i++) {
        DeviceState *dev = qdev_new(TYPE_QCOM_QDSP6SS);

        object_property_add_child(OBJECT(s), dsps[i].name, OBJECT(dev));
        object_property_set_link(OBJECT(dev), "ipcc", OBJECT(ipcc),
                                 &error_abort);
        object_property_set_link(OBJECT(dev), "mutex", OBJECT(mutex),
                                 &error_abort);
        qdev_prop_set_uint32(dev, "smem-base", 0x80900000);
        qdev_prop_set_uint32(dev, "smem-size", 2 * MiB);
        qdev_prop_set_uint8(dev, "client", dsps[i].client);
        qdev_prop_set_uint16(dev, "host", dsps[i].host);
        qdev_prop_set_uint32(dev, "node", dsps[i].node);
        qdev_prop_set_uint16(dev, "smp2p-in", dsps[i].smp2p_in);
        qdev_prop_set_uint16(dev, "smp2p-out", dsps[i].smp2p_out);
        if (dsps[i].client == QCOM_IPCC_LPASS) {
            object_property_set_link(OBJECT(dev), "audio", OBJECT(spf),
                                     &error_abort);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, dsps[i].base);
        sysbus_connect_irq(SYS_BUS_DEVICE(ipcc), dsps[i].client,
                           qdev_get_gpio_in(dev, 0));
    }
}

/* Memory-mapped timer: frame 0 has an EL0 view and both timers wired */
static void sar2130p_create_timer(QcomSar2130pState *s)
{
    static const int spis[][2] = {
        { 8, 6 }, { 9, -1 }, { 10, -1 }, { 11, -1 }, { 12, -1 }, { 13, -1 },
        { 14, -1 },
    };
    DeviceState *dev = qdev_new(TYPE_ARM_MMIO_GTIMER);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), "memtimer", OBJECT(dev));
    qdev_prop_set_uint32(dev, "clock-frequency", SAR2130P_XO_HZ);
    qdev_prop_set_uint32(dev, "num-frames", ARRAY_SIZE(spis));
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, MEMTIMER_BASE);
    for (int n = 0; n < ARRAY_SIZE(spis); n++) {
        hwaddr base = MEMTIMER_BASE + (1 + 2 * n) * ARM_GTIMER_PAGE;

        sysbus_mmio_map(sbd, 1 + 2 * n, base);
        sysbus_mmio_map(sbd, 2 + 2 * n, base + ARM_GTIMER_PAGE);
        for (int t = 0; t < 2; t++) {
            qemu_irq irq;

            if (spis[n][t] < 0) {
                continue;
            }
            irq = qdev_get_gpio_in(DEVICE(&s->gic), spis[n][t]);
            if (n == CPUCP_TIMER_FRAME) {
                DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);

                object_property_add_child(OBJECT(s), "cpucp-timer-irq",
                                          OBJECT(split));
                qdev_prop_set_uint16(split, "num-lines", 2);
                qdev_realize_and_unref(split, NULL, &error_fatal);
                qdev_connect_gpio_out(split, 0, irq);
                qdev_connect_gpio_out(split, 1,
                                      qdev_get_gpio_in(DEVICE(&s->cpucp),
                                                       CPUCP_IRQ_TIMER));
                irq = qdev_get_gpio_in(split, 0);
            }
            sysbus_connect_irq(sbd, 2 * n + t, irq);
        }
    }
}

static void sar2130p_create_serial(QcomSar2130pState *s)
{
    DeviceState *gpi[ARRAY_SIZE(sar2130p_qup)];
    MemoryRegion *se_dma[ARRAY_SIZE(sar2130p_qup)];

    for (int i = 0; i < ARRAY_SIZE(sar2130p_qup); i++) {
        g_autofree char *name = g_strdup_printf("gpi%d", i);
        g_autofree char *se_name = g_strdup_printf("qup%d", i);

        gpi[i] = qdev_new(TYPE_QCOM_GPI);
        object_property_add_child(OBJECT(s), name, OBJECT(gpi[i]));
        object_property_set_link(OBJECT(gpi[i]), "dma",
                                 OBJECT(qcom_smmu500_master(
                                            s->apps_smmu, name,
                                            sar2130p_qup[i].gpi_sid)),
                                 &error_abort);
        se_dma[i] = qcom_smmu500_master(s->apps_smmu, se_name,
                                        sar2130p_qup[i].se_sid);
    }
    for (int i = 0; i < ARRAY_SIZE(sar2130p_qup) * SE_PER_QUP; i++) {
        hwaddr base = sar2130p_qup[i / SE_PER_QUP].base;
        int spi = sar2130p_qup[i / SE_PER_QUP].spi;
        int n = i % SE_PER_QUP;
        g_autofree char *link = g_strdup_printf("se[%d]", n);
        DeviceState *dev = qdev_new(TYPE_QCOM_GENI_SE);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        object_property_add_child(OBJECT(s), "se[*]", OBJECT(dev));
        object_property_set_link(OBJECT(dev), "dma",
                                 OBJECT(se_dma[i / SE_PER_QUP]), &error_abort);
        if (i == SE_CONSOLE) {
            qdev_prop_set_chr(dev, "chardev", serial_hd(0));
        } else if (i == SE_BLUETOOTH && s->bt_uart) {
            qdev_prop_set_chr(dev, "chardev", s->bt_uart);
        }
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, base + n * QCOM_GENI_SE_SIZE);
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), spi + n));
        object_property_set_link(OBJECT(gpi[i / SE_PER_QUP]), link,
                                 OBJECT(dev), &error_abort);
    }
    for (int i = 0; i < ARRAY_SIZE(sar2130p_qup); i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(gpi[i]);

        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, sar2130p_qup[i].gpi_base);
        for (int n = 0; n < QCOM_GPI_INTERFACES; n++) {
            sysbus_connect_irq(sbd, n,
                               qdev_get_gpio_in(DEVICE(&s->gic),
                                                sar2130p_qup[i].gpi_spi + n));
        }
    }
    qcom_regbank_create(OBJECT(s), "qup0", 0x009c0000, 0x2000, 0,
                        sar2130p_qup_reset, ARRAY_SIZE(sar2130p_qup_reset));
    qcom_regbank_create(OBJECT(s), "qup1", 0x00ac0000, 0x2000, 0,
                        sar2130p_qup_reset, ARRAY_SIZE(sar2130p_qup_reset));
}

/* The timer of the always-on subsystem */
static void sar2130p_create_aop_timer(QcomSar2130pState *s)
{
    DeviceState *dev = qdev_new(TYPE_ARM_MMIO_GTIMER);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), "aop-timer", OBJECT(dev));
    qdev_prop_set_uint32(dev, "clock-frequency", SAR2130P_XO_HZ);
    qdev_prop_set_uint32(dev, "num-frames", 2);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x0b090000);
    sysbus_mmio_map(sbd, 1, 0x0b0a0000);
    sysbus_mmio_map(sbd, 3, 0x0b0b0000);
    /* Frame 0 is programmed before sleep only, its wakeup is not connected */
    sysbus_connect_irq(sbd, 2, qdev_get_gpio_in(DEVICE(&s->aop), 0x1e));
}

/*
 * The number of DRVs covers those which the always-on processor sets up. The
 * firmware uses no parameter of it which could tell the version; it is that
 * of the matching RSC.
 */
static void sar2130p_create_pdc(QcomSar2130pState *s)
{
    static const struct {
        unsigned pin, spi, count;
    } ranges[] = {
        { 0, 480, 94 }, { 94, 609, 31 }, { 125, 63, 1 }, { 126, 716, 12 },
    };
    DeviceState *dev = qdev_new(TYPE_QCOM_PDC);

    s->pdc = dev;
    object_property_add_child(OBJECT(s), "pdc", OBJECT(dev));
    qdev_prop_set_uint32(dev, "num-drvs", 20);
    qdev_prop_set_uint32(dev, "num-pins", 138);
    qdev_prop_set_uint32(dev, "irq-drv", 2);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x0b200000);
    for (int i = 0; i < ARRAY_SIZE(ranges); i++) {
        for (unsigned n = 0; n < ranges[i].count; n++) {
            qdev_connect_gpio_out(dev, ranges[i].pin + n,
                                  qdev_get_gpio_in(DEVICE(&s->gic),
                                                   ranges[i].spi + n));
        }
    }
}

static DeviceState *sar2130p_add_rsc(QcomSar2130pState *s, const char *name,
                                     hwaddr base, uint32_t tcs_offset,
                                     unsigned cmds_per_tcs,
                                     unsigned num_drvs, const unsigned *num_tcs)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_RPMH_RSC);
    g_autoptr(QList) list = qlist_new();

    for (unsigned n = 0; n < num_drvs; n++) {
        qlist_append_int(list, num_tcs[n]);
    }
    object_property_add_child(OBJECT(s), name, OBJECT(dev));
    object_property_set_link(OBJECT(dev), "rpmh", OBJECT(s->rpmh),
                             &error_abort);
    qdev_prop_set_uint32(dev, "tcs-offset", tcs_offset);
    qdev_prop_set_uint32(dev, "cmds-per-tcs", cmds_per_tcs);
    qdev_prop_set_uint32(dev, "first-voter", s->num_voters);
    qdev_prop_set_array(dev, "num-tcs", g_steal_pointer(&list));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    for (unsigned n = 0; n < num_drvs; n++) {
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), n, base + n * 0x10000);
    }
    s->num_voters += num_drvs;
    return dev;
}

/*
 * The interrupts of the context banks, in ranges of SPIs. TrustZone has the
 * same list as the device tree of Linux.
 */
typedef struct {
    uint16_t first;
    uint16_t count;
} SpiRange;

static const SpiRange apps_smmu_spis[] = {
    { 97, 22 }, { 181, 12 }, { 315, 31 }, { 395, 15 }, { 418, 2 }, { 412, 1 },
    { 421, 1 }, { 706, 1 }, { 423, 3 }, { 689, 8 },
};

static const SpiRange gpu_smmu_spis[] = {
    { 678, 8 },
};

static QcomSmmu500State *sar2130p_add_smmu(QcomSar2130pState *s,
                                           const char *name, hwaddr base,
                                           unsigned page_bits,
                                           unsigned stream_groups, int spi,
                                           const SpiRange *spis, size_t n)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_SMMU500);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    unsigned contexts = 0;

    for (size_t i = 0; i < n; i++) {
        contexts += spis[i].count;
    }
    object_property_add_child(OBJECT(s), name, OBJECT(dev));
    object_property_set_link(OBJECT(dev), "memory",
                             OBJECT(get_system_memory()), &error_abort);
    qdev_prop_set_uint8(dev, "contexts", contexts);
    qdev_prop_set_uint8(dev, "stream-groups", stream_groups);
    qdev_prop_set_uint8(dev, "page-bits", page_bits);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, base);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), spi));
    for (unsigned i = 0, irq = 1; i < n; i++) {
        for (unsigned j = 0; j < spis[i].count; j++, irq++) {
            sysbus_connect_irq(sbd, irq,
                               qdev_get_gpio_in(DEVICE(&s->gic),
                                                spis[i].first + j));
        }
    }
    return QCOM_SMMU500(dev);
}

static void sar2130p_create_smmus(QcomSar2130pState *s)
{
    /* The numbers of stream mapping groups are assumptions */
    s->apps_smmu = sar2130p_add_smmu(s, "apps-smmu", 0x15000000, 7, 128, 65,
                                     apps_smmu_spis,
                                     ARRAY_SIZE(apps_smmu_spis));
    s->gpu_smmu = sar2130p_add_smmu(s, "gpu-smmu", 0x03da0000, 3, 8, 673,
                                    gpu_smmu_spis, ARRAY_SIZE(gpu_smmu_spis));
}

static void sar2130p_create_vmidmts(QcomSar2130pState *s)
{
    for (int i = 0; i < ARRAY_SIZE(sar2130p_vmidmts); i++) {
        DeviceState *dev = qdev_new(TYPE_QCOM_VMIDMT);

        object_property_add_child(OBJECT(s), "vmidmt[*]", OBJECT(dev));
        qdev_prop_set_uint8(dev, "contexts", sar2130p_vmidmts[i].contexts);
        qdev_prop_set_uint8(dev, "id-bits", sar2130p_vmidmts[i].id_bits);
        qdev_prop_set_bit(dev, "stream-match",
                          sar2130p_vmidmts[i].stream_match);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, sar2130p_vmidmts[i].base);
    }
}

/* GPIOs, many of which can also wake the SoC through the PDC */
static void sar2130p_create_tlmm(QcomSar2130pState *s)
{
    static const struct {
        uint8_t gpio, pin;
    } wake[] = {
        { 0, 50 }, { 3, 68 }, { 6, 88 }, { 7, 55 }, { 10, 66 }, { 11, 96 },
        { 12, 48 }, { 13, 49 }, { 15, 62 }, { 18, 57 }, { 19, 59 }, { 23, 51 },
        { 27, 74 }, { 28, 67 }, { 29, 84 }, { 30, 58 }, { 31, 94 }, { 32, 60 },
        { 33, 61 }, { 35, 69 }, { 37, 70 }, { 38, 64 }, { 39, 65 }, { 40, 63 },
        { 41, 92 }, { 42, 82 }, { 44, 83 }, { 45, 43 }, { 46, 72 }, { 47, 45 },
        { 48, 44 }, { 49, 71 }, { 50, 87 }, { 53, 77 }, { 54, 78 },
        { 55, 106 }, { 56, 79 }, { 57, 80 }, { 58, 107 }, { 59, 81 },
        { 60, 89 }, { 61, 54 }, { 62, 73 }, { 63, 93 }, { 64, 86 }, { 65, 75 },
        { 67, 42 }, { 68, 76 }, { 76, 116 }, { 77, 12 }, { 83, 13 },
        { 91, 90 }, { 94, 95 }, { 95, 91 }, { 98, 47 }, { 100, 85 },
        { 101, 52 }, { 102, 53 }, { 103, 97 }, { 104, 98 }, { 105, 99 },
        { 106, 100 }, { 107, 101 }, { 108, 102 }, { 109, 103 }, { 111, 104 },
        { 113, 46 }, { 114, 56 }, { 115, 108 }, { 116, 109 }, { 117, 110 },
        { 118, 111 }, { 121, 112 }, { 122, 113 }, { 124, 114 }, { 127, 115 },
        { 132, 118 }, { 134, 119 }, { 135, 120 }, { 136, 121 }, { 139, 122 },
        { 140, 123 }, { 141, 124 }, { 143, 128 }, { 144, 129 }, { 145, 130 },
        { 146, 131 }, { 148, 132 }, { 150, 133 }, { 151, 134 }, { 153, 135 },
        { 155, 137 },
    };
    DeviceState *dev = qdev_new(TYPE_QCOM_TLMM);

    s->tlmm = dev;
    object_property_add_child(OBJECT(s), "tlmm", OBJECT(dev));
    qdev_prop_set_uint32(dev, "num-gpios", 156);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x0f100000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), TLMM_TARGET_APSS,
                       qdev_get_gpio_in(DEVICE(&s->gic), 208));
    for (int i = 0; i < ARRAY_SIZE(wake); i++) {
        qdev_connect_gpio_out(dev, wake[i].gpio,
                              qdev_get_gpio_in(s->pdc, wake[i].pin));
    }
}

static void sar2130p_create_rpmh(QcomSar2130pState *s)
{
    static const unsigned aop_tcs[] = { 10 };
    /*
     * The DRVs are for TrustZone, the hypervisor and Linux. The counts are
     * those which TrustZone and the device tree configure. The hypervisor of
     * the firmware does not use its DRV, so its count is not known.
     */
    static const unsigned apps_tcs[] = { 4, 0, 8 };
    static const unsigned disp_tcs[] = { 2 };
    DeviceState *dev;

    s->rpmh = qdev_new(TYPE_QCOM_RPMH);
    object_property_add_child(OBJECT(s), "rpmh", OBJECT(s->rpmh));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(s->rpmh), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(s->rpmh), 0, 0x0b9e0000);
    sysbus_mmio_map(SYS_BUS_DEVICE(s->rpmh), 1, 0x0bde0000);
    sysbus_mmio_map(SYS_BUS_DEVICE(s->rpmh), 2, 0x0bbe0000);
    for (int i = 0; i < BCM_NUM_IRQS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(s->rpmh), i,
                           qdev_get_gpio_in(DEVICE(&s->aop), 0x60 + i));
    }

    dev = sar2130p_add_rsc(s, "aop-rsc", 0x0b0d0000, 0xd00, 4, 1, aop_tcs);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(DEVICE(&s->aop), 0x7f));

    dev = sar2130p_add_rsc(s, "apps-rsc", 0x17a00000, 0xd00, 16,
                           ARRAY_SIZE(apps_tcs), apps_tcs);
    for (int i = 0; i < ARRAY_SIZE(apps_tcs); i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                           qdev_get_gpio_in(DEVICE(&s->gic), 3 + i));
    }

    /* The number of TCSs is what Linux uses: one for sleep, one for wake */
    dev = sar2130p_add_rsc(s, "disp-rsc", 0x0af20000, 0x1c00, 16,
                           ARRAY_SIZE(disp_tcs), disp_tcs);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0x81));
}

static void sar2130p_realize_cpus(QcomSar2130pState *s, Error **errp)
{
    /* The core type is part of the translation cache key: this goes first */
    if (!qdev_realize(DEVICE(&s->cluster), NULL, errp)) {
        return;
    }
    for (int i = 0; i < SAR2130P_NUM_CPUS; i++) {
        Object *cpu = OBJECT(&s->cpu[i]);

        /* DynamIQ: the core number is in affinity level 1 */
        object_property_set_int(cpu, "mp-affinity", i << ARM_AFF1_SHIFT,
                                &error_abort);
        object_property_set_bool(cpu, "mp-mt", true, &error_abort);
        object_property_set_int(cpu, "cntfrq", SAR2130P_XO_HZ, &error_abort);
        object_property_set_int(cpu, "reset-cbar", GICD_BASE, &error_abort);
        if (i) {
            object_property_set_bool(cpu, "start-powered-off", true,
                                     &error_abort);
        }
        if (!qdev_realize(DEVICE(cpu), NULL, errp)) {
            return;
        }
        /* CPUs are not on a bus, so nothing else resets them */
        qemu_register_resettable(cpu);
    }
}

/*
 * Message-based shared interrupts: the number of the interrupt is written to a
 * register. They are edge-triggered.
 */
#define GICA_SETSPI_NSR         0x40

static uint64_t gic_message_read(void *opaque, hwaddr offset, unsigned size)
{
    return 0;
}

static void gic_message_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    QcomSar2130pState *s = opaque;

    if (offset != GICA_SETSPI_NSR) {
        qemu_log_mask(LOG_UNIMP, "sar2130p: GIC message register 0x%"
                      HWADDR_PRIx "\n", offset);
    } else if (value >= GIC_INTERNAL &&
               value < GIC_INTERNAL + SAR2130P_NUM_SPIS) {
        qemu_irq_pulse(qdev_get_gpio_in(DEVICE(&s->gic),
                                        value - GIC_INTERNAL));
    }
}

static const MemoryRegionOps gic_message_ops = {
    .read = gic_message_read,
    .write = gic_message_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void sar2130p_realize_gic(QcomSar2130pState *s, Error **errp)
{
    static const int timer_irqs[] = {
        [GTIMER_PHYS] = ARCH_TIMER_NS_EL1_IRQ,
        [GTIMER_VIRT] = ARCH_TIMER_VIRT_IRQ,
        [GTIMER_HYP] = ARCH_TIMER_NS_EL2_IRQ,
        [GTIMER_SEC] = ARCH_TIMER_S_EL1_IRQ,
        [GTIMER_HYPVIRT] = ARCH_TIMER_NS_EL2_VIRT_IRQ,
    };
    DeviceState *gic = DEVICE(&s->gic);
    SysBusDevice *sbd = SYS_BUS_DEVICE(&s->gic);
    QList *redist = qlist_new();

    qdev_prop_set_uint32(gic, "num-cpu", SAR2130P_NUM_CPUS);
    qdev_prop_set_uint32(gic, "num-irq", SAR2130P_NUM_SPIS + GIC_INTERNAL);
    qdev_prop_set_bit(gic, "has-security-extensions", true);
    qlist_append_int(redist, SAR2130P_NUM_CPUS);
    qdev_prop_set_array(gic, "redist-region-count", redist);
    object_property_set_link(OBJECT(gic), "sysmem",
                             OBJECT(get_system_memory()), &error_abort);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    sysbus_mmio_map(sbd, 0, GICD_BASE);
    memory_region_init_io(&s->gic_messages, OBJECT(s), &gic_message_ops, s,
                          "gic-messages", 64 * KiB);
    memory_region_add_subregion(get_system_memory(), GICA_BASE,
                                &s->gic_messages);
    sysbus_mmio_map(sbd, 1, GICR_BASE);

    for (int i = 0; i < SAR2130P_NUM_CPUS; i++) {
        DeviceState *cpu = DEVICE(&s->cpu[i]);
        int ppi = SAR2130P_NUM_SPIS + i * GIC_INTERNAL;

        for (int t = 0; t < ARRAY_SIZE(timer_irqs); t++) {
            qdev_connect_gpio_out(cpu, t,
                                  qdev_get_gpio_in(gic, ppi + timer_irqs[t]));
        }
        qdev_connect_gpio_out_named(cpu, "gicv3-maintenance-interrupt", 0,
                                    qdev_get_gpio_in(gic,
                                                     ppi + ARCH_GIC_MAINT_IRQ));
        qdev_connect_gpio_out_named(cpu, "pmu-interrupt", 0,
                                    qdev_get_gpio_in(gic,
                                                     ppi + VIRTUAL_PMU_IRQ));
        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
        sysbus_connect_irq(sbd, i + SAR2130P_NUM_CPUS,
                           qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
        sysbus_connect_irq(sbd, i + 2 * SAR2130P_NUM_CPUS,
                           qdev_get_gpio_in(cpu, ARM_CPU_VIRQ));
        sysbus_connect_irq(sbd, i + 3 * SAR2130P_NUM_CPUS,
                           qdev_get_gpio_in(cpu, ARM_CPU_VFIQ));
    }
}

static void sar2130p_create_gpu(QcomSar2130pState *s, DeviceState *gpucc)
{
    /* The firmware of the GMU configures as many TCSs */
    static const unsigned gpu_tcs[] = { 10 };
    DeviceState *dev = qdev_new(TYPE_QCOM_ADRENO), *rsc;
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    Clock *clk = clock_new(OBJECT(s), "gmu-clk");

    rsc = sar2130p_add_rsc(s, "gpu-rsc", 0x03de0000, 0xd00, 16,
                           ARRAY_SIZE(gpu_tcs), gpu_tcs);
    object_property_add_child(OBJECT(s), "gpu", OBJECT(dev));
    clock_set_hz(clk, GMU_HZ);
    qdev_connect_clock_in(dev, "gmu-clk", clk);
    object_property_set_link(OBJECT(dev), "memory",
                             OBJECT(get_system_memory()), &error_abort);
    object_property_set_link(OBJECT(dev), "gmu-dma",
                             OBJECT(qcom_smmu500_master(s->gpu_smmu, "gmu",
                                                        5)),
                             &error_abort);
    object_property_set_link(OBJECT(dev), "gpu-dma",
                             OBJECT(qcom_smmu500_master(s->gpu_smmu, "gpu",
                                                        0)),
                             &error_abort);
    object_property_set_link(OBJECT(dev), "rsc", OBJECT(rsc), &error_abort);
    qdev_prop_set_uint64(dev, "base", GPU_BASE);
    qdev_prop_set_uint32(dev, "cluster-id", 2);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, GPU_BASE);
    sysbus_mmio_map(sbd, 1, GPU_BASE + QCOM_ADRENO_CC_END);
    sysbus_mmio_map_overlap(sbd, 2, GPU_BASE + QCOM_ADRENO_ACD, 1);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), 0x12c));
    sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(DEVICE(&s->gic), 0x130));
    sysbus_connect_irq(sbd, 2, qdev_get_gpio_in(DEVICE(&s->gic), 0x131));
    sysbus_connect_irq(SYS_BUS_DEVICE(rsc), 0, qdev_get_gpio_in(dev, 0x16));
    qcom_clkctl_connect_power_off(gpucc, GPUCC_CX_GDSCR,
                                  qdev_get_gpio_in_named(dev, "power-off",
                                                         0));
}

static void sar2130p_create_mdss(QcomSar2130pState *s)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_MDSS);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), "mdss", OBJECT(dev));
    qdev_prop_set_uint32(dev, "rotation", s->panel_rotation);
    qdev_prop_set_bit(dev, "panel", s->has_panel);
    object_property_set_link(OBJECT(dev), "dma",
                             OBJECT(qcom_smmu500_master(s->apps_smmu, "mdss",
                                                        0x2000)),
                             &error_abort);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x0ae00000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), 0x53));
}

static void sar2130p_create_pcie(QcomSar2130pState *s)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_PCIE);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    s->pcie = dev;
    object_property_add_child(OBJECT(s), "pcie", OBJECT(dev));
    qdev_prop_set_uint64(dev, "config-base", PCIE_CONFIG_BASE);
    /* The stream of function 0 of device 0 on bus 1 */
    object_property_set_link(OBJECT(dev), "dma",
                             OBJECT(qcom_smmu500_master(s->apps_smmu, "pcie",
                                                        0x1c01)),
                             &error_abort);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, PCIE_PARF_BASE);
    sysbus_mmio_map(sbd, 1, PCIE_PHY_BASE);
    sysbus_mmio_map(sbd, 2, PCIE_CORE_BASE);
    sysbus_mmio_map(sbd, 3, PCIE_CONFIG_BASE);
    memory_region_init_alias(&s->pcie_window, OBJECT(s), "pcie-window",
                             sysbus_mmio_get_region(sbd, 4), PCIE_MEM_BASE,
                             PCIE_MEM_SIZE);
    memory_region_add_subregion(get_system_memory(), PCIE_MEM_BASE,
                                &s->pcie_window);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), 0x8c));
    for (int i = 0; i < PCI_NUM_PINS; i++) {
        sysbus_connect_irq(sbd, 1 + i,
                           qdev_get_gpio_in(DEVICE(&s->gic), 0x95 + i));
    }
}

static void sar2130p_create_usb(QcomSar2130pState *s)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_DWC3);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    object_property_add_child(OBJECT(s), "usb", OBJECT(dev));
    object_property_set_link(OBJECT(dev), "dma",
                             OBJECT(qcom_smmu500_master(s->apps_smmu, "usb",
                                                        0x20)),
                             &error_abort);
    if (s->usb_host) {
        object_property_set_link(OBJECT(dev), "host", s->usb_host,
                                 &error_abort);
    }
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x0a600000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->gic), 0x15b));
    sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(DEVICE(&s->gic), 0x15e));
}

static void sar2130p_realize(DeviceState *dev, Error **errp)
{
    ERRP_GUARD();
    QcomSar2130pState *s = QCOM_SAR2130P(dev);
    DeviceState *tme, *crypto_hwkm, *sdc1_hwkm, *apss, *ice, *tsens, *ipcc;
    DeviceState *compute_ipcc, *gpucc;

    sar2130p_realize_cpus(s, errp);
    if (*errp) {
        return;
    }
    sar2130p_realize_gic(s, errp);
    if (*errp) {
        return;
    }

    sar2130p_ram(s, &s->aop_code, "aop.code", 0x0b000000, 0x18000);
    sar2130p_ram(s, &s->aop_data, "aop.data", 0x0b0e0000, 0x8000);
    sar2130p_ram(s, &s->sys_imem, "system.imem", 0x14680000, 0x40000);
    sar2130p_ram(s, &s->boot_imem, "boot.imem", 0x14800000, 2 * MiB);
    /* Memories of the DDR controller's microcontroller (SHRM) */
    sar2130p_ram(s, &s->shrm_code, "shrm.code", 0x19040000, 0x10000);
    sar2130p_ram(s, &s->shrm_data, "shrm.data", 0x19050000, 0x10000);
    sar2130p_ram(s, &s->tme_ram, "tme.ram", 0x20400000, 0x44000);
    sar2130p_ram(s, &s->tme_seq_ram, "tme.seq", 0x22100000, 0x80000);

    qcom_clkctl_create(OBJECT(s), "gcc", 0x00100000, 0x1f4200,
                       sar2130p_gcc_clks, ARRAY_SIZE(sar2130p_gcc_clks));
    gpucc = qcom_clkctl_create(OBJECT(s), "gpucc", 0x03d90000, 0xa000,
                               sar2130p_gpucc_clks,
                               ARRAY_SIZE(sar2130p_gpucc_clks));
    qcom_clkctl_create(OBJECT(s), "dispcc", 0x0af00000, 0x20000,
                       sar2130p_dispcc_clks, ARRAY_SIZE(sar2130p_dispcc_clks));
    qcom_clkctl_create(OBJECT(s), "videocc", 0x0aaf0000, 0x10000,
                       sar2130p_videocc_clks,
                       ARRAY_SIZE(sar2130p_videocc_clks));
    qcom_clkctl_create(OBJECT(s), "camcc", 0x0ade0000, 0x20000,
                       sar2130p_camcc_clks, ARRAY_SIZE(sar2130p_camcc_clks));
    qcom_clkctl_create(OBJECT(s), "apss-cc", 0x17a80000, 0x8000,
                       sar2130p_apss_clks, ARRAY_SIZE(sar2130p_apss_clks));
    qcom_clkctl_create(OBJECT(s), "apss-acd", 0x17a90000, 0x8000,
                       sar2130p_acd_clks, ARRAY_SIZE(sar2130p_acd_clks));
    qcom_clkctl_create(OBJECT(s), "aoss-cc", 0x0c2a0000, 0x10000,
                       sar2130p_aoss_clks, ARRAY_SIZE(sar2130p_aoss_clks));

    qcom_clkctl_create(OBJECT(s), "lpass-cc", 0x03c00000, 0x10000,
                       sar2130p_lpass_clks, ARRAY_SIZE(sar2130p_lpass_clks));
    qcom_clkctl_create(OBJECT(s), "turing-cc", 0x32008000, 0x1000,
                       sar2130p_turing_clks, ARRAY_SIZE(sar2130p_turing_clks));
    qcom_clkctl_create(OBJECT(s), "adsp-cc", 0x03040000, 0x10000,
                       sar2130p_adsp_clks, ARRAY_SIZE(sar2130p_adsp_clks));
    qcom_clkctl_create(OBJECT(s), "cdsp-cc", 0x32340000, 0x10000,
                       sar2130p_cdsp_clks, ARRAY_SIZE(sar2130p_cdsp_clks));

    object_property_set_link(OBJECT(&s->pimem), "dram", OBJECT(s->ddrss.dram),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->pimem), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pimem), 0, 0x00610000);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pimem), 1, 0x1c000000);

    sar2130p_add(s, TYPE_QCOM_PRNG, "prng", 0x010c0000, -1);
    sar2130p_add(s, TYPE_QCOM_SLEEP_COUNTER, "sleep-counter", 0x0c221000, -1);
    sar2130p_add(s, TYPE_QCOM_KPSS_WDT, "apss-wdt", 0x17410000, 0);
    sar2130p_add(s, TYPE_QCOM_KPSS_WDT, "apss-secure-wdt", 0x17411000, 22);

    s->aop_clk = clock_new(OBJECT(s), "aop-clk");
    clock_set_hz(s->aop_clk, AOP_HZ);
    qdev_connect_clock_in(DEVICE(&s->aop), "clk", s->aop_clk);
    object_property_set_link(OBJECT(&s->aop), "memory",
                             OBJECT(get_system_memory()), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->aop), errp)) {
        return;
    }

    sar2130p_create_aop_timer(s);
    sar2130p_create_pdc(s);
    sar2130p_create_tlmm(s);
    sar2130p_create_rpmh(s);
    sar2130p_create_vmidmts(s);
    sar2130p_create_smmus(s);

    apss = qdev_new(TYPE_QCOM_APSS);
    object_property_add_child(OBJECT(s), "apss", OBJECT(apss));
    qdev_prop_set_uint32(apss, "num-cpus", SAR2130P_NUM_CPUS);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(apss), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(apss), 0, 0x17600000);
    sysbus_mmio_map(SYS_BUS_DEVICE(apss), 1, 0x17800000);
    qdev_connect_gpio_out_named(apss, "off", 0,
                                qdev_get_gpio_in_named(s->pdc, "power-off", 0));
    for (int i = 0; i < SAR2130P_NUM_CPUS; i++) {
        qdev_connect_gpio_out_named(DEVICE(&s->cpu[i]), "power-down-request", 0,
                                    qdev_get_gpio_in_named(
                                        apss, "power-down-request", i));
        qdev_connect_gpio_out_named(DEVICE(&s->gic), "wake-request", i,
                                    qdev_get_gpio_in_named(apss, "wake", i));
    }

    crypto_hwkm = sar2130p_add(s, TYPE_QCOM_HWKM, "crypto-hwkm", 0x01df0000,
                               -1);
    object_property_set_link(OBJECT(&s->crypto), "hwkm", OBJECT(crypto_hwkm),
                             &error_abort);
    sdc1_hwkm = sar2130p_add(s, TYPE_QCOM_HWKM, "sdc1-hwkm", 0x007d0000, -1);

    /* The first is for messages and the second for computing */
    ipcc = sar2130p_add(s, TYPE_QCOM_IPCC, "ipcc", 0x0ed10000, -1);
    sysbus_connect_irq(SYS_BUS_DEVICE(ipcc), QCOM_IPCC_AOP,
                       qdev_get_gpio_in(DEVICE(&s->aop), 43));
    sysbus_connect_irq(SYS_BUS_DEVICE(ipcc), QCOM_IPCC_TZ,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0xe8));
    sysbus_connect_irq(SYS_BUS_DEVICE(ipcc), QCOM_IPCC_APSS,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0xe5));
    sar2130p_create_dsps(s, ipcc);
    compute_ipcc = sar2130p_add(s, TYPE_QCOM_IPCC, "compute-ipcc", 0x00400000,
                                -1);
    sysbus_connect_irq(SYS_BUS_DEVICE(compute_ipcc), QCOM_IPCC_APSS,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0xe6));

    tme = qdev_new(TYPE_QCOM_TME);
    object_property_add_child(OBJECT(s), "tme", OBJECT(tme));
    object_property_set_link(OBJECT(tme), "hwkm0", OBJECT(crypto_hwkm),
                             &error_abort);
    object_property_set_link(OBJECT(tme), "hwkm1", OBJECT(sdc1_hwkm),
                             &error_abort);
    object_property_set_link(OBJECT(tme), "ipcc", OBJECT(ipcc), &error_abort);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(tme), &error_fatal);
    sysbus_connect_irq(SYS_BUS_DEVICE(ipcc), QCOM_IPCC_TME,
                       qdev_get_gpio_in(tme, 0));
    sysbus_mmio_map(SYS_BUS_DEVICE(tme), 0, 0x22000000);
    sysbus_mmio_map(SYS_BUS_DEVICE(tme), 1, TME_DOORBELL);
    /* The corrected values of the fuses */
    sysbus_mmio_map(SYS_BUS_DEVICE(tme), 2, 0x221c8000);
    qdev_connect_gpio_out_named(tme, "aop-release", 0,
                                qdev_get_gpio_in_named(DEVICE(&s->aop),
                                                       "release", 0));
    sar2130p_create_serial(s);
    sar2130p_create_usb(s);
    sar2130p_create_pcie(s);
    sar2130p_create_mdss(s);
    sar2130p_create_gpu(s, gpucc);

    tsens = sar2130p_add(s, TYPE_QCOM_TSENS, "tsens", 0x0c263000, 0x1fa);
    sysbus_mmio_map(SYS_BUS_DEVICE(tsens), 1, 0x0c222000);
    sysbus_connect_irq(SYS_BUS_DEVICE(tsens), 1,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0x1fc));

    object_property_set_link(OBJECT(&s->ddrss), "memory",
                             OBJECT(get_system_memory()), &error_abort);
    object_property_set_link(OBJECT(&s->ddrss), "shrm-code",
                             OBJECT(&s->shrm_code), &error_abort);
    object_property_set_link(OBJECT(&s->ddrss), "shrm-data",
                             OBJECT(&s->shrm_data), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->ddrss), errp)) {
        return;
    }
    for (int i = 0; i < DDRSS_NUM_BLOCKS; i++) {
        static const hwaddr base[] = {
            [DDRSS_CTL] = 0x19080000,
            [DDRSS_PHY] = 0x19280000,
            [DDRSS_MC] = 0x192c0000,
            [DDRSS_LLCC] = 0x19a00000,
        };

        /* The protection units in between have precedence */
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(&s->ddrss), i, base[i], -1);
    }

    qdev_prop_set_uint32(DEVICE(&s->spmi), "num-apids-bus0", 768);
    qdev_prop_set_uint32(DEVICE(&s->spmi), "num-apids-bus1", 256);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->spmi), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->spmi), 0, SPMI_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->spmi), 1, SPMI_CHANNELS_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->spmi), 0,
                       qdev_get_gpio_in(s->pdc, PDC_PIN_SPMI));

    object_property_set_link(OBJECT(&s->sdhc1), "dma",
                             OBJECT(qcom_smmu500_master(s->apps_smmu, "sdhc1",
                                                        0x160)),
                             &error_abort);
    ice = qdev_new(TYPE_QCOM_ICE);
    object_property_add_child(OBJECT(s), "sdc1-ice", OBJECT(ice));
    object_property_set_link(OBJECT(ice), "hwkm", OBJECT(sdc1_hwkm),
                             &error_abort);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(ice), &error_fatal);
    /* Its access protection unit is in the middle of that */
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(ice), 0, SAR2130P_SDHC1_BASE + 0x4000,
                            -1);
    object_property_set_link(OBJECT(&s->sdhc1), "crypto", OBJECT(ice),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->sdhc1), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdhc1), 0, SAR2130P_SDHC1_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdhc1), 1, SAR2130P_SDHC1_BASE + 0x1000);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdhc1), 0,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0xe3));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdhc1), 1,
                       qdev_get_gpio_in(DEVICE(&s->gic), 0xde));

    object_property_set_link(OBJECT(&s->cpucp), "memory",
                             OBJECT(get_system_memory()), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->cpucp), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpucp), 0, CPUCP_TCM_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpucp), 1, CPUCP_CTRL_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cpucp), 2, CPUCP_DOORBELL);
    sar2130p_create_timer(s);

    qdev_prop_set_uint32(DEVICE(&s->crypto), "command-base", CRYPTO_BASE);
    /* TrustZone has an environment and a stream to itself */
    object_property_set_link(OBJECT(&s->crypto), "dma0",
                             OBJECT(qcom_smmu500_master(s->apps_smmu,
                                                        "crypto-hlos", 0x80)),
                             &error_abort);
    object_property_set_link(OBJECT(&s->crypto), "dma1",
                             OBJECT(qcom_smmu500_master(s->apps_smmu,
                                                        "crypto-tz", 0x82)),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->crypto), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->crypto), 0, CRYPTO_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->crypto), 1, CRYPTO_BAM_BASE);
    /* Those of the other execution environments aren't known */
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->crypto), 0,
                       qdev_get_gpio_in(DEVICE(&s->gic), 272));

    for (int i = 0; i < ARRAY_SIZE(sar2130p_xpus); i++) {
        qcom_xpu_create(OBJECT(s), sar2130p_xpus[i].base,
                        sar2130p_xpus[i].type, sar2130p_xpus[i].groups);
    }

    qcom_regbank_create(OBJECT(s), "tcsr", 0x01fc0000, 0x30000, 0,
                        sar2130p_tcsr_reset, ARRAY_SIZE(sar2130p_tcsr_reset));
    /* TLMM: the hardware information page after the GPIOs */
    s->tlmm_reset[0] = (QcomRegReset) { 0x9e014, s->jtag_id };
    qcom_regbank_create(OBJECT(s), "tlmm-misc", 0x0f100000, 0x100000, -1,
                        s->tlmm_reset, ARRAY_SIZE(s->tlmm_reset));
    qcom_regbank_create(OBJECT(s), "refgen0", 0x088e5000, 0x1000, 0,
                        sar2130p_refgen_reset,
                        ARRAY_SIZE(sar2130p_refgen_reset));
    qcom_regbank_create(OBJECT(s), "refgen1", 0x088e7000, 0x1000, 0,
                        sar2130p_refgen_reset,
                        ARRAY_SIZE(sar2130p_refgen_reset));

    /* Everything which has no model yet */
    qcom_regbank_create(OBJECT(s), "mmio", 0, 2 * GiB, -1000, NULL, 0);
}

static void sar2130p_init(Object *obj)
{
    QcomSar2130pState *s = QCOM_SAR2130P(obj);

    object_initialize_child(obj, "cluster", &s->cluster, TYPE_CPU_CLUSTER);
    qdev_prop_set_uint32(DEVICE(&s->cluster), "cluster-id", 0);
    for (int i = 0; i < SAR2130P_NUM_CPUS; i++) {
        object_initialize_child(OBJECT(&s->cluster), "cpu[*]", &s->cpu[i],
                                ARM_CPU_TYPE_NAME("cortex-a55"));
    }
    object_initialize_child(obj, "aop", &s->aop, TYPE_QCOM_AOP);
    qdev_prop_set_uint32(DEVICE(&s->aop), "cluster-id", 1);
    object_initialize_child(obj, "gic", &s->gic, gicv3_class_name());
    object_initialize_child(obj, "crypto", &s->crypto, TYPE_QCOM_CRYPTO);
    object_initialize_child(obj, "cpucp", &s->cpucp, TYPE_QCOM_CPUCP);
    object_initialize_child(obj, "ddrss", &s->ddrss, TYPE_QCOM_DDRSS);
    object_initialize_child(obj, "pimem", &s->pimem, TYPE_QCOM_PIMEM);
    object_property_add_alias(obj, "dram", OBJECT(&s->ddrss), "dram");
    object_initialize_child(obj, "spmi", &s->spmi, TYPE_QCOM_SPMI_ARB);
    object_initialize_child(obj, "sdhc1", &s->sdhc1, TYPE_QCOM_SDHCI);
}

static const Property sar2130p_properties[] = {
    /* The variant of the chip, see SAR2130P_JTAG_ID_* */
    DEFINE_PROP_UINT32("jtag-id", QcomSar2130pState, jtag_id,
                       SAR2130P_JTAG_ID_579),
    DEFINE_PROP_BOOL("panel", QcomSar2130pState, has_panel, true),
    /* How far to turn the image of the panel clockwise */
    DEFINE_PROP_UINT32("panel-rotation", QcomSar2130pState, panel_rotation, 0),
    /* The host's loudspeakers and microphone */
    DEFINE_PROP_STRING("audiodev", QcomSar2130pState, audiodev),
};

static void sar2130p_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_props(dc, sar2130p_properties);
    dc->realize = sar2130p_realize;
    dc->desc = "Qualcomm SAR2130P SoC";
    /* Uses get_system_memory() and is created by its board only */
    dc->user_creatable = false;
}

static const TypeInfo sar2130p_types[] = {
    {
        .name = TYPE_QCOM_SAR2130P,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomSar2130pState),
        .instance_init = sar2130p_init,
        .class_init = sar2130p_class_init,
    },
};
DEFINE_TYPES(sar2130p_types)
