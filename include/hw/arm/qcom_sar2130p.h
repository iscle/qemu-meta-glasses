/*
 * Qualcomm SAR2130P ("Aurora") SoC emulation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_QCOM_SAR2130P_H
#define HW_ARM_QCOM_SAR2130P_H

#include "hw/arm/qcom_smmu500.h"
#include "hw/misc/qcom_cpucp.h"
#include "hw/misc/qcom_crypto.h"
#include "hw/core/sysbus.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/cpu/cluster.h"
#include "hw/misc/qcom_aop.h"
#include "hw/misc/qcom_ddrss.h"
#include "hw/misc/qcom_pimem.h"
#include "hw/misc/qcom_regbank.h"
#include "hw/misc/qcom_spmi.h"
#include "hw/sd/qcom_sdhci.h"
#include "qom/object.h"
#include "target/arm/cpu.h"

#define TYPE_QCOM_SAR2130P "qcom-sar2130p"
OBJECT_DECLARE_SIMPLE_TYPE(QcomSar2130pState, QCOM_SAR2130P)

#define SAR2130P_NUM_CPUS       4
#define SAR2130P_NUM_SPIS       960
#define SAR2130P_XO_HZ          19200000
#define SAR2130P_DDR_BASE       0x80000000ULL
#define SAR2130P_SDHC1_BASE     0x007c4000

/* Variants of the chip, by the SoC ID which software derives from it */
#define SAR2130P_JTAG_ID_554    0x00000209
#define SAR2130P_JTAG_ID_579    0x00000229

struct QcomSar2130pState {
    SysBusDevice parent_obj;

    CPUClusterState cluster;
    ARMCPU cpu[SAR2130P_NUM_CPUS];
    QcomAopState aop;
    Clock *aop_clk;
    DeviceState *pdc;
    DeviceState *tlmm;
    Chardev *bt_uart;           /* what is at the UART for Bluetooth */
    Object *usb_host;           /* the host at the end of the USB cable */
    uint32_t jtag_id;
    uint32_t panel_rotation;
    bool has_panel;
    QcomRegReset tlmm_reset[1];
    char *audiodev;
    DeviceState *rpmh;
    DeviceState *pcie;
    unsigned num_voters;
    QcomSmmu500State *apps_smmu;
    QcomSmmu500State *gpu_smmu;
    GICv3State gic;
    QcomSdhciState sdhc1;
    QcomSpmiArbState spmi;
    QcomCryptoState crypto;
    QcomCpucpState cpucp;
    QcomDdrssState ddrss;
    QcomPimemState pimem;

    MemoryRegion gic_messages;
    MemoryRegion pcie_window;
    MemoryRegion sys_imem;
    MemoryRegion boot_imem;
    MemoryRegion aop_code;
    MemoryRegion aop_data;
    MemoryRegion shrm_code;
    MemoryRegion shrm_data;
    MemoryRegion tme_ram;
    MemoryRegion tme_seq_ram;

    uint64_t pbl_entry;
};

/*
 * High-level replacement for the APSS primary boot loader (mask ROM).
 * sar2130p_pbl_init() loads the XBL container @file and the shared data block.
 * sar2130p_pbl_run() is to be called after each reset of the machine, and
 * initializes the boot device and enters the XBL loader.
 */
void sar2130p_pbl_init(QcomSar2130pState *s, const char *file, Error **errp);
void sar2130p_pbl_run(QcomSar2130pState *s);

#endif
