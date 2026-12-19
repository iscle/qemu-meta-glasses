/*
 * Qualcomm crypto engine 5
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_CRYPTO_H
#define HW_MISC_QCOM_CRYPTO_H

#include "hw/core/sysbus.h"
#include "hw/dma/qcom_bam.h"
#include "hw/misc/qcom_hwkm.h"
#include "qom/object.h"

#define TYPE_QCOM_CRYPTO "qcom-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(QcomCryptoState, QCOM_CRYPTO)

#define QCOM_CRYPTO_PIPE_PAIRS  10
#define QCOM_CRYPTO_REGS_SIZE   0x6000

/*
 * MMIO region 0: engine, 1: BAM
 * Link property "hwkm": the key manager with the hardware keys
 * Interrupts: of the BAM, one per execution environment
 */
struct QcomCryptoState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QcomBamState bam;

    uint32_t command_base;
    QcomHwkmState *hwkm;

    uint32_t regs[QCOM_CRYPTO_REGS_SIZE / 4];
    uint8_t state;
    bool dump;                  /* write the results after the data */
    uint32_t goproc;            /* register which started the operation */
    uint32_t pair;              /* pipe pair of the operation */
    uint32_t total;             /* bytes of input */
    GByteArray *in;
    GByteArray *out;
    uint32_t out_pos;
};

#endif
