/*
 * Qualcomm Trust Management Engine (TME)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_TME_H
#define HW_MISC_QCOM_TME_H

#include "hw/core/sysbus.h"
#include "hw/misc/qcom_hwkm.h"
#include "hw/misc/qcom_ipcc.h"
#include "qom/object.h"

#define TYPE_QCOM_TME "qcom-tme"
OBJECT_DECLARE_SIMPLE_TYPE(QcomTmeState, QCOM_TME)

#define QCOM_TME_MBOX_SIZE      0x2000
#define QCOM_TME_MAX_HWKM       4
#define QCOM_TME_FUSE_SIZE      0x1000
#define QCOM_TME_RAW_FUSES      0x221c0000
/* Hashes of segments of the image being authenticated */
#define QCOM_TME_MAX_SEGMENTS   128
#define QCOM_TME_MAX_CHUNKS     16

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: the mailbox
 *  + sysbus MMIO region 1: the doorbell of the application processors
 *  + sysbus MMIO region 2: the values of the fuses (QFPROM)
 *  + property "secure-boot": the fuses enable secure boot. Images must then be
 *    signed by Qualcomm, by the OEM, or by both, as they say. The OEM's root
 *    certificates, one after the other, have the SHA-384 hash "oem-pk-hash"
 *    (in hex).
 *  + properties "oem-root-certs", "oem-id", "oem-product-id": the number of
 *    root certificates of the OEM, and the identifiers of the device
 *  + property "rpmb-provisioned": the fuse which says that the key of the
 *    eMMC's RPMB partition is programmed. Without it, the secure world
 *    programs the key, and blows the fuse.
 *  + link properties "hwkm0" to "hwkm3": key managers of crypto engines
 *  + link property "ipcc": doorbells to and from the non-secure world
 *  + unnamed GPIO input 0: interrupt of the IPCC
 *  + named GPIO output "aop-release": raised when the AOP image is accepted
 */
struct QcomTmeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion doorbell;
    uint8_t mbox[QCOM_TME_MBOX_SIZE];
    uint32_t image_swid;
    bool boot_done;
    bool qmp;
    uint64_t hlos_qmp;
    QcomHwkmKeys keys;
    QcomHwkmState *hwkm[QCOM_TME_MAX_HWKM];
    QcomIpccState *ipcc;
    qemu_irq aop_release;

    bool secure_boot;
    char *oem_pk_hash;
    uint8_t oem_hash[48];
    uint8_t oem_root_certs;
    uint32_t oem_id;
    uint32_t oem_product_id;
    bool rpmb_provisioned;
    MemoryRegion fuse_mem;
    uint8_t fuses[QCOM_TME_FUSE_SIZE];
    uint8_t raw_fuses[QCOM_TME_FUSE_SIZE];

    /* The image being authenticated */
    bool image_ok;
    uint32_t image_segments;
    uint8_t image_hashes[QCOM_TME_MAX_SEGMENTS * 48];
    uint32_t chunk_segment;
    uint32_t num_chunks;
    uint64_t chunks[QCOM_TME_MAX_CHUNKS * 2];
};

#endif
