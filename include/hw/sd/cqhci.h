/*
 * eMMC command queueing host controller interface (CQHCI)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SD_CQHCI_H
#define HW_SD_CQHCI_H

#include "hw/core/sysbus.h"
#include "hw/sd/sdhci.h"
#include "qom/object.h"

#define TYPE_CQHCI "cqhci"
OBJECT_DECLARE_SIMPLE_TYPE(CQHCIState, CQHCI)

#define CQHCI_MMIO_SIZE         0x200
#define CQHCI_MAX_CRYPTO_CAPS   4

/* An engine for inline encryption between memory and the card */
#define TYPE_CQHCI_CRYPTO_IF "cqhci-crypto-if"
typedef struct CQHCICryptoIfClass CQHCICryptoIfClass;
DECLARE_CLASS_CHECKERS(CQHCICryptoIfClass, CQHCI_CRYPTO_IF,
                       TYPE_CQHCI_CRYPTO_IF)
#define CQHCI_CRYPTO_IF(obj) \
    INTERFACE_CHECK(CQHCICryptoIf, (obj), TYPE_CQHCI_CRYPTO_IF)
typedef struct CQHCICryptoIf CQHCICryptoIf;

struct CQHCICryptoIfClass {
    InterfaceClass parent_class;

    /*
     * Size of a data unit with configuration @slot in bytes, or 0 if the
     * configuration is not valid
     */
    size_t (*data_unit_size)(CQHCICryptoIf *obj, unsigned slot);
    /* Encrypt or decrypt data unit number @dun in place */
    bool (*crypt)(CQHCICryptoIf *obj, unsigned slot, uint64_t dun,
                  bool encrypt, uint8_t *buf, size_t len);
};

/*
 * QEMU interface:
 *  + QOM property "sdhci": the host controller this is a part of, for the
 *    bus of the card and for DMA
 *  + QOM property "crypto": object with TYPE_CQHCI_CRYPTO_IF, optional
 *  + QOM property "crypto-slots": number of crypto configurations
 *  + QOM property "crypto-cfg-ptr": offset of these in units of 0x100
 *  + QOM property "crypto-cap": the capability register for the only
 *    algorithm
 *  + sysbus MMIO region 0: registers
 *  + sysbus IRQ 0: goes to the host controller, which has a bit for it in the
 *    normal interrupt status register
 */
struct CQHCIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUBH *bh;

    SDHCIState *sdhci;
    CQHCICryptoIf *crypto;
    uint8_t crypto_slots;
    uint8_t crypto_cfg_ptr;
    uint32_t crypto_cap;

    uint32_t regs[CQHCI_MMIO_SIZE / 4];
};

/* Reset together with the host controller */
void cqhci_reset(CQHCIState *s);

#endif
