/*
 * Qualcomm inline crypto engine (ICE)
 *
 * This encrypts data on its way from memory to storage, and decrypts it on the
 * way back. The host controller says which of the crypto configurations to use
 * for a request. The keys are in the slots of a key manager (HWKM) next to it,
 * where only the secure world can put them.
 *
 * Not implemented: the legacy mode with keys in registers of the engine,
 * other algorithms than AES-256-XTS, the test bus and the error interrupts.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "crypto/cipher.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_ice.h"
#include "hw/sd/cqhci.h"
#include "migration/vmstate.h"
#include "trace.h"

#define ICE_CONTROL             0x0000
#define   CONTROL_LEGACY        BIT(0)
#define ICE_VERSION             0x0008
#define   VERSION_3_2_1         0x03020001      /* assumed */
#define ICE_FUSE_SETTING        0x0010
#define ICE_BIST_STATUS         0x0070

/* Crypto configurations, in the layout of the standard for CQHCI and UFS */
#define ICE_CRYPTOCFG           0x4000
#define   CRYPTOCFG_STRIDE      0x80
#define   CRYPTOCFG_WORD16      0x40
#define   CFG_DUSIZE(x)         extract32(x, 0, 8)      /* in 512 bytes */
#define   CFG_CAP(x)            extract32(x, 8, 8)
#define   CFG_ENABLE            BIT(31)

/* The key manager has two slots for each key, the first ones are for others */
#define HWKM_SLOT(slot)         (10 + 2 * (slot))

#define XTS_KEY_SIZE            64

static uint32_t ice_config(QcomIceState *s, unsigned slot)
{
    if (slot >= QCOM_ICE_SLOTS) {
        return 0;
    }
    return s->regs[(ICE_CRYPTOCFG + slot * CRYPTOCFG_STRIDE +
                    CRYPTOCFG_WORD16) / 4];
}

static size_t ice_data_unit_size(CQHCICryptoIf *obj, unsigned slot)
{
    QcomIceState *s = QCOM_ICE(obj);
    uint32_t cfg = ice_config(s, slot);

    if (!(cfg & CFG_ENABLE) || CFG_CAP(cfg) || !is_power_of_2(CFG_DUSIZE(cfg))) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: configuration %u is not valid: 0x%08x\n",
                      DEVICE(s)->canonical_path, slot, cfg);
        return 0;
    }
    return CFG_DUSIZE(cfg) * 512;
}

static bool ice_crypt(CQHCICryptoIf *obj, unsigned slot, uint64_t dun,
                      bool encrypt, uint8_t *buf, size_t len)
{
    QcomIceState *s = QCOM_ICE(obj);
    const QcomHwkmKey *key = &s->hwkm->keys.slots[HWKM_SLOT(slot)];
    g_autoptr(QCryptoCipher) cipher = NULL;
    uint8_t iv[16] = {};
    Error *err = NULL;

    if (!key->valid || key->len < XTS_KEY_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: no key for configuration %u\n",
                      DEVICE(s)->canonical_path, slot);
        return false;
    }
    stq_le_p(iv, dun);
    cipher = qcrypto_cipher_new(QCRYPTO_CIPHER_ALGO_AES_256,
                                QCRYPTO_CIPHER_MODE_XTS, key->data,
                                XTS_KEY_SIZE, &err);
    if (!cipher ||
        qcrypto_cipher_setiv(cipher, iv, sizeof(iv), &err) < 0 ||
        (encrypt ? qcrypto_cipher_encrypt(cipher, buf, buf, len, &err)
                 : qcrypto_cipher_decrypt(cipher, buf, buf, len, &err)) < 0) {
        error_report_err(err);
        return false;
    }
    return true;
}

static uint64_t ice_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomIceState *s = opaque;
    uint32_t value = s->regs[offset / 4];

    trace_qcom_ice_read(offset, value);
    return value;
}

static void ice_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomIceState *s = opaque;

    trace_qcom_ice_write(offset, value);
    switch (offset) {
    case ICE_VERSION:
    case ICE_FUSE_SETTING:
    case ICE_BIST_STATUS:
        return;
    }
    s->regs[offset / 4] = value;
}

static const MemoryRegionOps ice_ops = {
    .read = ice_read,
    .write = ice_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void ice_reset(DeviceState *dev)
{
    QcomIceState *s = QCOM_ICE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[ICE_CONTROL / 4] = CONTROL_LEGACY;
    s->regs[ICE_VERSION / 4] = VERSION_3_2_1;
}

static void ice_realize(DeviceState *dev, Error **errp)
{
    if (!QCOM_ICE(dev)->hwkm) {
        error_setg(errp, "hwkm property was not set");
    }
}

static void ice_init(Object *obj)
{
    QcomIceState *s = QCOM_ICE(obj);

    memory_region_init_io(&s->iomem, obj, &ice_ops, s, TYPE_QCOM_ICE,
                          QCOM_ICE_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_ice = {
    .name = TYPE_QCOM_ICE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomIceState, QCOM_ICE_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ice_properties[] = {
    DEFINE_PROP_LINK("hwkm", QcomIceState, hwkm, TYPE_QCOM_HWKM,
                     QcomHwkmState *),
};

static void ice_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    CQHCICryptoIfClass *cc = CQHCI_CRYPTO_IF_CLASS(klass);

    dc->desc = "Qualcomm inline crypto engine";
    dc->realize = ice_realize;
    dc->vmsd = &vmstate_ice;
    device_class_set_legacy_reset(dc, ice_reset);
    device_class_set_props(dc, ice_properties);
    cc->data_unit_size = ice_data_unit_size;
    cc->crypt = ice_crypt;
}

static const TypeInfo ice_types[] = {
    {
        .name = TYPE_QCOM_ICE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomIceState),
        .instance_init = ice_init,
        .class_init = ice_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_CQHCI_CRYPTO_IF },
            { }
        },
    },
};
DEFINE_TYPES(ice_types)
