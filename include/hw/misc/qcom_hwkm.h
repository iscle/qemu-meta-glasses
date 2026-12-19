/*
 * Qualcomm hardware key manager (HWKM)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_HWKM_H
#define HW_MISC_QCOM_HWKM_H

#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

/* Key slots, as in the TME (master) and in crypto engines (slaves) */

#define QCOM_HWKM_SLOTS         256
#define QCOM_HWKM_KEY_SIZE      68
#define QCOM_HWKM_BLOB_SIZE     96

typedef struct QcomHwkmKey {
    bool valid;
    uint32_t len;
    uint64_t policy;
    uint8_t data[QCOM_HWKM_KEY_SIZE];
} QcomHwkmKey;

typedef struct QcomHwkmKeys {
    QcomHwkmKey slots[QCOM_HWKM_SLOTS];
} QcomHwkmKeys;

extern const VMStateDescription vmstate_qcom_hwkm_keys;

void qcom_hwkm_clear(QcomHwkmKeys *k, uint8_t slot);
void qcom_hwkm_import(QcomHwkmKeys *k, uint8_t slot, uint64_t policy,
                      const uint8_t *key, size_t len);
void qcom_hwkm_generate(QcomHwkmKeys *k, uint8_t slot, uint64_t policy);
/* These return false if the key at from or kwk is missing */
bool qcom_hwkm_derive(QcomHwkmKeys *k, uint8_t slot, uint8_t from,
                      uint64_t policy, const uint8_t *context, size_t len);
bool qcom_hwkm_wrap(QcomHwkmKeys *k, uint8_t slot, uint8_t kwk,
                    uint8_t blob[QCOM_HWKM_BLOB_SIZE]);
/* Also returns false if the blob was not made with kwk */
bool qcom_hwkm_unwrap(QcomHwkmKeys *k, uint8_t slot, uint8_t kwk,
                      const uint8_t blob[QCOM_HWKM_BLOB_SIZE]);

/* The key manager of a crypto engine */

#define TYPE_QCOM_HWKM "qcom-hwkm"
OBJECT_DECLARE_SIMPLE_TYPE(QcomHwkmState, QCOM_HWKM)

#define QCOM_HWKM_MMIO_SIZE     0x6000
#define QCOM_HWKM_FIFO_WORDS    32

struct QcomHwkmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[QCOM_HWKM_MMIO_SIZE / 4];
    uint32_t cmd[QCOM_HWKM_FIFO_WORDS];
    uint32_t cmd_len;
    uint32_t rsp[2];
    uint32_t rsp_len;
    QcomHwkmKeys keys;
};

/* Offer a transport key, which is taken if software has enabled that */
void qcom_hwkm_transport_key(QcomHwkmState *s, const uint8_t *key, size_t len);

#endif
