/*
 * Qualcomm hardware key manager (HWKM)
 *
 * Keys are kept in slots, where software can use but not read them. The
 * master is part of the TME, which derives keys from secrets of the chip.
 * Crypto engines have a slave each. Keys get there as blobs, wrapped with a
 * transport key which the master sends to the slaves over a private bus.
 *
 * Software sees a slave as a pair of FIFOs. Registers are as in ice.c in
 * Linux and in TrustZone. A command begins with a word:
 *
 *   3:0 operation   12:5 slot   20:13 second slot   21 flag   31:27 length
 *
 * Responses have two words, such a word and the status.
 *
 * Differences from the hardware: The algorithms for derivation and wrapping
 * are not those of the hardware. Only the key manager can tell, as the
 * secrets of the chip aren't known either. Key policies are stored, but not
 * enforced, and neither are access rights to slots.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "crypto/hmac.h"
#include "hw/misc/qcom_hwkm.h"
#include "trace.h"

#define DIGEST_SIZE             32

/*
 * Wrapped key, as TrustZone checks it: the key with zeroes after it, a tag,
 * the policy, and zeroes again. There is no nonce, the tag depends on all of
 * the input (as in RFC 5297).
 */
#define BLOB_KEY                0x00
#define BLOB_TAG                0x44
#define BLOB_POLICY             0x54
#define BLOB_PAD                0x5c
#define TAG_SIZE                (BLOB_POLICY - BLOB_TAG)
QEMU_BUILD_BUG_ON(BLOB_KEY + QCOM_HWKM_KEY_SIZE != BLOB_TAG);

/* Fields of the policy, from the types which TrustZone has for algorithms */
#define POLICY_LENGTH(x)        extract64(x, 3, 4)

static size_t hwkm_key_length(uint64_t policy)
{
    /* DES, AES-128, TDES, P-224, AES-256, P-384, unknown, AES-256-XTS, P-521 */
    static const uint8_t sizes[] = { 8, 16, 24, 28, 32, 48, 64, 64, 68 };
    unsigned len = POLICY_LENGTH(policy);

    return len < ARRAY_SIZE(sizes) ? sizes[len] : QCOM_HWKM_KEY_SIZE;
}

static void hwkm_hmac(const QcomHwkmKey *key, const void *a, size_t a_len,
                      const void *b, size_t b_len, uint8_t *digest)
{
    g_autoptr(QCryptoHmac) hmac = NULL;
    struct iovec iov[] = {
        { .iov_base = (void *)a, .iov_len = a_len },
        { .iov_base = (void *)b, .iov_len = b_len },
    };
    size_t len = DIGEST_SIZE;

    hmac = qcrypto_hmac_new(QCRYPTO_HASH_ALGO_SHA256, key->data, key->len,
                            &error_abort);
    qcrypto_hmac_bytesv(hmac, iov, ARRAY_SIZE(iov), &digest, &len,
                        &error_abort);
}

void qcom_hwkm_clear(QcomHwkmKeys *k, uint8_t slot)
{
    memset(&k->slots[slot], 0, sizeof(k->slots[slot]));
}

void qcom_hwkm_import(QcomHwkmKeys *k, uint8_t slot, uint64_t policy,
                      const uint8_t *key, size_t len)
{
    QcomHwkmKey *dst = &k->slots[slot];

    qcom_hwkm_clear(k, slot);
    dst->len = MIN(len, QCOM_HWKM_KEY_SIZE);
    memcpy(dst->data, key, dst->len);
    dst->policy = policy;
    dst->valid = true;
}

void qcom_hwkm_generate(QcomHwkmKeys *k, uint8_t slot, uint64_t policy)
{
    uint8_t key[QCOM_HWKM_KEY_SIZE];

    qemu_guest_getrandom_nofail(key, sizeof(key));
    qcom_hwkm_import(k, slot, policy, key, hwkm_key_length(policy));
}

bool qcom_hwkm_derive(QcomHwkmKeys *k, uint8_t slot, uint8_t from,
                      uint64_t policy, const uint8_t *context, size_t len)
{
    uint8_t key[3 * DIGEST_SIZE];

    if (!k->slots[from].valid) {
        return false;
    }
    for (uint8_t i = 0; i < 3; i++) {
        hwkm_hmac(&k->slots[from], &i, 1, context, len, key + i * DIGEST_SIZE);
    }
    qcom_hwkm_import(k, slot, policy, key, hwkm_key_length(policy));
    return true;
}

/* The same operation encrypts and decrypts */
static void hwkm_crypt(const QcomHwkmKey *kwk, const uint8_t *tag,
                       uint8_t *data, size_t len)
{
    uint8_t info[] = "wrap 0", digest[DIGEST_SIZE];

    for (size_t i = 0; i < len; i++) {
        if (i % DIGEST_SIZE == 0) {
            info[5] = '0' + i / DIGEST_SIZE;
            hwkm_hmac(kwk, info, sizeof(info), tag, TAG_SIZE, digest);
        }
        data[i] ^= digest[i % DIGEST_SIZE];
    }
}

static void hwkm_tag(const QcomHwkmKey *kwk, uint64_t policy,
                     const uint8_t *data, size_t len, uint8_t *tag)
{
    uint8_t digest[DIGEST_SIZE];

    policy = cpu_to_le64(policy);
    hwkm_hmac(kwk, &policy, sizeof(policy), data, len, digest);
    memcpy(tag, digest, TAG_SIZE);
}

bool qcom_hwkm_wrap(QcomHwkmKeys *k, uint8_t slot, uint8_t kwk,
                    uint8_t blob[QCOM_HWKM_BLOB_SIZE])
{
    const QcomHwkmKey *key = &k->slots[slot];

    if (!key->valid || !k->slots[kwk].valid) {
        return false;
    }
    memset(blob, 0, QCOM_HWKM_BLOB_SIZE);
    memcpy(blob + BLOB_KEY, key->data, key->len);
    stq_le_p(blob + BLOB_POLICY, key->policy);
    hwkm_tag(&k->slots[kwk], key->policy, key->data, key->len, blob + BLOB_TAG);
    hwkm_crypt(&k->slots[kwk], blob + BLOB_TAG, blob + BLOB_KEY, key->len);
    return true;
}

bool qcom_hwkm_unwrap(QcomHwkmKeys *k, uint8_t slot, uint8_t kwk,
                      const uint8_t blob[QCOM_HWKM_BLOB_SIZE])
{
    uint64_t policy = ldq_le_p(blob + BLOB_POLICY);
    size_t len = hwkm_key_length(policy);
    uint8_t key[QCOM_HWKM_KEY_SIZE], tag[TAG_SIZE];

    if (!k->slots[kwk].valid) {
        return false;
    }
    memcpy(key, blob + BLOB_KEY, len);
    hwkm_crypt(&k->slots[kwk], blob + BLOB_TAG, key, len);
    hwkm_tag(&k->slots[kwk], policy, key, len, tag);
    if (memcmp(tag, blob + BLOB_TAG, sizeof(tag)) ||
        !buffer_is_zero(blob + BLOB_KEY + len, QCOM_HWKM_KEY_SIZE - len) ||
        !buffer_is_zero(blob + BLOB_PAD, QCOM_HWKM_BLOB_SIZE - BLOB_PAD)) {
        return false;
    }
    qcom_hwkm_import(k, slot, policy, key, len);
    return true;
}

static const VMStateDescription vmstate_key = {
    .name = "qcom-hwkm-key",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(valid, QcomHwkmKey),
        VMSTATE_UINT32(len, QcomHwkmKey),
        VMSTATE_UINT64(policy, QcomHwkmKey),
        VMSTATE_UINT8_ARRAY(data, QcomHwkmKey, QCOM_HWKM_KEY_SIZE),
        VMSTATE_END_OF_LIST()
    },
};

const VMStateDescription vmstate_qcom_hwkm_keys = {
    .name = "qcom-hwkm-keys",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(slots, QcomHwkmKeys, QCOM_HWKM_SLOTS, 1,
                             vmstate_key, QcomHwkmKey),
        VMSTATE_END_OF_LIST()
    },
};

/* Registers of a slave */
#define REG_KM_STATUS           0x1004
#define   KT_CLEAR_DONE         BIT(0)
#define   BOOT_CMD_LIST0_DONE   BIT(1)
#define   BOOT_CMD_LIST1_DONE   BIT(2)
#define   CRYPTO_BIST_DONE      BIT(7)
#define   BIST_DONE             BIT(9)
#define REG_TPKEY_CTL           0x101c
#define   TPKEY_SLOT_MASK       0xff
#define   TPKEY_ENABLE          BIT(8)
#define REG_TPKEY_STATUS        0x1020
#define   TPKEY_RECEIVED        BIT(8)
#define REG_BANK_CTL            0x2000
#define   CMD_ENABLE            BIT(0)
#define   CMD_FIFO_CLEAR        BIT(1)
#define   RSP_FIFO_CLEAR        BIT(2)
#define REG_BANK_STATUS         0x2004
#define   RSP_AVAILABLE_SHIFT   9
#define   CMD_SPACE_SHIFT       14
#define   CMD_SPACE_MAX         16
#define REG_BANK_IRQ_STATUS     0x2008
#define   IRQ_CMD_DONE          BIT(1)
#define   IRQ_RSP_NOT_EMPTY     BIT(3)
#define REG_CMD_FIRST           0x201c
#define REG_CMD_LAST            0x2058
#define REG_RSP_FIRST           0x205c
#define REG_RSP_LAST            0x2098

#define CMD_OP(x)               extract32(x, 0, 4)
#define CMD_SLOT(x)             extract32(x, 5, 8)
#define CMD_SLOT2(x)            extract32(x, 13, 8)
#define CMD_LEN(x)              extract32(x, 27, 5)

enum {
    OP_UNWRAP = 4,
    OP_CLEAR = 5,
};

enum {
    STATUS_OK = 0,
    STATUS_INVALID_OP = BIT(0),
    STATUS_INVALID_KEY = BIT(2),
};

static void hwkm_execute(QcomHwkmState *s)
{
    uint32_t info = s->cmd[0], status = STATUS_OK;
    uint8_t blob[QCOM_HWKM_BLOB_SIZE];

    switch (CMD_OP(info)) {
    case OP_UNWRAP:
        if (CMD_LEN(info) != 1 + sizeof(blob) / 4) {
            status = STATUS_INVALID_OP;
            break;
        }
        for (int i = 0; i < sizeof(blob) / 4; i++) {
            stl_le_p(blob + 4 * i, s->cmd[i + 1]);
        }
        if (!qcom_hwkm_unwrap(&s->keys, CMD_SLOT(info), CMD_SLOT2(info),
                              blob)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: cannot unwrap key\n",
                          TYPE_QCOM_HWKM);
            status = STATUS_INVALID_KEY;
        }
        break;
    case OP_CLEAR:
        qcom_hwkm_clear(&s->keys, CMD_SLOT(info));
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: operation %u\n", TYPE_QCOM_HWKM,
                      CMD_OP(info));
        status = STATUS_INVALID_OP;
        break;
    }
    trace_qcom_hwkm_command(CMD_OP(info), CMD_SLOT(info), CMD_SLOT2(info),
                            status);
    s->rsp[0] = deposit32(info, 27, 5, 2);
    s->rsp[1] = status;
    s->rsp_len = 2;
    s->regs[REG_BANK_IRQ_STATUS / 4] |= IRQ_CMD_DONE | IRQ_RSP_NOT_EMPTY;
}

static void hwkm_push(QcomHwkmState *s, uint32_t value)
{
    if (!(s->regs[REG_BANK_CTL / 4] & CMD_ENABLE)) {
        return;
    }
    s->cmd[s->cmd_len++] = value;
    if (s->cmd_len >= MAX(CMD_LEN(s->cmd[0]), 1)) {
        s->cmd_len = 0;
        hwkm_execute(s);
    }
}

static uint64_t hwkm_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomHwkmState *s = opaque;
    uint32_t value;

    switch (offset) {
    case REG_KM_STATUS:
        return KT_CLEAR_DONE | BOOT_CMD_LIST0_DONE | BOOT_CMD_LIST1_DONE |
               CRYPTO_BIST_DONE | BIST_DONE;
    case REG_BANK_STATUS:
        return CMD_SPACE_MAX << CMD_SPACE_SHIFT |
               s->rsp_len << RSP_AVAILABLE_SHIFT;
    case REG_RSP_FIRST ... REG_RSP_LAST:
        value = s->rsp[0];
        if (s->rsp_len) {
            s->rsp[0] = s->rsp[1];
            s->rsp_len--;
        }
        return value;
    default:
        return s->regs[offset / 4];
    }
}

static void hwkm_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomHwkmState *s = opaque;

    switch (offset) {
    case REG_KM_STATUS:
    case REG_TPKEY_STATUS:
    case REG_BANK_STATUS:
        break;
    case REG_BANK_CTL:
        if (value & CMD_FIFO_CLEAR) {
            s->cmd_len = 0;
        }
        if (value & RSP_FIFO_CLEAR) {
            s->rsp_len = 0;
        }
        s->regs[offset / 4] = value;
        break;
    case REG_BANK_IRQ_STATUS:
        s->regs[offset / 4] &= ~value;
        break;
    case REG_CMD_FIRST ... REG_CMD_LAST:
        hwkm_push(s, value);
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps hwkm_ops = {
    .read = hwkm_read,
    .write = hwkm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void qcom_hwkm_transport_key(QcomHwkmState *s, const uint8_t *key, size_t len)
{
    uint32_t ctl = s->regs[REG_TPKEY_CTL / 4];

    if (ctl & TPKEY_ENABLE) {
        trace_qcom_hwkm_transport_key(ctl & TPKEY_SLOT_MASK);
        qcom_hwkm_import(&s->keys, ctl & TPKEY_SLOT_MASK, 0, key, len);
        s->regs[REG_TPKEY_STATUS / 4] = TPKEY_RECEIVED |
                                        (ctl & TPKEY_SLOT_MASK);
    }
}

static void hwkm_reset(DeviceState *dev)
{
    QcomHwkmState *s = QCOM_HWKM(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(&s->keys, 0, sizeof(s->keys));
    s->cmd_len = 0;
    s->rsp_len = 0;
}

static void hwkm_init(Object *obj)
{
    QcomHwkmState *s = QCOM_HWKM(obj);

    memory_region_init_io(&s->iomem, obj, &hwkm_ops, s, TYPE_QCOM_HWKM,
                          QCOM_HWKM_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_hwkm = {
    .name = TYPE_QCOM_HWKM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomHwkmState, QCOM_HWKM_MMIO_SIZE / 4),
        VMSTATE_UINT32_ARRAY(cmd, QcomHwkmState, QCOM_HWKM_FIFO_WORDS),
        VMSTATE_UINT32(cmd_len, QcomHwkmState),
        VMSTATE_UINT32_ARRAY(rsp, QcomHwkmState, 2),
        VMSTATE_UINT32(rsp_len, QcomHwkmState),
        VMSTATE_STRUCT(keys, QcomHwkmState, 1, vmstate_qcom_hwkm_keys,
                       QcomHwkmKeys),
        VMSTATE_END_OF_LIST()
    },
};

static void hwkm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm hardware key manager";
    dc->vmsd = &vmstate_hwkm;
    device_class_set_legacy_reset(dc, hwkm_reset);
}

static const TypeInfo hwkm_types[] = {
    {
        .name = TYPE_QCOM_HWKM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomHwkmState),
        .instance_init = hwkm_init,
        .class_init = hwkm_class_init,
    },
};
DEFINE_TYPES(hwkm_types)
