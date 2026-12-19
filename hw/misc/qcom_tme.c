/*
 * Qualcomm Trust Management Engine (TME)
 *
 * The TME is a RISC-V core with its own mask ROM and firmware. It verifies
 * images, owns the fuses and the access protection units. Its firmware calls
 * into its ROM, which is not available, so the services are modelled here
 * rather than by running that firmware. Message formats and command numbers
 * were taken from the TME firmware and from its client in XBL.
 *
 * While booting, the mailbox is a pair of queues in shared memory, one per
 * direction:
 *
 *   0x00  magic   0x04  number of entries  0x08  produced  0x0c  consumed
 *   0x10  entries of five words:
 *         requests   { sequence, command, address, length, acknowledged }
 *         responses  { sequence, command, state, result, acknowledged }
 *
 * The boot loader does not start the always-on processor itself after loading
 * its firmware. Nothing in the other images does either, so this assumes that
 * it happens when the TME has accepted the image.
 *
 * Once the boot loader has acknowledged the last boot milestone, the TME
 * reuses the memory for a QMP mailbox to the secure world. This is the same
 * protocol as with the always-on processor, see qcom_aoss.c in Linux, with
 * two differences: the descriptor follows the buffer for messages from the
 * TME, and the length of these is in the descriptor. Messages in this mailbox
 * have a header of 8 bytes, which is returned in the response, and one CBOR
 * item. Its tag is the command, and it contains a byte string, or an integer
 * in responses to commands which failed. The non-secure world has one more of
 * these mailboxes, in shared memory and without the differences.
 *
 * The corrected values of the fuses, which the other processors read, are a
 * region of their own. With the property "secure-boot", they enable secure
 * boot and the TME checks the images which the boot loader loads: the
 * signatures of Qualcomm and of the OEM, their chains of certificates up to
 * the roots in the fuses, and the hashes of the segments. It does not check
 * the identifiers, versions, and debug settings in the metadata of the
 * images. Without "secure-boot", images are accepted unchecked. The secure
 * world reads and blows raw rows of fuses through the TME, for example when
 * it has programmed the key of the eMMC's RPMB partition.
 *
 * Differences from the hardware: commands complete immediately, and blown
 * fuses are forgotten when QEMU ends. Of the raw rows, only those with known
 * corrected values change these. The secrets of the chip are made up.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_tme.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "trace.h"

#ifdef CONFIG_GNUTLS
#include <gnutls/abstract.h>
#include <gnutls/crypto.h>
#endif

#define Q_RESP          0x0000
#define Q_REQ           0x1800
#define Q_MAGIC         0x00
#define   MAGIC_TMFW    0x57464d54
#define   MAGIC_AXSC    0x43535841
#define Q_ENTRIES       0x04
#define   NUM_ENTRIES   20
#define Q_PRODUCED      0x08
#define Q_CONSUMED      0x0c
#define Q_DATA          0x10
#define   ENTRY_SIZE    0x14
#define   ENTRY_SEQ     0x00
#define   ENTRY_CMD     0x04
#define   REQ_ADDR      0x08
#define   REQ_LEN       0x0c
#define   RESP_STATE    0x08
#define     STATE_BUSY  1
#define     STATE_DONE  2
#define   RESP_RESULT   0x0c
#define   ENTRY_ACK     0x10

/* Shared buffer for command output */
#define TME_RESPONSE    0x2040c800
#define TME_CRASH_DUMP  0x808a0000
#define TME_CRASH_DUMP_SIZE 0x40000

enum {
    CMD_FUSES_DONE = 0x05,
    CMD_IMAGE_METADATA = 0x06,
    CMD_IMAGE_REGION = 0x07,
    CMD_PIL_REGION = 0x08,
    CMD_LOCK_XPUS = 0x09,
    CMD_MILESTONE = 0x0a,
    CMD_0C = 0x0c,
    CMD_IMAGE_VERSION = 0x0d,
    CMD_0E = 0x0e,
    CMD_0F = 0x0f,
    CMD_IMAGE_HASHES = 0x10,
    CMD_IMAGE_SEGMENT = 0x11,
    CMD_IMAGE_FINISH = 0x12,
    CMD_18 = 0x18,
};

enum {
    RESULT_OK = 0,
    RESULT_FAIL = 1,
    RESULT_UNSUPPORTED = 2,
};

/* Software identifiers of images */
#define SWID_AOP        0x21

#define SEQ_STATUS_SIZE 0xc4

/* Run time mailbox */
#define QMP_DESC        0x1800
#define QMP_MAGIC       0x00
#define   MAGIC_MAIL    0x4d41494c
#define QMP_VERSION     0x04
#define   VERSION       1
#define QMP_FEATURES    0x08
#define QMP_TME         0x0c    /* states of the TME */
#define QMP_PEER        0x24    /* states of its client */
#define   QMP_LINK      0x00
#define   QMP_CH        0x08
#define     QMP_ACK     0x04    /* from the state */
#define   QMP_SIZE      0x10
#define   QMP_OFFSET    0x14
#define QMP_TX_LEN      0x3c
#define QMP_FIRST_BUF   0xc0    /* of the buffers behind the descriptor */
#define QMP_BUF_SIZE    0x800
#define STATE_UP        0x0000ffff
#define STATE_DOWN      0xffff0000

#define DOORBELL_TZ     BIT(0)

/* Run time mailbox of the non-secure world */
#define HLOS_SIGNAL     QCOM_IPCC_ID(QCOM_IPCC_APSS, 0)
#define HLOS_QMP_SIZE   0x1000

/* Shared memory, see qcom/smem.c in Linux */
#define TCSR_SMEM_INFO  0x01fd4000
#define SMEM_INFO_SIZE  0x04
#define SMEM_INFO_BASE  0x08
#define   MAGIC_SMEM_INFO   0x49494953
#define SMEM_TABLE_SIZE 0x1000
#define   MAGIC_SMEM_TABLE  0x434f5424
#define SMEM_TABLE_COUNT    0x08
#define SMEM_TABLE_ENTRIES  0x20
#define SMEM_MAX_PARTS      20
#define SMEM_ENTRY_SIZE     0x30
#define SMEM_ENTRY_HOSTS    0x0c
#define   SMEM_HOST_APSS    0
#define   SMEM_HOST_TME     14
#define   MAGIC_SMEM_PART   0x54525024
#define SMEM_PART_USED      0x0c
#define SMEM_PART_FREE      0x10
#define SMEM_ITEM_HDR       0x10
#define   SMEM_ITEM_CANARY  0xa5a5
#define   SMEM_ITEM_QMP     0x275

/* Message header and the largest CBOR heads of the tag and the byte string */
#define MSG_HDR         8
#define MSG_HEADS       6

enum {
    TCMD_KEY = 0x12f,
    TCMD_ECDSA_VERIFY = 0x132,
    TCMD_COMMIT_ROLLBACK = 0x133,
    TCMD_MEASUREMENTS = 0x134,
    TCMD_FUSE_READ = 0x12d,
    TCMD_FUSE_WRITE = 0x13c,
    TCMD_SEQUENCE = 0x140,
    TCMD_SET_FUSE_CTRL = 0x14e,
};

/* Operations of the key manager, the first word of TCMD_KEY */
enum {
    KEY_CLEAR = 0,
    KEY_GENERATE = 1,
    KEY_DERIVE = 2,
    KEY_WRAP = 3,
    KEY_UNWRAP = 4,
    KEY_IMPORT = 5,
    KEY_BROADCAST = 6,
};

/*
 * Key slots. Those for derivation have secrets of the chip, and the transport
 * key is for wrapping keys for other key managers.
 */
#define SLOT_ROOT_FIRST 8
#define SLOT_ROOT_LAST  10
#define SLOT_TRANSPORT  11
/* A key of 512 bits; software cannot see the policy */
#define POLICY_TRANSPORT 0x38

#define KEY_STATUS_SIZE 0x14
/* Key managers of crypto engines take all but the last word */
#define WRAPPED_KEY_SIZE 100
QEMU_BUILD_BUG_ON(WRAPPED_KEY_SIZE != QCOM_HWKM_BLOB_SIZE + 4);

#define MEASURE_SHA384  3

#define CURVE_P384      4
#define P384_SIZE       48

enum {
    TERR_UNSUPPORTED = 2,
    TERR_INVALID = 4,
};

static uint32_t mbox_get(QcomTmeState *s, uint32_t offset)
{
    return ldl_le_p(s->mbox + offset);
}

static void mbox_set(QcomTmeState *s, uint32_t offset, uint32_t val)
{
    stl_le_p(s->mbox + offset, val);
}

static void tme_respond(uint32_t offset, const void *buf, uint32_t len)
{
    dma_memory_write(&address_space_memory, TME_RESPONSE + offset, buf, len,
                     MEMTXATTRS_UNSPECIFIED);
}

static uint32_t tme_milestone(QcomTmeState *s, uint32_t id)
{
    uint8_t status[4 + SEQ_STATUS_SIZE] = { 0 };

    switch (id) {
    case 2:
        /*
         * Results of the sequencer images (ROM patch, debug policy, fuse
         * overrides): a flags word and up to 16 { image, status, error }.
         * None of them is present.
         */
        stl_le_p(status, SEQ_STATUS_SIZE);
        tme_respond(0, status, sizeof(status));
        return RESULT_OK;
    case 5:
    case 6:
        dma_memory_set(&address_space_memory, TME_CRASH_DUMP, 0,
                       TME_CRASH_DUMP_SIZE, MEMTXATTRS_UNSPECIFIED);
        return RESULT_OK;
    case 0:
        s->boot_done = true;
        return RESULT_OK;
    case 1:
    case 3:
        return RESULT_OK;
    default:
        return RESULT_FAIL;
    }
}

/*
 * Fuses, as offsets of their corrected values from the start of the QFPROM
 * region. Rows are 64 bits, of which the top byte is for error correction.
 */
#define FUSE_SHK            0x010
#define   SHK_PROVISIONED   BIT(25)
/* Rows which TrustZone checks are blown on a provisioned chip */
#define FUSE_LOCK0          0x040
#define   LOCK0_ROWS        0x030030a0
#define FUSE_LOCK1          0x048
#define   LOCK1_ROWS        BIT(25)
#define FUSE_LOCK2          0x050
#define   LOCK2_ROWS        BIT(24)
#define FUSE_ROOT_CERTS     0x300   /* the number of OEM roots, less one */
#define   ROOT_CERTS_SHIFT  17
#define FUSE_OEM_PK_HASH    0x500   /* 7 bytes in each row */
#define FUSE_OEM_SEC_BOOT   0x604
#define   PK_HASH_IN_FUSE   BIT(4)
#define   AUTH_EN           BIT(5)
#define FUSE_OEM_ID         0x700
#define FUSE_PRODUCT_ID     0x704

static uint64_t tme_fuse_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTmeState *s = opaque;
    uint64_t val = ldn_le_p(s->fuses + offset, size);

    trace_qcom_tme_fuse_read(offset, val);
    return val;
}

static void tme_fuse_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR, "tme: write to the fuse at 0x%" HWADDR_PRIx
                  "\n", offset);
}

static const MemoryRegionOps tme_fuse_ops = {
    .read = tme_fuse_read,
    .write = tme_fuse_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 8 },
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/* The key of the eMMC's RPMB partition is programmed */
#define RAW_FUSE_RPMB       0x218
#define   RPMB_PROVISIONED  BIT_ULL(63)

/*
 * The rows of the raw fuses which the secure world can read and blow through
 * the TME, from a table in its firmware: offset and number of rows of 8 bytes
 */
static const struct {
    uint16_t offset;
    uint16_t rows;
} tme_fuse_regions[] = {
    { 0x080, 1 }, { 0x090, 1 }, { 0x0d8, 1 }, { 0x0e0, 1 }, { 0x0e8, 1 },
    { 0x0f0, 1 }, { 0x108, 4 }, { 0x128, 7 }, { 0x198, 6 }, { 0x1c8, 12 },
    { 0x270, 13 }, { 0x2d8, 5 }, { 0x300, 5 }, { 0x328, 5 }, { 0x350, 5 },
    { 0x378, 1 }, { 0x380, 10 }, { 0x3d0, 3 }, { 0x708, 33 }, { 0x810, 238 },
    { 0xf80, 2 }, { 0xf90, 2 }, { 0xfa0, 2 }, { 0xfb0, 2 },
};

/*
 * Raw rows whose values the other processors read in the region of the
 * corrected values, at another offset: the activation and revocation of the
 * OEM's root certificates, and the RPMB.
 */
static const struct {
    uint16_t raw;
    uint16_t corrected;
} tme_fuse_copies[] = {
    { 0x080, 0x630 },
    { RAW_FUSE_RPMB, 0x450 },
};

static bool tme_fuse_row(uint32_t addr, uint32_t *offset)
{
    *offset = addr - QCOM_TME_RAW_FUSES;
    for (int i = 0; i < ARRAY_SIZE(tme_fuse_regions); i++) {
        if (*offset >= tme_fuse_regions[i].offset &&
            *offset < tme_fuse_regions[i].offset +
                      tme_fuse_regions[i].rows * 8 &&
            !(*offset & 7)) {
            return true;
        }
    }
    return false;
}

/* Blowing fuses sets bits. The corrected values follow at once. */
static void tme_fuse_blow(QcomTmeState *s, uint32_t offset, uint64_t bits)
{
    stq_le_p(s->raw_fuses + offset, ldq_le_p(s->raw_fuses + offset) | bits);
    for (int i = 0; i < ARRAY_SIZE(tme_fuse_copies); i++) {
        uint8_t *corrected = s->fuses + tme_fuse_copies[i].corrected;

        if (tme_fuse_copies[i].raw == offset) {
            stq_le_p(corrected, ldq_le_p(corrected) | bits);
        }
    }
}

static void tme_fuse_set(QcomTmeState *s, uint32_t offset, uint32_t bits)
{
    stl_le_p(s->fuses + offset, ldl_le_p(s->fuses + offset) | bits);
}

/*
 * Images are ELF files with a segment of hashes in Qualcomm's MBN format,
 * version 7: a header of ten words, then common metadata, the metadata of
 * Qualcomm and of the OEM, the SHA-384 hashes of the ELF headers and of each
 * segment, and for Qualcomm and the OEM a signature (ECDSA with P-384, in
 * DER) and the chain of its certificates. Either or both sign. Each signs the
 * header, the metadata and the hashes, where the header has no size for the
 * other's signature and certificates, and the other's metadata is zeros.
 */
#define MBN_VERSION         7
#define MBN_HEADER_SIZE     40
#define MBN_MAX_SIZE        0x8000
#define MBN_COMMON_SIZE     0x18
#define MBN_COMMON_HASH     4       /* word of the common metadata */
#define   MBN_HASH_SHA384   3
#define MBN_META_SIZE       0xe0
#define MBN_META_ROOT       3       /* word: which root signs */

enum {
    MBN_COMMON, MBN_QTI_META, MBN_OEM_META, MBN_HASHES,
    MBN_QTI_SIG, MBN_QTI_CERTS, MBN_OEM_SIG, MBN_OEM_CERTS, MBN_PARTS
};

#define SHA384_SIZE         48
#define MAX_CERTS           8
#define MAX_SEGMENT_SIZE    (64 * MiB)

/* Image authentication: { software ID, ELF header, length, 0, ... } */
#define AUTH_EHDR           1
#define AUTH_EHDR_LEN       2
#define AUTH_PHDR           4
#define AUTH_PHDR_LEN       5
#define AUTH_HASH_SEG       6
#define AUTH_HASH_SEG_LEN   7
#define AUTH_WORDS          (0xa4 / 4)

/* Segments: { software ID, phase, address, length, segment } */
#define REGION_PHASE        1
#define   PHASE_START       1
#define   PHASE_DATA        2
#define   PHASE_END         3
#define REGION_ADDR         2
#define REGION_LEN          3
#define REGION_SEGMENT      4

/* The SHA-384 hash of Qualcomm's root for signing images, in the ROM */
static const uint8_t qti_root_hash[SHA384_SIZE] = {
    0x46, 0x7f, 0x30, 0x20, 0xc4, 0xcc, 0x78, 0x8d,
    0x2a, 0x27, 0xa6, 0xe0, 0x97, 0xff, 0xa7, 0xbf,
    0xc2, 0x4e, 0x82, 0xc2, 0xd5, 0x69, 0x53, 0xd3,
    0xb4, 0x5b, 0x49, 0x4c, 0xdb, 0xa5, 0xc2, 0x42,
    0x2a, 0x94, 0x7d, 0x2c, 0x81, 0xb5, 0x75, 0x2b,
    0x8a, 0x2a, 0xc9, 0xea, 0xc8, 0xac, 0xdf, 0x34,
};

#ifdef CONFIG_GNUTLS
/* The length of the DER element at p, with its header, or 0 */
static size_t der_element(const uint8_t *p, size_t len, uint8_t *tag,
                          size_t *hdr)
{
    size_t n;

    if (len < 2) {
        return 0;
    }
    *tag = p[0];
    if (p[1] < 0x80) {
        n = p[1];
        *hdr = 2;
    } else if (p[1] == 0x81 && len >= 3) {
        n = p[2];
        *hdr = 3;
    } else if (p[1] == 0x82 && len >= 4) {
        n = p[2] << 8 | p[3];
        *hdr = 4;
    } else {
        return 0;
    }
    return n <= len - *hdr ? *hdr + n : 0;
}

typedef struct {
    const uint8_t *der, *tbs, *key, *sig;
    size_t len, tbs_len, key_len, sig_len;
} TmeCert;

static bool tme_parse_cert(const uint8_t *p, size_t len, TmeCert *c)
{
    size_t hdr, n, pos, tbs_end;
    uint8_t tag;
    int field = 0;

    n = der_element(p, len, &tag, &hdr);
    if (!n || tag != 0x30) {
        return false;
    }
    c->der = p;
    c->len = n;
    len = n;
    pos = hdr;
    n = der_element(p + pos, len - pos, &tag, &hdr);
    if (!n || tag != 0x30) {
        return false;
    }
    c->tbs = p + pos;
    c->tbs_len = n;
    tbs_end = pos + n;
    /* version (optional), serial, algorithm, issuer, validity, subject, key */
    for (pos += hdr; pos < tbs_end; pos += n, field++) {
        n = der_element(p + pos, tbs_end - pos, &tag, &hdr);
        if (!n) {
            return false;
        }
        if (field == 0 && tag != 0xa0) {
            field++;
        }
        if (field == 6) {
            c->key = p + pos;
            c->key_len = n;
            break;
        }
    }
    if (field != 6) {
        return false;
    }
    pos = tbs_end;
    n = der_element(p + pos, len - pos, &tag, &hdr);    /* algorithm */
    if (!n) {
        return false;
    }
    pos += n;
    n = der_element(p + pos, len - pos, &tag, &hdr);
    if (!n || tag != 0x03 || n - hdr < 2 || p[pos + hdr]) {
        return false;
    }
    c->sig = p + pos + hdr + 1;
    c->sig_len = n - hdr - 1;
    return true;
}

static bool tme_verify(const uint8_t *key, size_t key_len,
                       const uint8_t *data, size_t len,
                       const uint8_t *sig, size_t sig_len)
{
    gnutls_datum_t k = { (void *)key, key_len };
    gnutls_datum_t d = { (void *)data, len };
    gnutls_datum_t g = { (void *)sig, sig_len };
    gnutls_pubkey_t pubkey;
    bool ok = false;

    if (gnutls_pubkey_init(&pubkey) < 0) {
        return false;
    }
    if (gnutls_pubkey_import(pubkey, &k, GNUTLS_X509_FMT_DER) == 0) {
        ok = gnutls_pubkey_verify_data2(pubkey, GNUTLS_SIGN_ECDSA_SHA384, 0,
                                        &d, &g) >= 0;
    }
    gnutls_pubkey_deinit(pubkey);
    return ok;
}

/*
 * Check one signature of an image. The chain has the certificate of the
 * signing key, those of authorities above it, and then the roots, of which
 * root_index signs. The hash of the roots, one after the other, must be
 * root_hash.
 */
static const char *tme_check_signer(const uint8_t *msg, size_t msg_len,
                                    const uint8_t *sig, size_t sig_size,
                                    const uint8_t *chain, size_t chain_size,
                                    unsigned roots, unsigned root_index,
                                    const uint8_t *root_hash)
{
    TmeCert c[MAX_CERTS];
    uint8_t hash[SHA384_SIZE];
    unsigned n = 0, first_root;
    size_t pos = 0, sig_len, hdr;
    uint8_t tag;

    while (n < MAX_CERTS && pos < chain_size && chain[pos] == 0x30) {
        if (!tme_parse_cert(chain + pos, chain_size - pos, &c[n])) {
            return "bad certificate";
        }
        pos += c[n++].len;
    }
    if (n < roots + 1 || root_index >= roots) {
        return "too few certificates";
    }
    sig_len = der_element(sig, sig_size, &tag, &hdr);
    if (!sig_len || tag != 0x30) {
        return "bad signature";
    }
    if (!tme_verify(c[0].key, c[0].key_len, msg, msg_len, sig, sig_len)) {
        return "wrong signature";
    }
    first_root = n - roots;
    for (unsigned i = 0; i < first_root; i++) {
        const TmeCert *issuer = i + 1 < first_root ?
                                &c[i + 1] : &c[first_root + root_index];

        if (!tme_verify(issuer->key, issuer->key_len, c[i].tbs, c[i].tbs_len,
                        c[i].sig, c[i].sig_len)) {
            return "certificate not signed by its issuer";
        }
    }
    if (gnutls_hash_fast(GNUTLS_DIG_SHA384, c[first_root].der,
                         c[n - 1].der + c[n - 1].len - c[first_root].der,
                         hash) < 0 ||
        memcmp(hash, root_hash, SHA384_SIZE)) {
        return "unknown root";
    }
    return NULL;
}

static bool tme_read_mem(hwaddr addr, void *buf, size_t len)
{
    return dma_memory_read(&address_space_memory, addr, buf, len,
                           MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
}

/* Check the signatures of an image and keep the hashes of its segments */
static const char *tme_check_image(QcomTmeState *s, const uint32_t *req)
{
    uint32_t hash_len = req[AUTH_HASH_SEG_LEN];
    uint32_t hdr_len = req[AUTH_EHDR_LEN] + req[AUTH_PHDR_LEN];
    g_autofree uint8_t *seg = NULL, *msg = NULL, *hdrs = NULL;
    uint8_t hash[SHA384_SIZE];
    uint32_t size[MBN_PARTS], part[MBN_PARTS], total, signed_len;
    const char *err;

    if (hash_len < MBN_HEADER_SIZE || hash_len > MBN_MAX_SIZE ||
        req[AUTH_EHDR_LEN] > 0x40 || req[AUTH_PHDR_LEN] > 0x10000) {
        return "bad lengths";
    }
    seg = g_malloc(hash_len);
    if (!tme_read_mem(req[AUTH_HASH_SEG], seg, hash_len)) {
        return "bad address";
    }
    if (ldl_le_p(seg + 4) != MBN_VERSION) {
        return "not MBN version 7";
    }
    total = MBN_HEADER_SIZE;
    for (int i = 0; i < MBN_PARTS; i++) {
        size[i] = ldl_le_p(seg + 8 + 4 * i);
        part[i] = total;
        if (size[i] > MBN_MAX_SIZE) {
            return "bad header";
        }
        total += size[i];
    }
    if (total > hash_len || size[MBN_COMMON] != MBN_COMMON_SIZE ||
        (size[MBN_QTI_META] && size[MBN_QTI_META] != MBN_META_SIZE) ||
        (size[MBN_OEM_META] && size[MBN_OEM_META] != MBN_META_SIZE) ||
        size[MBN_HASHES] % SHA384_SIZE ||
        size[MBN_HASHES] / SHA384_SIZE > QCOM_TME_MAX_SEGMENTS ||
        !size[MBN_HASHES] ||
        ldl_le_p(seg + part[MBN_COMMON] + 4 * MBN_COMMON_HASH) !=
        MBN_HASH_SHA384) {
        return "bad header";
    }
    if (!size[MBN_QTI_SIG] && !size[MBN_OEM_SIG]) {
        return "not signed";
    }

    /* What each signs: the header, the metadata and the hashes */
    signed_len = part[MBN_QTI_SIG];
    msg = g_malloc(signed_len);
    for (int who = 0; who < 2; who++) {
        bool qti = who == 0;
        int other_meta = qti ? MBN_OEM_META : MBN_QTI_META;
        int other_sig = qti ? MBN_OEM_SIG : MBN_QTI_SIG;
        int sig = qti ? MBN_QTI_SIG : MBN_OEM_SIG;
        uint32_t meta = part[qti ? MBN_QTI_META : MBN_OEM_META];

        if (!size[sig]) {
            continue;
        }
        if (!size[qti ? MBN_QTI_META : MBN_OEM_META]) {
            return "bad header";
        }
        memcpy(msg, seg, signed_len);
        stl_le_p(msg + 8 + 4 * other_sig, 0);
        stl_le_p(msg + 8 + 4 * (other_sig + 1), 0);
        memset(msg + part[other_meta], 0, size[other_meta]);
        err = tme_check_signer(msg, signed_len, seg + part[sig], size[sig],
                               seg + part[sig + 1], size[sig + 1],
                               qti ? 1 : s->oem_root_certs,
                               ldl_le_p(seg + meta + 4 * MBN_META_ROOT),
                               qti ? qti_root_hash : s->oem_hash);
        if (err) {
            return err;
        }
    }

    /* The first hash is of the ELF header and the program headers */
    hdrs = g_malloc(hdr_len);
    if (!tme_read_mem(req[AUTH_EHDR], hdrs, req[AUTH_EHDR_LEN]) ||
        !tme_read_mem(req[AUTH_PHDR], hdrs + req[AUTH_EHDR_LEN],
                  req[AUTH_PHDR_LEN])) {
        return "bad address";
    }
    gnutls_hash_fast(GNUTLS_DIG_SHA384, hdrs, hdr_len, hash);
    if (memcmp(hash, seg + part[MBN_HASHES], SHA384_SIZE)) {
        return "headers do not match their hash";
    }
    memcpy(s->image_hashes, seg + part[MBN_HASHES], size[MBN_HASHES]);
    s->image_segments = size[MBN_HASHES] / SHA384_SIZE;
    return NULL;
}

/* Hash a segment from its parts in memory */
static const char *tme_check_segment(QcomTmeState *s, uint32_t segment)
{
    g_autoptr(GByteArray) data = g_byte_array_new();
    uint8_t hash[SHA384_SIZE];
    const uint8_t *expected;

    if (segment != s->chunk_segment || segment >= s->image_segments) {
        return "unknown segment";
    }
    for (uint32_t i = 0; i < s->num_chunks; i++) {
        uint64_t len = s->chunks[2 * i + 1];
        uint32_t old = data->len;

        if (len > MAX_SEGMENT_SIZE - old) {
            return "segment too large";
        }
        g_byte_array_set_size(data, old + len);
        if (!tme_read_mem(s->chunks[2 * i], data->data + old, len)) {
            return "bad address";
        }
    }
    expected = s->image_hashes + segment * SHA384_SIZE;
    if (!data->len) {
        return buffer_is_zero(expected, SHA384_SIZE) ? NULL :
               "segment missing";
    }
    gnutls_hash_fast(GNUTLS_DIG_SHA384, data->data, data->len, hash);
    return memcmp(hash, expected, SHA384_SIZE) ? "segment does not match "
           "its hash" : NULL;
}
#endif

/* Authenticate an image, if the fuses ask for it */
static uint32_t tme_image_metadata(QcomTmeState *s, const uint32_t *req)
{
    const char *err = NULL;

    s->image_swid = req[0];
    s->image_ok = false;
    s->image_segments = 0;
    s->num_chunks = 0;
    if (!s->secure_boot) {
        s->image_ok = true;
        return RESULT_OK;
    }
#ifdef CONFIG_GNUTLS
    err = tme_check_image(s, req);
#endif
    trace_qcom_tme_image(req[0], err ? err : "authenticated");
    if (err) {
        qemu_log_mask(LOG_GUEST_ERROR, "tme: image 0x%x: %s\n", req[0], err);
        return RESULT_FAIL;
    }
    s->image_ok = true;
    return RESULT_OK;
}

static uint32_t tme_image_region(QcomTmeState *s, const uint32_t *req)
{
    const char *err = NULL;

    if (!s->secure_boot) {
        return RESULT_OK;
    }
    if (!s->image_ok || req[0] != s->image_swid) {
        return RESULT_FAIL;
    }
    switch (req[REGION_PHASE]) {
    case PHASE_START:
        s->chunk_segment = req[REGION_SEGMENT];
        s->num_chunks = 0;
        return RESULT_OK;
    case PHASE_DATA:
        if (req[REGION_SEGMENT] != s->chunk_segment) {
            err = "data for another segment";
            break;
        }
        /* Parts which follow each other in memory are one */
        if (s->num_chunks &&
            s->chunks[2 * s->num_chunks - 2] +
            s->chunks[2 * s->num_chunks - 1] == req[REGION_ADDR]) {
            s->chunks[2 * s->num_chunks - 1] += req[REGION_LEN];
            return RESULT_OK;
        }
        if (s->num_chunks == QCOM_TME_MAX_CHUNKS) {
            err = "too many parts";
            break;
        }
        s->chunks[2 * s->num_chunks] = req[REGION_ADDR];
        s->chunks[2 * s->num_chunks + 1] = req[REGION_LEN];
        s->num_chunks++;
        return RESULT_OK;
    case PHASE_END:
#ifdef CONFIG_GNUTLS
        err = tme_check_segment(s, req[REGION_SEGMENT]);
#endif
        trace_qcom_tme_segment(req[0], req[REGION_SEGMENT], !err);
        s->num_chunks = 0;
        break;
    default:
        err = "unknown phase";
        break;
    }
    if (err) {
        qemu_log_mask(LOG_GUEST_ERROR, "tme: image 0x%x segment %u: %s\n",
                      req[0], req[REGION_SEGMENT], err);
        s->image_ok = false;
        return RESULT_FAIL;
    }
    return RESULT_OK;
}

static uint32_t tme_command(QcomTmeState *s, uint32_t cmd, uint32_t addr,
                            uint32_t len)
{
    uint32_t arg[AUTH_WORDS] = { 0 };
    uint32_t version[2] = { 0 };

    if (len) {
        dma_memory_read(&address_space_memory, addr, arg,
                        MIN(len, sizeof(arg)), MEMTXATTRS_UNSPECIFIED);
    }
    for (int i = 0; i < ARRAY_SIZE(arg); i++) {
        arg[i] = le32_to_cpu(arg[i]);
    }
    trace_qcom_tme_command(cmd, arg[0], arg[1], len);

    switch (cmd) {
    case CMD_IMAGE_METADATA:
        return tme_image_metadata(s, arg);
    case CMD_IMAGE_REGION:
        return tme_image_region(s, arg);
    case CMD_MILESTONE:
        return len >= 4 ? tme_milestone(s, arg[0]) : RESULT_FAIL;
    case CMD_FUSES_DONE:
    case CMD_PIL_REGION:
    case CMD_LOCK_XPUS:
    case CMD_IMAGE_HASHES:
    case CMD_IMAGE_SEGMENT:
        return RESULT_OK;
    case CMD_IMAGE_FINISH:
        if (s->secure_boot && !s->image_ok) {
            return RESULT_FAIL;
        }
        s->image_ok = false;
        if (s->image_swid == SWID_AOP) {
            qemu_set_irq(s->aop_release, 1);
        }
        return RESULT_OK;
    case CMD_IMAGE_VERSION:
        tme_respond(0, version, sizeof(version));
        return RESULT_OK;
    default:
        qemu_log_mask(LOG_UNIMP, "tme: command 0x%x length 0x%x\n", cmd, len);
        return cmd == CMD_0C || cmd == CMD_0E || cmd == CMD_0F ||
               cmd == CMD_18 ? RESULT_OK : RESULT_UNSUPPORTED;
    }
}

static void tme_run(QcomTmeState *s)
{
    uint32_t done;

    if (mbox_get(s, Q_REQ + Q_MAGIC) != MAGIC_AXSC) {
        return;
    }
    while ((done = mbox_get(s, Q_RESP + Q_PRODUCED)) <
           mbox_get(s, Q_REQ + Q_PRODUCED)) {
        uint32_t n = done % NUM_ENTRIES;
        uint32_t req = Q_REQ + Q_DATA + n * ENTRY_SIZE;
        uint32_t resp = Q_RESP + Q_DATA + n * ENTRY_SIZE;
        uint32_t cmd = mbox_get(s, req + ENTRY_CMD);

        mbox_set(s, resp + ENTRY_SEQ, mbox_get(s, req + ENTRY_SEQ));
        mbox_set(s, resp + ENTRY_CMD, cmd);
        mbox_set(s, resp + RESP_STATE, STATE_BUSY);
        mbox_set(s, Q_RESP + Q_PRODUCED, done + 1);
        mbox_set(s, resp + RESP_RESULT,
                 tme_command(s, cmd, mbox_get(s, req + REQ_ADDR),
                             mbox_get(s, req + REQ_LEN)));
        mbox_set(s, resp + ENTRY_ACK, 1);
        mbox_set(s, Q_RESP + Q_CONSUMED, mbox_get(s, Q_RESP + Q_CONSUMED) + 1);
        mbox_set(s, resp + RESP_STATE, STATE_DONE);
    }
}

/* The client has seen the responses to all its requests */
static bool tme_queue_idle(QcomTmeState *s)
{
    uint32_t produced = mbox_get(s, Q_REQ + Q_PRODUCED);

    return produced && mbox_get(s, Q_REQ + Q_CONSUMED) >= produced &&
           mbox_get(s, Q_REQ + Q_DATA +
                       (produced - 1) % NUM_ENTRIES * ENTRY_SIZE +
                       ENTRY_ACK) == 1;
}

/*
 * A QMP mailbox. Offsets are from its descriptor. They are in the memory of
 * the TME for the secure world, and in shared memory for the non-secure world.
 */
typedef struct {
    QcomTmeState *s;
    bool hlos;
    int32_t tx;             /* messages from the TME */
    uint32_t tx_size;
    uint32_t tx_len;        /* where their length is */
    uint32_t rx;
    uint32_t rx_size;
} TmeQmp;

static void qmp_read(const TmeQmp *q, int32_t offset, void *buf, uint32_t len)
{
    if (q->hlos) {
        dma_memory_read(&address_space_memory, q->s->hlos_qmp + offset, buf,
                        len, MEMTXATTRS_UNSPECIFIED);
    } else {
        memcpy(buf, q->s->mbox + QMP_DESC + offset, len);
    }
}

static void qmp_write(const TmeQmp *q, int32_t offset, const void *buf,
                      uint32_t len)
{
    if (q->hlos) {
        dma_memory_write(&address_space_memory, q->s->hlos_qmp + offset, buf,
                         len, MEMTXATTRS_UNSPECIFIED);
    } else {
        memcpy(q->s->mbox + QMP_DESC + offset, buf, len);
    }
}

static uint32_t qmp_get(const TmeQmp *q, int32_t offset)
{
    uint32_t val = 0;

    qmp_read(q, offset, &val, sizeof(val));
    return le32_to_cpu(val);
}

static void qmp_set(const TmeQmp *q, int32_t offset, uint32_t val)
{
    val = cpu_to_le32(val);
    qmp_write(q, offset, &val, sizeof(val));
}

/* Acknowledge a state of the other side. Returns whether it has changed. */
static bool qmp_ack(const TmeQmp *q, uint32_t state)
{
    uint32_t val = qmp_get(q, QMP_PEER + state);

    if (qmp_get(q, QMP_PEER + state + QMP_ACK) == val) {
        return false;
    }
    qmp_set(q, QMP_PEER + state + QMP_ACK, val);
    return true;
}

static void qmp_notify(const TmeQmp *q)
{
    /* The secure world polls */
    if (q->hlos && q->s->ipcc) {
        qcom_ipcc_send(q->s->ipcc, QCOM_IPCC_TME, HLOS_SIGNAL);
    }
}

static TmeQmp qmp_tz(QcomTmeState *s)
{
    return (TmeQmp) {
        .s = s,
        .tx = -QMP_DESC,
        .tx_size = QMP_BUF_SIZE,
        .tx_len = QMP_TX_LEN,
        .rx = QMP_FIRST_BUF,
        .rx_size = QMP_BUF_SIZE - QMP_FIRST_BUF,
    };
}

static TmeQmp qmp_hlos(QcomTmeState *s)
{
    return (TmeQmp) {
        .s = s,
        .hlos = true,
        .tx = QMP_FIRST_BUF,
        .tx_size = QMP_BUF_SIZE,
        .tx_len = QMP_FIRST_BUF,
        .rx = QMP_FIRST_BUF + QMP_BUF_SIZE,
        .rx_size = HLOS_QMP_SIZE - QMP_FIRST_BUF - QMP_BUF_SIZE,
    };
}

static void qmp_start(const TmeQmp *q)
{
    qmp_set(q, QMP_VERSION, VERSION);
    qmp_set(q, QMP_FEATURES, 0);
    qmp_set(q, QMP_TME + QMP_LINK, STATE_UP);
    qmp_set(q, QMP_TME + QMP_LINK + QMP_ACK, STATE_DOWN);
    qmp_set(q, QMP_TME + QMP_CH, STATE_DOWN);
    qmp_set(q, QMP_TME + QMP_CH + QMP_ACK, STATE_DOWN);
    qmp_set(q, QMP_TME + QMP_SIZE, q->tx_size);
    qmp_set(q, QMP_TME + QMP_OFFSET, abs(q->tx));
    qmp_set(q, QMP_PEER + QMP_LINK, STATE_DOWN);
    qmp_set(q, QMP_PEER + QMP_LINK + QMP_ACK, STATE_DOWN);
    qmp_set(q, QMP_PEER + QMP_CH, STATE_DOWN);
    qmp_set(q, QMP_PEER + QMP_CH + QMP_ACK, STATE_DOWN);
    qmp_set(q, QMP_PEER + QMP_SIZE, q->rx_size);
    qmp_set(q, QMP_PEER + QMP_OFFSET, q->rx);
    qmp_set(q, q->tx_len, 0);
    qmp_set(q, QMP_MAGIC, MAGIC_MAIL);
    qmp_notify(q);
}

static uint32_t tme_ldl(hwaddr addr)
{
    return address_space_ldl_le(&address_space_memory, addr,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void tme_stl(hwaddr addr, uint32_t val)
{
    address_space_stl_le(&address_space_memory, addr, val,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

/*
 * Allocate the mailbox of the non-secure world in the partition of shared
 * memory which the two have in common. Returns its address, or 0.
 */
static hwaddr smem_alloc_qmp(void)
{
    hwaddr info = tme_ldl(TCSR_SMEM_INFO), smem, table, part, item;
    uint32_t count, used;

    if (!info || tme_ldl(info) != MAGIC_SMEM_INFO) {
        return 0;
    }
    smem = tme_ldl(info + SMEM_INFO_BASE);
    table = smem + tme_ldl(info + SMEM_INFO_SIZE) - SMEM_TABLE_SIZE;
    if (tme_ldl(table) != MAGIC_SMEM_TABLE) {
        return 0;
    }
    count = MIN(tme_ldl(table + SMEM_TABLE_COUNT), SMEM_MAX_PARTS);
    for (uint32_t i = 0; i < count; i++) {
        hwaddr entry = table + SMEM_TABLE_ENTRIES + i * SMEM_ENTRY_SIZE;
        uint32_t hosts = tme_ldl(entry + SMEM_ENTRY_HOSTS);

        if (hosts != (SMEM_HOST_TME << 16 | SMEM_HOST_APSS) &&
            hosts != (SMEM_HOST_APSS << 16 | SMEM_HOST_TME)) {
            continue;
        }
        part = smem + tme_ldl(entry);
        used = tme_ldl(part + SMEM_PART_USED);
        if (tme_ldl(part) != MAGIC_SMEM_PART ||
            used + SMEM_ITEM_HDR + HLOS_QMP_SIZE >
            tme_ldl(part + SMEM_PART_FREE)) {
            return 0;
        }
        item = part + used;
        tme_stl(item, SMEM_ITEM_QMP << 16 | SMEM_ITEM_CANARY);
        tme_stl(item + 4, HLOS_QMP_SIZE);
        tme_stl(item + 8, 0);
        tme_stl(part + SMEM_PART_USED, used + SMEM_ITEM_HDR + HLOS_QMP_SIZE);
        return item + SMEM_ITEM_HDR;
    }
    return 0;
}

/* The boot loader is done with the mailbox */
static void tme_start_run_time(QcomTmeState *s)
{
    TmeQmp tz = qmp_tz(s), hlos = qmp_hlos(s);

    memset(s->mbox, 0, sizeof(s->mbox));
    qmp_start(&tz);
    s->qmp = true;

    s->hlos_qmp = smem_alloc_qmp();
    if (s->hlos_qmp) {
        qmp_start(&hlos);
        if (s->ipcc) {
            qcom_ipcc_enable(s->ipcc, QCOM_IPCC_TME, HLOS_SIGNAL);
        }
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "tme: no shared memory\n");
    }
}

/* CBOR data item head; returns its length, or 0 if it is not valid */
static uint32_t cbor_get_head(const uint8_t *buf, uint32_t len, uint8_t *major,
                              uint32_t *val)
{
    uint32_t n;

    if (!len) {
        return 0;
    }
    *major = buf[0] >> 5;
    *val = buf[0] & 0x1f;
    if (*val < 24) {
        return 1;
    }
    n = 1 << (*val - 24);
    if (n > 4 || len < n + 1) {
        return 0;
    }
    *val = ldn_be_p(buf + 1, n);
    return n + 1;
}

static uint32_t cbor_put_head(uint8_t *buf, uint8_t major, uint32_t val)
{
    uint32_t n;

    if (val < 24) {
        buf[0] = major << 5 | val;
        return 1;
    }
    n = val < 0x100 ? 0 : val < 0x10000 ? 1 : 2;
    buf[0] = major << 5 | (24 + n);
    stn_be_p(buf + 1, 1 << n, val);
    return 1 + (1 << n);
}

static void tme_key_status(uint8_t *out, bool ok)
{
    /* Status of the TME, of the sequencer, two of the key manager */
    memset(out, 0, KEY_STATUS_SIZE);
    stl_le_p(out + 8, ok ? 0 : 1);
    /* Response of the sequencer */
    stl_le_p(out + 16, ok ? 1 : 0);
}

static uint32_t tme_key_command(QcomTmeState *s, const uint8_t *in,
                                uint32_t in_len, uint8_t *out,
                                uint32_t *out_len)
{
    static const uint8_t sizes[] = {
        [KEY_CLEAR] = 0x08, [KEY_GENERATE] = 0x14, [KEY_DERIVE] = 0xf4,
        [KEY_WRAP] = 0x10, [KEY_UNWRAP] = 0x78, [KEY_IMPORT] = 0x5c,
        [KEY_BROADCAST] = 0x04,
    };
    uint32_t op = in_len >= 4 ? ldl_le_p(in) : UINT32_MAX;
    uint8_t args[0xf4], slot;
    bool ok = true;

    if (op >= ARRAY_SIZE(sizes) || in_len < sizes[op]) {
        return TERR_INVALID;
    }
    memcpy(args, in, sizes[op]);
    slot = args[4];
    *out_len = KEY_STATUS_SIZE;

    switch (op) {
    case KEY_CLEAR:
        qcom_hwkm_clear(&s->keys, slot);
        break;
    case KEY_GENERATE:
        qcom_hwkm_generate(&s->keys, slot, ldq_le_p(args + 8));
        break;
    case KEY_DERIVE: {
        uint8_t from = args[0xc];
        uint64_t policy = ldq_le_p(args + 0x18);

        /*
         * Where the keys are doesn't matter for the result, and neither does
         * the policy: TrustZone derives a key for wrapping and later the same
         * one for unwrapping, with policies which only allow that.
         */
        stl_le_p(args + 0x4, 0);
        stl_le_p(args + 0xc, 0);
        stq_le_p(args + 0x18, 0);
        ok = qcom_hwkm_derive(&s->keys, slot, from, policy, args,
                              sizeof(args));
        break;
    }
    case KEY_WRAP:
        /* The blob and its length follow the status */
        memset(out, 0, 0x7c);
        ok = qcom_hwkm_wrap(&s->keys, args[8], slot, out + KEY_STATUS_SIZE);
        stl_le_p(out + 0x78, ok ? WRAPPED_KEY_SIZE : 0);
        *out_len = 0x7c;
        break;
    case KEY_UNWRAP:
        ok = qcom_hwkm_unwrap(&s->keys, slot, args[8], args + 0xc);
        break;
    case KEY_IMPORT:
        qcom_hwkm_import(&s->keys, slot, ldq_le_p(args + 8), args + 0x10,
                         ldl_le_p(args + 0x54));
        break;
    case KEY_BROADCAST: {
        QcomHwkmKey *key = &s->keys.slots[SLOT_TRANSPORT];

        /* Engines which aren't listening keep the key they have */
        if (!key->valid) {
            qcom_hwkm_generate(&s->keys, SLOT_TRANSPORT,
                               POLICY_TRANSPORT);
        }
        for (int i = 0; i < QCOM_TME_MAX_HWKM; i++) {
            if (s->hwkm[i]) {
                qcom_hwkm_transport_key(s->hwkm[i], key->data, key->len);
            }
        }
        break;
    }
    }
    trace_qcom_tme_key(op, slot, s->keys.slots[slot].policy,
                       s->keys.slots[slot].len, ok);
    tme_key_status(out, ok);
    return 0;
}

/* Coordinates of public keys and halves of signatures are big endian */
static bool tme_ecdsa_p384_verify(const uint8_t *key, const uint8_t *hash,
                                  const uint8_t *sig)
{
    bool ok = false;
#ifdef CONFIG_GNUTLS
    const gnutls_datum_t x = { (void *)key, P384_SIZE };
    const gnutls_datum_t y = { (void *)(key + P384_SIZE), P384_SIZE };
    const gnutls_datum_t r = { (void *)sig, P384_SIZE };
    const gnutls_datum_t s = { (void *)(sig + P384_SIZE), P384_SIZE };
    const gnutls_datum_t digest = { (void *)hash, P384_SIZE };
    gnutls_datum_t der;
    gnutls_pubkey_t pubkey;

    if (gnutls_pubkey_init(&pubkey) < 0) {
        return false;
    }
    if (gnutls_pubkey_import_ecc_raw(pubkey, GNUTLS_ECC_CURVE_SECP384R1,
                                     &x, &y) == 0 &&
        gnutls_encode_rs_value(&der, &r, &s) == 0) {
        ok = gnutls_pubkey_verify_hash2(pubkey, GNUTLS_SIGN_ECDSA_SHA384, 0,
                                        &digest, &der) >= 0;
        gnutls_free(der.data);
    }
    gnutls_pubkey_deinit(pubkey);
#else
    qemu_log_mask(LOG_UNIMP,
                  "tme: verification of signatures needs GnuTLS\n");
#endif
    return ok;
}

/* The arguments are a CBOR array: the curve, the key, the hash, the signature */
static uint32_t tme_ecdsa_verify(const uint8_t *in, uint32_t in_len,
                                 uint8_t *out, uint32_t *out_len)
{
    static const uint32_t sizes[] = { 2 * P384_SIZE, P384_SIZE, 2 * P384_SIZE };
    const uint8_t *fields[ARRAY_SIZE(sizes)];
    uint32_t n, val, pos;
    uint8_t major;
    bool ok;

    pos = cbor_get_head(in, in_len, &major, &val);
    if (!pos || major != 4 || val != 1 + ARRAY_SIZE(sizes)) {
        return TERR_INVALID;
    }
    n = cbor_get_head(in + pos, in_len - pos, &major, &val);
    if (!n || major != 0 || val != CURVE_P384) {
        qemu_log_mask(LOG_UNIMP, "tme: signature with curve %u\n", val);
        return TERR_INVALID;
    }
    pos += n;
    for (int i = 0; i < ARRAY_SIZE(sizes); i++) {
        n = cbor_get_head(in + pos, in_len - pos, &major, &val);
        if (!n || major != 2 || val != sizes[i] || val > in_len - pos - n) {
            return TERR_INVALID;
        }
        fields[i] = in + pos + n;
        pos += n + val;
    }

    ok = tme_ecdsa_p384_verify(fields[0], fields[1], fields[2]);
    trace_qcom_tme_ecdsa_verify(ok);
    tme_key_status(out, ok);
    *out_len = KEY_STATUS_SIZE;
    return 0;
}

/*
 * Run a command of the secure world. Returns 0 and a result in out, or an
 * error code.
 */
#define FUSE_WRITE_MAX      64
#define FUSE_WRITE_SIZE     (FUSE_WRITE_MAX * 12 + 4)
#define FUSE_ERR_ADDRESS    0xe

static uint32_t tme_runtime_command(QcomTmeState *s, uint32_t cmd,
                                    const uint8_t *in, uint32_t in_len,
                                    uint8_t *out, uint32_t *out_len)
{
    static const uint32_t fuse_ctrl[] = { 0x221c9054, 0x221c900c, 0x221c9010 };

    trace_qcom_tme_runtime_command(cmd, in_len);

    switch (cmd) {
    case TCMD_KEY:
        return tme_key_command(s, in, in_len, out, out_len);
    case TCMD_ECDSA_VERIFY:
        return tme_ecdsa_verify(in, in_len, out, out_len);
    case TCMD_COMMIT_ROLLBACK:
        /* Blow fuses for new image versions. Versions are not checked. */
        memset(out, 0, 8);
        *out_len = 8;
        return 0;
    case TCMD_MEASUREMENTS: {
        /*
         * Two logs of image hashes, encoded as a CBOR array: their sizes,
         * then the algorithms, then the entries. Images are not measured,
         * so both are empty.
         */
        static const uint8_t logs[] = {
            0, 0, MEASURE_SHA384, MEASURE_SHA384
        };

        if (in_len < 2) {
            return TERR_INVALID;
        }
        out[0] = 4 << 5 | sizeof(logs);
        memcpy(out + 1, logs, sizeof(logs));
        *out_len = 1 + sizeof(logs);
        return 0;
    }
    case TCMD_SEQUENCE:
        /*
         * A program for the sequencer. The secure world uses this to lock
         * the configuration of access protection units, and these are not
         * enforced anyway.
         */
        stl_le_p(out, in_len && in_len % 4 == 0 ? 0 : 0x500d);
        *out_len = 4;
        return 0;
    case TCMD_FUSE_READ: {
        /* { 1, address } -> { status, row, status } */
        uint32_t offset;

        if (in_len != 8 || ldl_le_p(in) != 1) {
            return TERR_INVALID;
        }
        memset(out, 0, 16);
        if (tme_fuse_row(ldl_le_p(in + 4), &offset)) {
            memcpy(out + 4, s->raw_fuses + offset, 8);
        } else {
            stl_le_p(out, FUSE_ERR_ADDRESS);
        }
        *out_len = 16;
        return 0;
    }
    case TCMD_FUSE_WRITE: {
        /* Entries of { address, bits }, their number at the end */
        uint32_t n, offset, err = 0;

        if (in_len != FUSE_WRITE_SIZE) {
            return TERR_INVALID;
        }
        n = ldl_le_p(in + FUSE_WRITE_SIZE - 4);
        if (!n || n > FUSE_WRITE_MAX) {
            err = FUSE_ERR_ADDRESS;
        }
        for (uint32_t i = 0; i < n && !err; i++) {
            if (!tme_fuse_row(ldl_le_p(in + i * 12), &offset)) {
                err = FUSE_ERR_ADDRESS;
            }
        }
        for (uint32_t i = 0; i < n && !err; i++) {
            tme_fuse_row(ldl_le_p(in + i * 12), &offset);
            tme_fuse_blow(s, offset, ldq_le_p(in + i * 12 + 4));
            trace_qcom_tme_fuse_blow(offset, ldq_le_p(in + i * 12 + 4));
        }
        stl_le_p(out, err);
        stl_le_p(out + 4, 0);
        *out_len = 8;
        return 0;
    }
    case TCMD_SET_FUSE_CTRL:
        if (in_len != 5) {
            return TERR_INVALID;
        }
        if (in[0] == 1 && (ldl_le_p(in + 1) & 1)) {
            /* Read the fuses again. Software waits for this bit to clear. */
            stl_le_p(out, 0);
        } else if (in[0] >= 1 && in[0] <= ARRAY_SIZE(fuse_ctrl)) {
            address_space_stl_le(&address_space_memory, fuse_ctrl[in[0] - 1],
                                 ldl_le_p(in + 1), MEMTXATTRS_UNSPECIFIED,
                                 NULL);
            stl_le_p(out, 0);
        } else {
            stl_le_p(out, 3);
        }
        *out_len = 4;
        return 0;
    default:
        qemu_log_mask(LOG_UNIMP, "tme: run time command 0x%x length 0x%x\n",
                      cmd, in_len);
        return TERR_UNSUPPORTED;
    }
}

static void qmp_message(const TmeQmp *q, uint32_t len)
{
    uint8_t msg[QMP_BUF_SIZE], out[QMP_BUF_SIZE], resp[QMP_BUF_SIZE], major;
    uint32_t pos = MSG_HDR, n, cmd, size, err, out_len = 0;

    len = MIN(len, q->rx_size - 4);
    qmp_read(q, q->rx + 4, msg, len);

    if (len < MSG_HDR) {
        return;
    }
    n = cbor_get_head(msg + pos, len - pos, &major, &cmd);
    if (!n || major != 6) {
        qemu_log_mask(LOG_GUEST_ERROR, "tme: message without a command\n");
        return;
    }
    pos += n;
    n = cbor_get_head(msg + pos, len - pos, &major, &size);
    pos += n;
    if (!n || major != 2 || size > len - pos) {
        err = TERR_INVALID;
    } else {
        err = tme_runtime_command(q->s, cmd, msg + pos, size, out, &out_len);
    }

    memcpy(resp, msg, MSG_HDR);
    pos = MSG_HDR;
    pos += cbor_put_head(resp + pos, 6, cmd);
    if (err) {
        pos += cbor_put_head(resp + pos, 0, err);
    } else {
        assert(out_len <= q->tx_size - 4 - MSG_HDR - MSG_HEADS);
        pos += cbor_put_head(resp + pos, 2, out_len);
        memcpy(resp + pos, out, out_len);
        pos += out_len;
    }
    qmp_write(q, q->tx + 4, resp, pos);
    qmp_set(q, q->tx_len, pos);
}

static void qmp_run(const TmeQmp *q)
{
    uint32_t len;
    bool notify;

    if (qmp_get(q, QMP_TME + QMP_LINK + QMP_ACK) != STATE_UP) {
        return;
    }
    notify = qmp_ack(q, QMP_LINK);
    /* The service is ready as soon as the link is up */
    if (qmp_get(q, QMP_TME + QMP_CH) != STATE_UP) {
        qmp_set(q, QMP_TME + QMP_CH, STATE_UP);
        notify = true;
    }
    notify |= qmp_ack(q, QMP_CH);
    if (qmp_get(q, QMP_TME + QMP_CH + QMP_ACK) == STATE_UP &&
        qmp_get(q, QMP_PEER + QMP_CH) == STATE_UP) {
        /* A response stays in its buffer until the client has read it */
        len = qmp_get(q, q->rx);
        if (len && !qmp_get(q, q->tx_len)) {
            qmp_set(q, q->rx, 0);
            qmp_message(q, len);
            notify = true;
        }
    }
    if (notify) {
        qmp_notify(q);
    }
}

static void tme_ipcc_interrupt(void *opaque, int n, int level)
{
    QcomTmeState *s = opaque;
    TmeQmp hlos = qmp_hlos(s);

    while (level && s->ipcc &&
           qcom_ipcc_receive(s->ipcc, QCOM_IPCC_TME) != QCOM_IPCC_NONE) {
        if (s->hlos_qmp) {
            qmp_run(&hlos);
        }
    }
}

static uint64_t tme_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTmeState *s = opaque;

    return ldn_le_p(s->mbox + offset, size);
}

static void tme_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomTmeState *s = opaque;

    stn_le_p(s->mbox + offset, size, value);
    if (s->qmp) {
        return;
    }
    if (s->boot_done && tme_queue_idle(s)) {
        tme_start_run_time(s);
    } else if (offset == Q_REQ + Q_PRODUCED) {
        tme_run(s);
    }
}

static const MemoryRegionOps tme_ops = {
    .read = tme_read,
    .write = tme_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 8 },
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

static uint64_t tme_doorbell_read(void *opaque, hwaddr offset, unsigned size)
{
    return 0;
}

static void tme_doorbell_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    QcomTmeState *s = opaque;
    TmeQmp tz = qmp_tz(s);

    if ((value & DOORBELL_TZ) && s->qmp) {
        qmp_run(&tz);
    }
    if (value & ~DOORBELL_TZ) {
        qemu_log_mask(LOG_UNIMP, "tme: doorbell 0x%" PRIx64 "\n", value);
    }
}

static const MemoryRegionOps tme_doorbell_ops = {
    .read = tme_doorbell_read,
    .write = tme_doorbell_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tme_reset(DeviceState *dev)
{
    QcomTmeState *s = QCOM_TME(dev);

    memset(s->mbox, 0, sizeof(s->mbox));
    mbox_set(s, Q_RESP + Q_MAGIC, MAGIC_TMFW);
    mbox_set(s, Q_RESP + Q_ENTRIES, NUM_ENTRIES);
    s->image_swid = 0;
    s->image_ok = false;
    s->image_segments = 0;
    s->num_chunks = 0;
    s->boot_done = false;
    s->qmp = false;
    s->hlos_qmp = 0;
    memset(&s->keys, 0, sizeof(s->keys));
    for (uint8_t i = SLOT_ROOT_FIRST; i <= SLOT_ROOT_LAST; i++) {
        /* Not the secrets of any chip */
        qcom_hwkm_import(&s->keys, i, 0, &i, sizeof(i));
    }
    qemu_set_irq(s->aop_release, 0);
}

static void tme_init(Object *obj)
{
    QcomTmeState *s = QCOM_TME(obj);

    memory_region_init_io(&s->iomem, obj, &tme_ops, s, TYPE_QCOM_TME,
                          QCOM_TME_MBOX_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->doorbell, obj, &tme_doorbell_ops, s,
                          TYPE_QCOM_TME "-doorbell", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->doorbell);
    memory_region_init_io(&s->fuse_mem, obj, &tme_fuse_ops, s,
                          TYPE_QCOM_TME "-fuses", QCOM_TME_FUSE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->fuse_mem);
    qdev_init_gpio_in(DEVICE(obj), tme_ipcc_interrupt, 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->aop_release, "aop-release", 1);
    for (int i = 0; i < QCOM_TME_MAX_HWKM; i++) {
        g_autofree char *name = g_strdup_printf("hwkm%d", i);

        object_property_add_link(obj, name, TYPE_QCOM_HWKM,
                                 (Object **)&s->hwkm[i],
                                 qdev_prop_allow_set_link_before_realize,
                                 OBJ_PROP_LINK_STRONG);
    }
}

/* The fuses which enable secure boot */
static bool tme_fuse_secure_boot(QcomTmeState *s, Error **errp)
{
#ifndef CONFIG_GNUTLS
    error_setg(errp, "secure boot needs QEMU with GnuTLS");
    return false;
#endif
    if (!s->oem_pk_hash || strlen(s->oem_pk_hash) != 2 * SHA384_SIZE) {
        error_setg(errp, "oem-pk-hash must be a SHA-384 hash in hex");
        return false;
    }
    for (int i = 0; i < SHA384_SIZE; i++) {
        int hi = g_ascii_xdigit_value(s->oem_pk_hash[2 * i]);
        int lo = g_ascii_xdigit_value(s->oem_pk_hash[2 * i + 1]);

        if (hi < 0 || lo < 0) {
            error_setg(errp, "oem-pk-hash must be a SHA-384 hash in hex");
            return false;
        }
        s->oem_hash[i] = hi << 4 | lo;
        /* The low 7 bytes of each row */
        s->fuses[FUSE_OEM_PK_HASH + i / 7 * 8 + i % 7] = s->oem_hash[i];
    }
    if (s->oem_root_certs < 1 || s->oem_root_certs > 4) {
        error_setg(errp, "oem-root-certs must be 1 to 4");
        return false;
    }
    tme_fuse_set(s, FUSE_ROOT_CERTS,
                 (s->oem_root_certs - 1) << ROOT_CERTS_SHIFT);
    tme_fuse_set(s, FUSE_OEM_SEC_BOOT, AUTH_EN | PK_HASH_IN_FUSE);
    /* What a chip has after provisioning in the factory */
    tme_fuse_set(s, FUSE_SHK, SHK_PROVISIONED);
    tme_fuse_set(s, FUSE_LOCK0, LOCK0_ROWS);
    tme_fuse_set(s, FUSE_LOCK1, LOCK1_ROWS);
    tme_fuse_set(s, FUSE_LOCK2, LOCK2_ROWS);
    return true;
}

static void tme_realize(DeviceState *dev, Error **errp)
{
    QcomTmeState *s = QCOM_TME(dev);

    memset(s->fuses, 0, sizeof(s->fuses));
    stl_le_p(s->fuses + FUSE_OEM_ID, s->oem_id);
    stl_le_p(s->fuses + FUSE_PRODUCT_ID, s->oem_product_id);
    if (s->secure_boot && !tme_fuse_secure_boot(s, errp)) {
        return;
    }
    for (int i = 0; i < ARRAY_SIZE(tme_fuse_copies); i++) {
        memcpy(s->raw_fuses + tme_fuse_copies[i].raw,
               s->fuses + tme_fuse_copies[i].corrected, 8);
    }
    if (s->rpmb_provisioned) {
        tme_fuse_blow(s, RAW_FUSE_RPMB, RPMB_PROVISIONED);
    }
}

static const Property tme_properties[] = {
    DEFINE_PROP_LINK("ipcc", QcomTmeState, ipcc, TYPE_QCOM_IPCC,
                     QcomIpccState *),
    DEFINE_PROP_BOOL("secure-boot", QcomTmeState, secure_boot, false),
    DEFINE_PROP_STRING("oem-pk-hash", QcomTmeState, oem_pk_hash),
    DEFINE_PROP_UINT8("oem-root-certs", QcomTmeState, oem_root_certs, 1),
    DEFINE_PROP_UINT32("oem-id", QcomTmeState, oem_id, 0),
    DEFINE_PROP_UINT32("oem-product-id", QcomTmeState, oem_product_id, 0),
    DEFINE_PROP_BOOL("rpmb-provisioned", QcomTmeState, rpmb_provisioned,
                     false),
};

static const VMStateDescription vmstate_tme = {
    .name = TYPE_QCOM_TME,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mbox, QcomTmeState, QCOM_TME_MBOX_SIZE),
        VMSTATE_UINT32(image_swid, QcomTmeState),
        VMSTATE_BOOL(boot_done, QcomTmeState),
        VMSTATE_BOOL(qmp, QcomTmeState),
        VMSTATE_UINT64(hlos_qmp, QcomTmeState),
        VMSTATE_STRUCT(keys, QcomTmeState, 1, vmstate_qcom_hwkm_keys,
                       QcomHwkmKeys),
        VMSTATE_BOOL_V(image_ok, QcomTmeState, 2),
        VMSTATE_UINT32_V(image_segments, QcomTmeState, 2),
        VMSTATE_UINT8_ARRAY_V(image_hashes, QcomTmeState,
                              QCOM_TME_MAX_SEGMENTS * 48, 2),
        VMSTATE_UINT32_V(chunk_segment, QcomTmeState, 2),
        VMSTATE_UINT32_V(num_chunks, QcomTmeState, 2),
        VMSTATE_UINT64_ARRAY_V(chunks, QcomTmeState,
                               QCOM_TME_MAX_CHUNKS * 2, 2),
        VMSTATE_UINT8_ARRAY_V(fuses, QcomTmeState, QCOM_TME_FUSE_SIZE, 2),
        VMSTATE_UINT8_ARRAY_V(raw_fuses, QcomTmeState, QCOM_TME_FUSE_SIZE, 2),
        VMSTATE_END_OF_LIST()
    },
};

static void tme_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm Trust Management Engine";
    dc->vmsd = &vmstate_tme;
    /* Serves requests through the system memory map of its SoC */
    dc->user_creatable = false;
    dc->realize = tme_realize;
    device_class_set_legacy_reset(dc, tme_reset);
    device_class_set_props(dc, tme_properties);
}

static const TypeInfo tme_types[] = {
    {
        .name = TYPE_QCOM_TME,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomTmeState),
        .instance_init = tme_init,
        .class_init = tme_class_init,
    },
};
DEFINE_TYPES(tme_types)
