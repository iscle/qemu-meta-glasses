/*
 * Qualcomm crypto engine 5
 *
 * An operation covers one segment of data, in which one part is encrypted or
 * decrypted and another is authenticated. The data goes through a pair of
 * pipes of the BAM in front of the engine. After it, the engine can write the
 * registers with results into the second pipe.
 *
 * The registers are described by the Linux driver (drivers/crypto/qce). Those
 * for keys of pipes and the time counter are known from Qualcomm's TrustZone.
 *
 * Not implemented: the wireless ciphers, HMAC with SHA-384 and up, data
 * through registers, expiry of keys. The time an operation takes isn't
 * modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "crypto/aes.h"
#include "crypto/cipher.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_crypto.h"
#include "migration/vmstate.h"
#include "trace.h"

#define REG_VERSION             0x0000
#define   VERSION               0x05070000
#define REG_STATUS              0x0100
#define   STATUS_SW_ERR         BIT(0)
#define   STATUS_DONE           BIT(1)
#define   STATUS_AUTH_BUSY      BIT(8)
#define   STATUS_ENCR_BUSY      BIT(9)
#define   STATUS_MAC_FAILED     BIT(31)
#define REG_STATUS2             0x0104
#define REG_ENGINES_AVAIL       0x0108
#define   ENGINE_AES            BIT(0)
#define   ENGINE_DES            BIT(1)
#define   ENGINE_SHA            BIT(4)
#define   ENGINE_SHA512         BIT(5)
#define   ENGINE_AUTH_AES       BIT(6)
#define   ENGINE_PAIRS_SHIFT    9
#define REG_SEG_SIZE            0x0110
#define REG_GOPROC              0x0120
#define   GO                    BIT(0)
#define   GO_RESULTS_DUMP       BIT(2)
#define REG_TIMER_LO            0x0134
#define REG_TIMER_HI            0x0138
#define   TIMER_HZ              19200000
#define REG_ENCR_SEG_CFG        0x0200
#define   ENCR_ALG(v)           extract32(v, 0, 3)
#define     ALG_NONE            0
#define     ENCR_ALG_DES        1
#define     ALG_AES             2
#define   ENCR_KEY_SIZE(v)      extract32(v, 3, 3)
#define   ENCR_MODE(v)          extract32(v, 6, 4)
#define     MODE_ECB            0
#define     MODE_CBC            1
#define     MODE_CTR            2
#define     MODE_XTS            3
#define     MODE_CCM            4
#define   ENCR_ENCODE           BIT(10)
#define   ENCR_HW_KEY           BIT(14)
#define   ENCR_PIPE_KEY         BIT(15)
#define   ENCR_PIPE_KEY_2       BIT(18)
#define REG_ENCR_SEG_SIZE       0x0204
#define REG_ENCR_SEG_START      0x0208
#define REG_CNTR_IV             0x020c
#define REG_CNTR_MASK           0x021c
#define REG_ENCR_CCM_INT_CNTR   0x0220
#define REG_ENCR_XTS_DU_SIZE    0x0230
#define REG_AUTH_SEG_CFG        0x0300
#define   AUTH_ALG(v)           extract32(v, 0, 3)
#define     AUTH_ALG_SHA        1
#define   AUTH_KEY_SIZE(v)      extract32(v, 3, 3)
#define   AUTH_MODE(v)          extract32(v, 6, 3)
#define     AUTH_MODE_HMAC      1
#define     AUTH_MODE_CCM       0
#define     AUTH_MODE_CMAC      1
#define   AUTH_SIZE(v)          extract32(v, 9, 5)
#define   AUTH_POS_AFTER        BIT(14)
#define   AUTH_LAST             BIT(16)
#define   AUTH_FIRST            BIT(17)
#define   AUTH_HW_KEY           BIT(18)
#define   AUTH_PIPE_KEY         BIT(19)
#define   AUTH_COMP_EXP_MAC     BIT(24)
#define REG_AUTH_SEG_SIZE       0x0304
#define REG_AUTH_SEG_START      0x0308
#define REG_AUTH_IV             0x0310
#define REG_AUTH_INFO_NONCE     0x0350
#define REG_AUTH_BYTECNT        0x0390
#define REG_AUTH_EXP_MAC        0x03a0
#define REG_AUTH_EXP_MAC_END    0x03e0
#define REG_CONFIG              0x0400
#define   CONFIG_LITTLE_ENDIAN  BIT(9)
#define   CONFIG_PIPE_PAIR(v)   extract32(v, 5, 4)
/*
 * Where the key manager has the keys of pipe pair 0, which are followed by those
 * of the others, two slots each. Only the registers are known. The numbers are
 * made up, such that they don't overlap.
 */
#define REG_ENCR_PIPE_SLOT      0x0b00
#define   ENCR_PIPE_SLOT        4
#define REG_ENCR_PIPE_SLOT_2    0x0b08
#define   ENCR_PIPE_SLOT_2      (ENCR_PIPE_SLOT + 2 * QCOM_CRYPTO_PIPE_PAIRS)
#define REG_AUTH_PIPE_SLOT      0x0b10
#define   AUTH_PIPE_SLOT        64
/* And those of the keys for the next two */
#define REG_QC_KEY_SLOT         0x0b14
#define   QC_KEY_SLOT           0
#define REG_OEM_KEY_SLOT        0x0b18
#define   OEM_KEY_SLOT          2
#define REG_GOPROC_QC_KEY       0x1000
#define REG_GOPROC_OEM_KEY      0x2000
#define REG_ENCR_KEY            0x3000
#define REG_ENCR_XTS_KEY        0x3020
#define REG_AUTH_KEY            0x3040
#define REG_AUTH_KEY_END        0x3080
#define REG_ENCR_PIPE_KEY       0x4000
#define   PIPE_KEY_STRIDE       0x20
#define   PIPE_KEY_XTS          0x200
#define   PIPE_KEY_2            0x400
#define REG_PIPE_KEY_CFG        0x4100
#define REG_PIPE_KEY_END        0x4800

/* Registers the engine writes as results: AUTH_IV, AUTH_BYTECNT, CNTR_IV, ... */
#define RESULT_DUMP_SIZE        128

#define BURST_SIZE              64
#define SHA_BLOCK_SIZE          64
#define SHA_MAX_BLOCK_SIZE      128

enum {
    STATE_IDLE,
    STATE_INPUT,
    STATE_OUTPUT,
};

/* SHA-1 and SHA-2, as operations can begin and end at any block */

static void sha1_block(uint32_t *h, const uint8_t *data)
{
    uint32_t w[80];
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];

    for (int i = 0; i < 16; i++) {
        w[i] = ldl_be_p(data + i * 4);
    }
    for (int i = 16; i < 80; i++) {
        w[i] = rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    for (int i = 0; i < 80; i++) {
        uint32_t f, t;

        if (i < 20) {
            f = ((b & c) | (~b & d)) + 0x5a827999;
        } else if (i < 40) {
            f = (b ^ c ^ d) + 0x6ed9eba1;
        } else if (i < 60) {
            f = ((b & c) | (b & d) | (c & d)) + 0x8f1bbcdc;
        } else {
            f = (b ^ c ^ d) + 0xca62c1d6;
        }
        t = rol32(a, 5) + f + e + w[i];
        e = d;
        d = c;
        c = rol32(b, 30);
        b = a;
        a = t;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
}

static void sha256_block(uint32_t *h, const uint8_t *data)
{
    static const uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
        0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    };
    uint32_t w[64], v[8];

    for (int i = 0; i < 16; i++) {
        w[i] = ldl_be_p(data + i * 4);
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ror32(w[i - 15], 7) ^ ror32(w[i - 15], 18) ^
                      w[i - 15] >> 3;
        uint32_t s1 = ror32(w[i - 2], 17) ^ ror32(w[i - 2], 19) ^
                      w[i - 2] >> 10;

        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    memcpy(v, h, sizeof(v));
    for (int i = 0; i < 64; i++) {
        uint32_t s1 = ror32(v[4], 6) ^ ror32(v[4], 11) ^ ror32(v[4], 25);
        uint32_t ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
        uint32_t t1 = v[7] + s1 + ch + k[i] + w[i];
        uint32_t s0 = ror32(v[0], 2) ^ ror32(v[0], 13) ^ ror32(v[0], 22);
        uint32_t maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);

        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + s0 + maj;
    }
    for (int i = 0; i < 8; i++) {
        h[i] += v[i];
    }
}

/* The state is in words of 32 bits, the upper half of a number first */
static void sha512_block(uint32_t *h, const uint8_t *data)
{
    static const uint64_t k[80] = {
        0x428a2f98d728ae22, 0x7137449123ef65cd, 0xb5c0fbcfec4d3b2f,
        0xe9b5dba58189dbbc, 0x3956c25bf348b538, 0x59f111f1b605d019,
        0x923f82a4af194f9b, 0xab1c5ed5da6d8118, 0xd807aa98a3030242,
        0x12835b0145706fbe, 0x243185be4ee4b28c, 0x550c7dc3d5ffb4e2,
        0x72be5d74f27b896f, 0x80deb1fe3b1696b1, 0x9bdc06a725c71235,
        0xc19bf174cf692694, 0xe49b69c19ef14ad2, 0xefbe4786384f25e3,
        0x0fc19dc68b8cd5b5, 0x240ca1cc77ac9c65, 0x2de92c6f592b0275,
        0x4a7484aa6ea6e483, 0x5cb0a9dcbd41fbd4, 0x76f988da831153b5,
        0x983e5152ee66dfab, 0xa831c66d2db43210, 0xb00327c898fb213f,
        0xbf597fc7beef0ee4, 0xc6e00bf33da88fc2, 0xd5a79147930aa725,
        0x06ca6351e003826f, 0x142929670a0e6e70, 0x27b70a8546d22ffc,
        0x2e1b21385c26c926, 0x4d2c6dfc5ac42aed, 0x53380d139d95b3df,
        0x650a73548baf63de, 0x766a0abb3c77b2a8, 0x81c2c92e47edaee6,
        0x92722c851482353b, 0xa2bfe8a14cf10364, 0xa81a664bbc423001,
        0xc24b8b70d0f89791, 0xc76c51a30654be30, 0xd192e819d6ef5218,
        0xd69906245565a910, 0xf40e35855771202a, 0x106aa07032bbd1b8,
        0x19a4c116b8d2d0c8, 0x1e376c085141ab53, 0x2748774cdf8eeb99,
        0x34b0bcb5e19b48a8, 0x391c0cb3c5c95a63, 0x4ed8aa4ae3418acb,
        0x5b9cca4f7763e373, 0x682e6ff3d6b2b8a3, 0x748f82ee5defb2fc,
        0x78a5636f43172f60, 0x84c87814a1f0ab72, 0x8cc702081a6439ec,
        0x90befffa23631e28, 0xa4506cebde82bde9, 0xbef9a3f7b2c67915,
        0xc67178f2e372532b, 0xca273eceea26619c, 0xd186b8c721c0c207,
        0xeada7dd6cde0eb1e, 0xf57d4f7fee6ed178, 0x06f067aa72176fba,
        0x0a637dc5a2c898a6, 0x113f9804bef90dae, 0x1b710b35131c471b,
        0x28db77f523047d84, 0x32caab7b40c72493, 0x3c9ebe0a15c9bebc,
        0x431d67c49c100d4c, 0x4cc5d4becb3e42b6, 0x597f299cfc657e2a,
        0x5fcb6fab3ad6faec, 0x6c44198c4a475817,
    };
    uint64_t w[80], v[8];

    for (int i = 0; i < 16; i++) {
        w[i] = ldq_be_p(data + i * 8);
    }
    for (int i = 16; i < 80; i++) {
        uint64_t s0 = ror64(w[i - 15], 1) ^ ror64(w[i - 15], 8) ^
                      w[i - 15] >> 7;
        uint64_t s1 = ror64(w[i - 2], 19) ^ ror64(w[i - 2], 61) ^
                      w[i - 2] >> 6;

        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    for (int i = 0; i < 8; i++) {
        v[i] = deposit64(h[2 * i + 1], 32, 32, h[2 * i]);
    }
    for (int i = 0; i < 80; i++) {
        uint64_t s1 = ror64(v[4], 14) ^ ror64(v[4], 18) ^ ror64(v[4], 41);
        uint64_t ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
        uint64_t t1 = v[7] + s1 + ch + k[i] + w[i];
        uint64_t s0 = ror64(v[0], 28) ^ ror64(v[0], 34) ^ ror64(v[0], 39);
        uint64_t maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);

        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + s0 + maj;
    }
    for (int i = 0; i < 8; i++) {
        uint64_t sum = deposit64(h[2 * i + 1], 32, 32, h[2 * i]) + v[i];

        h[2 * i] = sum >> 32;
        h[2 * i + 1] = sum;
    }
}

typedef struct ShaType {
    void (*block)(uint32_t *h, const uint8_t *data);
    unsigned block_size;
    unsigned words;             /* of the state */
    unsigned digest_words;
} ShaType;

/* By AUTH_SIZE */
static const ShaType sha_types[] = {
    { sha1_block, 64, 5, 5 },
    { sha256_block, 64, 8, 8 },
    { sha512_block, 128, 16, 12 },      /* SHA-384 */
    { sha512_block, 128, 16, 16 },
};

typedef struct Sha {
    uint32_t h[16];
    uint64_t count;             /* bytes so far */
    const ShaType *type;
} Sha;

static void sha_blocks(Sha *sha, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i + sha->type->block_size <= len;
         i += sha->type->block_size) {
        sha->type->block(sha->h, data + i);
    }
    sha->count += len;
}

static void sha_last(Sha *sha, const uint8_t *data, size_t len)
{
    size_t block_size = sha->type->block_size;
    size_t rest = len % block_size;
    uint8_t tail[2 * SHA_MAX_BLOCK_SIZE] = { 0 };
    /* The length is an eighth of a block, of which 8 bytes are enough here */
    size_t tail_len = rest + 1 + block_size / 8 > block_size ? 2 * block_size :
                      block_size;
    uint64_t count;

    sha_blocks(sha, data, len - rest);
    count = sha->count + rest;
    memcpy(tail, data + len - rest, rest);
    tail[rest] = 0x80;
    stq_be_p(tail + tail_len - 8, count * 8);
    sha_blocks(sha, tail, tail_len);
    sha->count = count;
}

/*
 * The registers for keys, IVs and MACs hold byte strings, in big-endian words.
 * In little-endian mode, the bus sees their bytes in the order of the string.
 */
static bool crypto_is_string(hwaddr offset)
{
    return (offset >= REG_CNTR_IV && offset < REG_CNTR_MASK) ||
           (offset >= REG_ENCR_CCM_INT_CNTR && offset < REG_ENCR_XTS_DU_SIZE) ||
           (offset >= REG_AUTH_IV && offset < REG_AUTH_BYTECNT) ||
           (offset >= REG_AUTH_EXP_MAC && offset < REG_AUTH_EXP_MAC_END) ||
           (offset >= REG_ENCR_KEY && offset < REG_AUTH_KEY_END) ||
           (offset >= REG_ENCR_PIPE_KEY && offset < REG_PIPE_KEY_CFG) ||
           (offset >= REG_ENCR_PIPE_KEY + PIPE_KEY_XTS &&
            offset < REG_PIPE_KEY_END);
}

static void crypto_get_string(QcomCryptoState *s, hwaddr offset, uint8_t *buf,
                              size_t len)
{
    for (size_t i = 0; i < len; i += 4) {
        stl_be_p(buf + i, s->regs[(offset + i) / 4]);
    }
}

static void crypto_set_string(QcomCryptoState *s, hwaddr offset,
                              const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i += 4) {
        s->regs[(offset + i) / 4] = ldl_be_p(buf + i);
    }
}

static void crypto_error(QcomCryptoState *s, const char *what, uint32_t cfg)
{
    qemu_log_mask(LOG_UNIMP, "%s: %s, configuration 0x%x\n", TYPE_QCOM_CRYPTO,
                  what, cfg);
    s->regs[REG_STATUS / 4] |= STATUS_SW_ERR;
}

static size_t aes_key_bytes(unsigned size)
{
    return 16 + 8 * MIN(size, 2);
}

/* Add to a big-endian number of 16 bytes */
static void counter_add(uint8_t *counter, uint64_t n)
{
    uint64_t low = ldq_be_p(counter + 8);

    stq_be_p(counter + 8, low + n);
    if (low + n < low) {
        stq_be_p(counter, ldq_be_p(counter) + 1);
    }
}

static bool crypto_ctr(QCryptoCipher *ecb, uint8_t *counter, uint8_t *data,
                       size_t len)
{
    uint8_t stream[256 * AES_BLOCK_SIZE];

    while (len) {
        size_t n = MIN(len, sizeof(stream));
        size_t blocks = DIV_ROUND_UP(n, AES_BLOCK_SIZE);

        for (size_t i = 0; i < blocks; i++) {
            memcpy(stream + i * AES_BLOCK_SIZE, counter, AES_BLOCK_SIZE);
            counter_add(counter, 1);
        }
        if (qcrypto_cipher_encrypt(ecb, stream, stream,
                                   blocks * AES_BLOCK_SIZE, NULL) < 0) {
            return false;
        }
        for (size_t i = 0; i < n; i++) {
            data[i] ^= stream[i];
        }
        data += n;
        len -= n;
    }
    return true;
}

/* Keys which the key manager has for the engine */
static bool crypto_slot_key(QcomCryptoState *s, uint8_t slot, uint8_t *key,
                            size_t len)
{
    memset(key, 0, len);
    if (!s->hwkm || !s->hwkm->keys.slots[slot].valid) {
        return false;
    }
    memcpy(key, s->hwkm->keys.slots[slot].data, MIN(len, QCOM_HWKM_KEY_SIZE));
    return true;
}

static void crypto_hardware_key(QcomCryptoState *s, uint8_t *key, size_t len)
{
    uint8_t slot = s->goproc == REG_GOPROC_OEM_KEY ? OEM_KEY_SLOT : QC_KEY_SLOT;

    if (!crypto_slot_key(s, slot, key, len)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: no hardware key in slot %u\n",
                      TYPE_QCOM_CRYPTO, slot);
    }
}

static void crypto_encr_key(QcomCryptoState *s, uint32_t cfg, bool xts,
                            uint8_t *key, size_t len)
{
    if (s->goproc != REG_GOPROC || (cfg & ENCR_HW_KEY)) {
        crypto_hardware_key(s, key, len);
    } else if ((cfg & ENCR_PIPE_KEY) && !xts &&
               crypto_slot_key(s, (cfg & ENCR_PIPE_KEY_2 ? ENCR_PIPE_SLOT_2 :
                                   ENCR_PIPE_SLOT) + 2 * s->pair, key, len)) {
        /* Software may use the key manager or the registers */
    } else if (cfg & ENCR_PIPE_KEY) {
        crypto_get_string(s, REG_ENCR_PIPE_KEY + s->pair * PIPE_KEY_STRIDE +
                          (xts ? PIPE_KEY_XTS : 0) +
                          (cfg & ENCR_PIPE_KEY_2 ? PIPE_KEY_2 : 0), key, len);
    } else {
        crypto_get_string(s, xts ? REG_ENCR_XTS_KEY : REG_ENCR_KEY, key, len);
    }
}

static bool crypto_auth_key(QcomCryptoState *s, uint32_t cfg, uint8_t *key,
                            size_t len)
{
    if (s->goproc != REG_GOPROC || (cfg & AUTH_HW_KEY)) {
        crypto_hardware_key(s, key, len);
        return true;
    }
    if (cfg & AUTH_PIPE_KEY) {
        return crypto_slot_key(s, AUTH_PIPE_SLOT + 2 * s->pair, key, len);
    }
    crypto_get_string(s, REG_AUTH_KEY, key, len);
    return true;
}

/* Encrypt or decrypt. Returns whether that was possible. */
static bool crypto_cipher(QcomCryptoState *s, uint32_t cfg, uint8_t *data,
                          size_t len)
{
    g_autoptr(QCryptoCipher) cipher = NULL;
    bool aes = ENCR_ALG(cfg) == ALG_AES;
    bool encode = cfg & ENCR_ENCODE;
    unsigned mode = ENCR_MODE(cfg);
    size_t block = aes ? AES_BLOCK_SIZE : 8;
    QCryptoCipherAlgo alg;
    uint8_t key[64], iv[AES_BLOCK_SIZE], last[AES_BLOCK_SIZE];
    size_t key_len;

    if (aes) {
        key_len = aes_key_bytes(ENCR_KEY_SIZE(cfg));
        alg = key_len == 16 ? QCRYPTO_CIPHER_ALGO_AES_128 :
              key_len == 24 ? QCRYPTO_CIPHER_ALGO_AES_192 :
              QCRYPTO_CIPHER_ALGO_AES_256;
    } else if (ENCR_ALG(cfg) == ENCR_ALG_DES && mode <= MODE_CBC) {
        key_len = ENCR_KEY_SIZE(cfg) ? 24 : 8;
        alg = ENCR_KEY_SIZE(cfg) ? QCRYPTO_CIPHER_ALGO_3DES :
              QCRYPTO_CIPHER_ALGO_DES;
    } else {
        return false;
    }
    crypto_encr_key(s, cfg, false, key, key_len);
    crypto_get_string(s, REG_CNTR_IV, iv, sizeof(iv));

    switch (mode) {
    case MODE_ECB:
    case MODE_CBC:
        cipher = qcrypto_cipher_new(alg, mode == MODE_CBC ?
                                    QCRYPTO_CIPHER_MODE_CBC :
                                    QCRYPTO_CIPHER_MODE_ECB, key, key_len,
                                    NULL);
        if (!cipher || len % block ||
            (mode == MODE_CBC &&
             qcrypto_cipher_setiv(cipher, iv, block, NULL) < 0)) {
            return false;
        }
        if (!len) {
            return true;
        }
        memcpy(last, data + len - block, block);
        if ((encode ? qcrypto_cipher_encrypt(cipher, data, data, len, NULL) :
             qcrypto_cipher_decrypt(cipher, data, data, len, NULL)) < 0) {
            return false;
        }
        if (mode == MODE_CBC) {
            crypto_set_string(s, REG_CNTR_IV,
                              encode ? data + len - block : last, block);
        }
        return true;
    case MODE_CTR:
    case MODE_CCM:
        cipher = qcrypto_cipher_new(alg, QCRYPTO_CIPHER_MODE_ECB, key, key_len,
                                    NULL);
        if (!cipher || !crypto_ctr(cipher, iv, data, len)) {
            return false;
        }
        crypto_set_string(s, REG_CNTR_IV, iv, sizeof(iv));
        return true;
    case MODE_XTS:
    {
        size_t unit = s->regs[REG_ENCR_XTS_DU_SIZE / 4] & MAKE_64BIT_MASK(0, 20);

        crypto_encr_key(s, cfg, true, key + key_len, key_len);
        cipher = qcrypto_cipher_new(alg, QCRYPTO_CIPHER_MODE_XTS, key,
                                    2 * key_len, NULL);
        if (!cipher || !unit) {
            return false;
        }
        for (size_t i = 0; i < len; i += unit) {
            size_t n = MIN(unit, len - i);
            uint8_t tweak[AES_BLOCK_SIZE];

            /* The registers have the number of the data unit, big-endian */
            for (int j = 0; j < sizeof(tweak); j++) {
                tweak[j] = iv[sizeof(tweak) - 1 - j];
            }
            if (qcrypto_cipher_setiv(cipher, tweak, sizeof(tweak), NULL) < 0 ||
                (encode ?
                 qcrypto_cipher_encrypt(cipher, data + i, data + i, n, NULL) :
                 qcrypto_cipher_decrypt(cipher, data + i, data + i, n, NULL))
                < 0) {
                return false;
            }
            counter_add(iv, 1);
        }
        crypto_set_string(s, REG_CNTR_IV, iv, sizeof(iv));
        return true;
    }
    default:
        return false;
    }
}

static void xor_block(uint8_t *a, const uint8_t *b, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        a[i] ^= b[i];
    }
}

static void cmac_double(uint8_t *block)
{
    uint64_t high = ldq_be_p(block);
    uint64_t low = ldq_be_p(block + 8);

    stq_be_p(block, high << 1 | low >> 63);
    stq_be_p(block + 8, low << 1 ^ (high >> 63 ? 0x87 : 0));
}

/* The CBC-MAC of CCM, or CMAC */
static bool crypto_auth_aes(QcomCryptoState *s, uint32_t cfg,
                            const uint8_t *data, size_t len)
{
    bool cmac = AUTH_MODE(cfg) == AUTH_MODE_CMAC;
    bool first = cfg & AUTH_FIRST;
    /* Linux sets neither bit for a whole message */
    bool last = (cfg & AUTH_LAST) || (cmac && !first);
    uint8_t key[32], mac[AES_BLOCK_SIZE], block[AES_BLOCK_SIZE];
    AES_KEY aes;

    if (!crypto_auth_key(s, cfg, key, sizeof(key))) {
        return false;
    }
    AES_set_encrypt_key(key, aes_key_bytes(AUTH_KEY_SIZE(cfg)) * 8, &aes);
    if (!cmac && first) {
        crypto_get_string(s, REG_AUTH_INFO_NONCE, block, sizeof(block));
        AES_encrypt(block, mac, &aes);
    } else {
        crypto_get_string(s, REG_AUTH_IV, mac, sizeof(mac));
    }
    while (len > AES_BLOCK_SIZE || (len == AES_BLOCK_SIZE && !(cmac && last))) {
        xor_block(mac, data, AES_BLOCK_SIZE);
        AES_encrypt(mac, mac, &aes);
        data += AES_BLOCK_SIZE;
        len -= AES_BLOCK_SIZE;
    }
    if (cmac && last) {
        memset(block, 0, sizeof(block));
        AES_encrypt(block, block, &aes);
        cmac_double(block);
        if (len < AES_BLOCK_SIZE) {
            cmac_double(block);
            block[len] ^= 0x80;
        }
        xor_block(block, data, len);
        xor_block(mac, block, sizeof(block));
        AES_encrypt(mac, mac, &aes);
    } else if (len) {
        xor_block(mac, data, len);
        AES_encrypt(mac, mac, &aes);
    }
    if (!cmac && last) {
        crypto_get_string(s, REG_ENCR_CCM_INT_CNTR, block, sizeof(block));
        AES_encrypt(block, block, &aes);
        xor_block(mac, block, sizeof(block));
    }
    crypto_set_string(s, REG_AUTH_IV, mac, sizeof(mac));
    return true;
}

static bool crypto_auth_sha(QcomCryptoState *s, uint32_t cfg,
                            const uint8_t *data, size_t len)
{
    static const uint32_t sha1_init[5] = {
        0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0,
    };
    static const uint32_t sha256_init[8] = {
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    };
    bool hmac = AUTH_MODE(cfg) == AUTH_MODE_HMAC;
    uint8_t pad[SHA_BLOCK_SIZE];
    uint32_t *iv = &s->regs[REG_AUTH_IV / 4];
    uint32_t *count = &s->regs[REG_AUTH_BYTECNT / 4];
    const ShaType *type;
    Sha sha = { 0 };

    if (AUTH_SIZE(cfg) >= ARRAY_SIZE(sha_types)) {
        return false;
    }
    type = &sha_types[AUTH_SIZE(cfg)];
    /* There is no software which uses HMAC with more than SHA-256 */
    if ((hmac && type->block_size != SHA_BLOCK_SIZE) ||
        (!(cfg & AUTH_LAST) && len % type->block_size)) {
        return false;
    }
    sha.type = type;
    memcpy(sha.h, iv, type->words * 4);
    sha.count = count[0] | (uint64_t)count[1] << 32;
    if (hmac) {
        if (!crypto_auth_key(s, cfg, pad, sizeof(pad))) {
            return false;
        }
        for (size_t i = 0; i < sizeof(pad); i++) {
            pad[i] ^= 0x36;
        }
        if (cfg & AUTH_FIRST) {
            sha_blocks(&sha, pad, sizeof(pad));
        }
    }
    if (cfg & AUTH_LAST) {
        sha_last(&sha, data, len);
    } else {
        sha_blocks(&sha, data, len);
    }
    if (hmac && (cfg & AUTH_LAST)) {
        uint8_t digest[32];
        Sha outer = { .type = type };

        for (size_t i = 0; i < type->words; i++) {
            stl_be_p(digest + i * 4, sha.h[i]);
        }
        for (size_t i = 0; i < sizeof(pad); i++) {
            pad[i] ^= 0x36 ^ 0x5c;
        }
        memcpy(outer.h, type->words == 5 ? sha1_init : sha256_init,
               type->words * 4);
        sha_blocks(&outer, pad, sizeof(pad));
        sha_last(&outer, digest, type->words * 4);
        memcpy(sha.h, outer.h, sizeof(sha.h));
    }
    memcpy(iv, sha.h, type->words * 4);
    count[0] = sha.count;
    count[1] = sha.count >> 32;
    return true;
}

static void crypto_auth(QcomCryptoState *s, uint32_t cfg, const uint8_t *data,
                        size_t len)
{
    uint32_t start = s->regs[REG_AUTH_SEG_START / 4];
    uint32_t size = s->regs[REG_AUTH_SEG_SIZE / 4];

    if (start > len || size > len - start) {
        crypto_error(s, "authentication segment too long", cfg);
        return;
    }
    if (!(AUTH_ALG(cfg) == AUTH_ALG_SHA ?
          crypto_auth_sha(s, cfg, data + start, size) :
          AUTH_ALG(cfg) == ALG_AES ?
          crypto_auth_aes(s, cfg, data + start, size) : false)) {
        crypto_error(s, "unsupported authentication", cfg);
    }
    if ((cfg & AUTH_COMP_EXP_MAC) && (cfg & AUTH_LAST)) {
        bool sha = AUTH_ALG(cfg) == AUTH_ALG_SHA;
        size_t words = !sha ? DIV_ROUND_UP(AUTH_SIZE(cfg) + 1, 4) :
                       AUTH_SIZE(cfg) < ARRAY_SIZE(sha_types) ?
                       sha_types[AUTH_SIZE(cfg)].digest_words : 16;

        if (memcmp(&s->regs[REG_AUTH_IV / 4], &s->regs[REG_AUTH_EXP_MAC / 4],
                   words * 4)) {
            s->regs[REG_STATUS / 4] |= STATUS_MAC_FAILED;
        }
    }
}

static void crypto_append_results(QcomCryptoState *s)
{
    uint8_t buf[RESULT_DUMP_SIZE] = { 0 };

    /* In the order in which little-endian mode has the bytes */
    crypto_get_string(s, REG_AUTH_IV, buf, 64);
    crypto_get_string(s, REG_AUTH_BYTECNT, buf + 64, 16);
    crypto_get_string(s, REG_CNTR_IV, buf + 80, 16);
    stl_be_p(buf + 96, s->regs[REG_STATUS / 4] | STATUS_DONE);
    stl_be_p(buf + 100, s->regs[REG_STATUS2 / 4]);
    g_byte_array_append(s->out, buf, sizeof(buf));
}

static void crypto_output(QcomCryptoState *s)
{
    if (s->state != STATE_OUTPUT) {
        return;
    }
    if (s->out_pos < s->out->len) {
        s->out_pos += qcom_bam_produce(&s->bam, 2 * s->pair + 1,
                                       s->out->data + s->out_pos,
                                       s->out->len - s->out_pos, true);
    }
    if (s->out_pos == s->out->len) {
        g_byte_array_set_size(s->out, 0);
        s->out_pos = 0;
        s->state = STATE_IDLE;
        s->regs[REG_STATUS / 4] &= ~(STATUS_AUTH_BUSY | STATUS_ENCR_BUSY);
        s->regs[REG_STATUS / 4] |= STATUS_DONE;
        trace_qcom_crypto_done(s->regs[REG_STATUS / 4]);
    }
}

static void crypto_process(QcomCryptoState *s)
{
    uint32_t encr = s->regs[REG_ENCR_SEG_CFG / 4];
    uint32_t auth = s->regs[REG_AUTH_SEG_CFG / 4];
    uint32_t start = s->regs[REG_ENCR_SEG_START / 4] & 0xffff;
    uint32_t size = s->regs[REG_ENCR_SEG_SIZE / 4];
    bool ccm = ENCR_ALG(encr) == ALG_AES && ENCR_MODE(encr) == MODE_CCM;
    size_t mac_len = AUTH_SIZE(auth) + 1;
    GByteArray *data = s->in;

    /* The order only matters if there are both */
    if (AUTH_ALG(auth) != ALG_NONE &&
        (!(auth & AUTH_POS_AFTER) || ENCR_ALG(encr) == ALG_NONE)) {
        crypto_auth(s, auth, data->data, data->len);
    }
    if (ENCR_ALG(encr) != ALG_NONE) {
        uint32_t crypt_size = size;
        bool check = ccm && !(encr & ENCR_ENCODE) && (auth & AUTH_LAST) &&
                     size >= mac_len;
        uint8_t mac[AES_BLOCK_SIZE];

        if (check) {
            /* The MAC follows the data, and belongs to the other counter */
            crypt_size -= mac_len;
        }
        if (start > data->len || size > data->len - start) {
            crypto_error(s, "encryption segment too long", encr);
        } else if (!crypto_cipher(s, encr, data->data + start, crypt_size)) {
            crypto_error(s, "unsupported encryption", encr);
        }
        if (AUTH_ALG(auth) != ALG_NONE && (auth & AUTH_POS_AFTER)) {
            crypto_auth(s, auth, data->data, data->len);
        }
        if (ccm && (auth & AUTH_LAST)) {
            crypto_get_string(s, REG_AUTH_IV, mac, sizeof(mac));
            if (encr & ENCR_ENCODE) {
                g_byte_array_append(data, mac, mac_len);
            } else if (check && start + size <= data->len &&
                       memcmp(mac, data->data + start + crypt_size, mac_len)) {
                s->regs[REG_STATUS / 4] |= STATUS_MAC_FAILED;
            }
        }
    }
    if (ENCR_ALG(encr) != ALG_NONE || AUTH_ALG(auth) == ALG_NONE) {
        g_byte_array_append(s->out, data->data, data->len);
    }
    g_byte_array_set_size(s->in, 0);
    if (s->dump) {
        crypto_append_results(s);
    }
    s->state = STATE_OUTPUT;
    crypto_output(s);
}

static void crypto_go(QcomCryptoState *s, uint32_t value, uint32_t goproc)
{
    if (!(value & GO)) {
        return;
    }
    if (s->state != STATE_IDLE) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: operation in progress\n",
                      TYPE_QCOM_CRYPTO);
        return;
    }
    s->dump = value & GO_RESULTS_DUMP;
    s->goproc = goproc;
    s->pair = CONFIG_PIPE_PAIR(s->regs[REG_CONFIG / 4]);
    s->total = s->regs[REG_SEG_SIZE / 4];
    trace_qcom_crypto_go(s->pair, s->regs[REG_ENCR_SEG_CFG / 4],
                         s->regs[REG_AUTH_SEG_CFG / 4], s->total);
    s->regs[REG_STATUS / 4] = 0;
    s->regs[REG_STATUS2 / 4] = 0;
    if (ENCR_ALG(s->regs[REG_ENCR_SEG_CFG / 4])) {
        s->regs[REG_STATUS / 4] |= STATUS_ENCR_BUSY;
    }
    if (AUTH_ALG(s->regs[REG_AUTH_SEG_CFG / 4])) {
        s->regs[REG_STATUS / 4] |= STATUS_AUTH_BUSY;
    }
    s->state = STATE_INPUT;
    if (!s->total) {
        crypto_process(s);
    } else {
        qcom_bam_run(&s->bam);
    }
}

static size_t crypto_consume(void *opaque, unsigned pipe, const uint8_t *data,
                             size_t len)
{
    QcomCryptoState *s = opaque;

    if (s->state != STATE_INPUT || pipe != 2 * s->pair) {
        return 0;
    }
    len = MIN(len, s->total - s->in->len);
    g_byte_array_append(s->in, data, len);
    if (s->in->len == s->total) {
        crypto_process(s);
    }
    return len;
}

static void crypto_produce_ready(void *opaque, unsigned pipe)
{
    QcomCryptoState *s = opaque;

    if (pipe == 2 * s->pair + 1) {
        crypto_output(s);
    }
}

static uint32_t crypto_engines(void)
{
    return ENGINE_AES | ENGINE_SHA | ENGINE_SHA512 | ENGINE_AUTH_AES |
           (qcrypto_cipher_supports(QCRYPTO_CIPHER_ALGO_3DES,
                                    QCRYPTO_CIPHER_MODE_CBC) ?
            ENGINE_DES : 0) |
           QCOM_CRYPTO_PIPE_PAIRS << ENGINE_PAIRS_SHIFT;
}

static uint64_t crypto_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomCryptoState *s = opaque;
    uint32_t value = s->regs[offset / 4];
    uint64_t time;

    switch (offset) {
    case REG_VERSION:
        value = VERSION;
        break;
    case REG_ENCR_PIPE_SLOT:
        value = ENCR_PIPE_SLOT;
        break;
    case REG_ENCR_PIPE_SLOT_2:
        value = ENCR_PIPE_SLOT_2;
        break;
    case REG_AUTH_PIPE_SLOT:
        value = AUTH_PIPE_SLOT;
        break;
    case REG_QC_KEY_SLOT:
        value = QC_KEY_SLOT;
        break;
    case REG_OEM_KEY_SLOT:
        value = OEM_KEY_SLOT;
        break;
    case REG_ENGINES_AVAIL:
        value = crypto_engines();
        break;
    case REG_TIMER_LO:
    case REG_TIMER_HI:
        time = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), TIMER_HZ,
                        NANOSECONDS_PER_SECOND);
        value = offset == REG_TIMER_LO ? time : extract64(time, 32, 24);
        break;
    default:
        if (crypto_is_string(offset) &&
            (s->regs[REG_CONFIG / 4] & CONFIG_LITTLE_ENDIAN)) {
            value = bswap32(value);
        }
        break;
    }
    trace_qcom_crypto_read(offset, value);
    return value;
}

static void crypto_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    QcomCryptoState *s = opaque;

    if (crypto_is_string(offset)) {
        /* Don't trace keys of the guest */
        trace_qcom_crypto_write_string(offset);
        if (s->regs[REG_CONFIG / 4] & CONFIG_LITTLE_ENDIAN) {
            value = bswap32(value);
        }
        s->regs[offset / 4] = value;
        return;
    }
    trace_qcom_crypto_write(offset, value);
    switch (offset) {
    case REG_VERSION:
    case REG_ENGINES_AVAIL:
    case REG_TIMER_LO:
    case REG_TIMER_HI:
        break;
    case REG_GOPROC:
        crypto_go(s, value, offset);
        break;
    case REG_GOPROC_QC_KEY:
    case REG_GOPROC_OEM_KEY:
        crypto_go(s, value, offset);
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
}

/* Command descriptors have the lower 24 bits of the address */
static bool crypto_command_offset(QcomCryptoState *s, uint32_t addr,
                                  hwaddr *offset)
{
    *offset = extract32(addr - s->command_base, 0, 24);
    if (*offset >= QCOM_CRYPTO_REGS_SIZE || *offset % 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: command for address 0x%x\n",
                      TYPE_QCOM_CRYPTO, addr);
        return false;
    }
    return true;
}

static uint32_t crypto_command_read(void *opaque, uint32_t addr)
{
    hwaddr offset;

    return crypto_command_offset(opaque, addr, &offset) ?
           crypto_read(opaque, offset, 4) : 0;
}

static void crypto_command_write(void *opaque, uint32_t addr, uint32_t value)
{
    hwaddr offset;

    if (crypto_command_offset(opaque, addr, &offset)) {
        crypto_write(opaque, offset, value, 4);
    }
}

static const QcomBamPeripheral crypto_bam_ops = {
    .consume = crypto_consume,
    .produce_ready = crypto_produce_ready,
    .reg_read = crypto_command_read,
    .reg_write = crypto_command_write,
};

static const MemoryRegionOps crypto_ops = {
    .read = crypto_read,
    .write = crypto_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void crypto_reset(DeviceState *dev)
{
    QcomCryptoState *s = QCOM_CRYPTO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->state = STATE_IDLE;
    s->out_pos = 0;
    g_byte_array_set_size(s->in, 0);
    g_byte_array_set_size(s->out, 0);
}

static void crypto_realize(DeviceState *dev, Error **errp)
{
    QcomCryptoState *s = QCOM_CRYPTO(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    qdev_prop_set_uint32(DEVICE(&s->bam), "num-pipes",
                         2 * QCOM_CRYPTO_PIPE_PAIRS);
    qcom_bam_set_peripheral(&s->bam, &crypto_bam_ops, s);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->bam), errp)) {
        return;
    }
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->bam), 0));
    sysbus_pass_irq(sbd, SYS_BUS_DEVICE(&s->bam));
}

static void crypto_init(Object *obj)
{
    QcomCryptoState *s = QCOM_CRYPTO(obj);

    object_initialize_child(obj, "bam", &s->bam, TYPE_QCOM_BAM);
    for (int i = 0; i < QCOM_BAM_NUM_EES; i++) {
        g_autofree char *name = g_strdup_printf("dma%d", i);

        object_property_add_alias(obj, name, OBJECT(&s->bam), name);
    }
    memory_region_init_io(&s->iomem, obj, &crypto_ops, s, TYPE_QCOM_CRYPTO,
                          QCOM_CRYPTO_REGS_SIZE);
    s->in = g_byte_array_new();
    s->out = g_byte_array_new();
}

static void crypto_finalize(Object *obj)
{
    QcomCryptoState *s = QCOM_CRYPTO(obj);

    g_byte_array_unref(s->in);
    g_byte_array_unref(s->out);
}

static const VMStateDescription vmstate_crypto = {
    .name = TYPE_QCOM_CRYPTO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomCryptoState,
                             QCOM_CRYPTO_REGS_SIZE / 4),
        VMSTATE_UINT8(state, QcomCryptoState),
        VMSTATE_BOOL(dump, QcomCryptoState),
        VMSTATE_UINT32(goproc, QcomCryptoState),
        VMSTATE_UINT32(pair, QcomCryptoState),
        VMSTATE_UINT32(total, QcomCryptoState),
        VMSTATE_UINT32(out_pos, QcomCryptoState),
        VMSTATE_GBYTEARRAY(in, QcomCryptoState, 1),
        VMSTATE_GBYTEARRAY(out, QcomCryptoState, 1),
        VMSTATE_END_OF_LIST()
    },
};

static const Property crypto_properties[] = {
    /* Bus address of the engine, as command descriptors have it */
    DEFINE_PROP_UINT32("command-base", QcomCryptoState, command_base, 0),
    DEFINE_PROP_LINK("hwkm", QcomCryptoState, hwkm, TYPE_QCOM_HWKM,
                     QcomHwkmState *),
};

static void crypto_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm crypto engine";
    dc->realize = crypto_realize;
    dc->vmsd = &vmstate_crypto;
    device_class_set_legacy_reset(dc, crypto_reset);
    device_class_set_props(dc, crypto_properties);
}

static const TypeInfo crypto_types[] = {
    {
        .name = TYPE_QCOM_CRYPTO,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomCryptoState),
        .instance_init = crypto_init,
        .instance_finalize = crypto_finalize,
        .class_init = crypto_class_init,
    },
};
DEFINE_TYPES(crypto_types)
