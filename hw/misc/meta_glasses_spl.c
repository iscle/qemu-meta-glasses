/*
 * Boot loader of the companion microcontroller of Meta's glasses
 *
 * The second loader ("spl2") of the microcontroller starts its firmware, or
 * lets the SoC update it over SPI. This is a model of the latter interface.
 * The loader in the vendor partition of the glasses ("spl2.default.rt700.tub")
 * was the reference for it.
 *
 * Everything is in packets of 4096 bytes. The SoC sends a command:
 *
 *  0   CRC-32 of the rest, which the loader ignores
 *  4   unused
 *  8   flags, bit 0: wants a reply
 *  12  number of the command
 *  16  arguments
 *
 * and gets it back with the results in place of the arguments. The contents
 * of the memory are in packets of their own, without a header.
 *
 * Images are kept, so that the SoC can check them, but not executed, nor are
 * their signatures checked. The contents of files are dropped.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <zlib.h>
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/misc/meta_glasses_spl.h"
#include "migration/vmstate.h"
#include "trace.h"

#define BUFFER_BASE         0x20060000
#define BUFFER_SIZE         0x00720000
#define FLASH_BASE          0x08000000
#define FLASH_SIZE          (16 * MiB)
#define FLASH_SECTOR        4096

/* A part of the buffer for files */
#define CACHE_BASE          0x20128000
#define CACHE_SIZE          0x00349c00

#define PACKET_FLAGS        8
#define PACKET_COMMAND      12
#define PACKET_ARGS         16

#define FLAG_SUCCESS        BIT(1)

enum {
    COMMAND_READ = 1,
    COMMAND_WRITE = 2,
    COMMAND_CRC = 3,
    COMMAND_FLASH = 4,
    COMMAND_CALL = 6,
};

/* Functions, for COMMAND_CALL. They replace their arguments with results. */
enum {
    CALL_HELLO = 1,
    CALL_SET_SIGNATURE = 6,
    CALL_RANDOM = 10,
    CALL_PLATFORM = 11,
    CALL_WIPE_DATA = 13,
    CALL_FILE_WRITE = 14,
    CALL_FILE_OPEN = 15,
    CALL_FILE_CLOSE = 16,
    CALL_SYNC_PLATFORM = 17,
    CALL_CAN_SYNC_PLATFORM = 18,
    CALL_FILE_FROM_CACHE = 19,
    CALL_GET_CACHE = 20,
};
#define CALL_MAX_FILE_DATA  4000

/* Reported with the version, which has no meaning otherwise */
#define VERSION             "qemu"
#define PROTOCOL_VERSION    2

void meta_glasses_spl_realize(MetaGlassesSpl *s, Object *owner)
{
    memory_region_init_ram(&s->buffer, owner, "meta-glasses-mcu.buffer",
                           BUFFER_SIZE, &error_fatal);
    memory_region_init_ram(&s->flash, owner, "meta-glasses-mcu.flash",
                           FLASH_SIZE, &error_fatal);
}

void meta_glasses_spl_start(MetaGlassesSpl *s)
{
    s->pos = 0;
    s->phase = SPL_PHASE_COMMAND;
    s->file_open = false;
    memset(s->tx, 0, sizeof(s->tx));
}

static bool spl_in_buffer(uint32_t addr, uint32_t len)
{
    return addr >= BUFFER_BASE && addr - BUFFER_BASE <= BUFFER_SIZE &&
           len <= BUFFER_SIZE - (addr - BUFFER_BASE);
}

/* Find contents of the microcontroller's memory */
static const uint8_t *spl_memory(MetaGlassesSpl *s, uint32_t addr, uint32_t len)
{
    if (spl_in_buffer(addr, len)) {
        return memory_region_get_ram_ptr(&s->buffer) + (addr - BUFFER_BASE);
    }
    if (addr >= FLASH_BASE && addr - FLASH_BASE <= FLASH_SIZE &&
        len <= FLASH_SIZE - (addr - FLASH_BASE)) {
        return memory_region_get_ram_ptr(&s->flash) + (addr - FLASH_BASE);
    }
    return NULL;
}

static void spl_flash(MetaGlassesSpl *s, uint32_t addr, uint32_t offset,
                      uint32_t len)
{
    const uint8_t *data = spl_memory(s, addr, len);
    uint8_t *flash = memory_region_get_ram_ptr(&s->flash);
    uint32_t start = offset & -FLASH_SECTOR;
    uint64_t end = ROUND_UP((uint64_t)offset + len, FLASH_SECTOR);

    if (!data || end > FLASH_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "meta-glasses-mcu: can't write %u bytes "
                      "at 0x%08x to 0x%08x of the flash\n", len, addr, offset);
        return;
    }
    memset(flash + start, 0xff, end - start);
    memmove(flash + offset, data, len);
    memory_region_set_dirty(&s->flash, start, end - start);
}

static bool spl_call(MetaGlassesSpl *s, uint8_t *msg)
{
    uint32_t len, crc;
    const uint8_t *data;

    switch (ldl_le_p(msg)) {
    case CALL_HELLO:
        stl_le_p(msg + 4, BUFFER_BASE);
        stl_le_p(msg + 8, BUFFER_SIZE);
        memset(msg + 12, 0, 64);
        pstrcpy((char *)msg + 12, 64, VERSION);
        stl_le_p(msg + 76, PROTOCOL_VERSION);
        /* Secure boot: fused, unlocked, signatures match, enforced */
        memset(msg + 80, 0, 4);
        return true;
    case CALL_SET_SIGNATURE:
        /* Has a size */
        return ldl_le_p(msg + 8) != 0;
    case CALL_RANDOM:
        qemu_guest_getrandom_nofail(msg, 8);
        return true;
    case CALL_PLATFORM:
        memset(msg + 4, 0, 32);
        pstrcpy((char *)msg + 4, 32, s->platform);
        return true;
    case CALL_WIPE_DATA:
        return true;
    case CALL_FILE_OPEN:
        s->file_open = true;
        s->file_crc = 0;
        return true;
    case CALL_FILE_WRITE:
        len = ldl_le_p(msg + 4);
        if (!s->file_open || len > CALL_MAX_FILE_DATA) {
            return false;
        }
        s->file_crc = crc32(s->file_crc, msg + 8, len);
        return true;
    case CALL_FILE_CLOSE:
        if (!s->file_open) {
            return false;
        }
        s->file_open = false;
        return s->file_crc == ldl_le_p(msg + 4);
    case CALL_SYNC_PLATFORM:
        /* These microcontrollers have no identity in their fuses */
        return false;
    case CALL_CAN_SYNC_PLATFORM:
        msg[4] = false;
        return true;
    case CALL_FILE_FROM_CACHE:
        len = ldl_le_p(msg + 36);
        crc = ldl_le_p(msg + 40);
        data = len <= CACHE_SIZE ? spl_memory(s, CACHE_BASE, len) : NULL;
        return data && crc32(0, data, len) == crc;
    case CALL_GET_CACHE:
        stl_le_p(msg + 4, CACHE_BASE);
        stl_le_p(msg + 8, CACHE_SIZE);
        return true;
    default:
        qemu_log_mask(LOG_UNIMP, "meta-glasses-mcu: the loader has no function "
                      "%u\n", ldl_le_p(msg));
        return false;
    }
}

static void spl_command(MetaGlassesSpl *s)
{
    uint8_t *args = s->rx + PACKET_ARGS;
    uint32_t command = ldl_le_p(s->rx + PACKET_COMMAND);
    uint32_t arg = ldl_le_p(args), len = ldl_le_p(args + 4);
    uint32_t flags = ldl_le_p(s->rx + PACKET_FLAGS);
    const uint8_t *data;
    bool success = true;

    trace_meta_glasses_spl_command(command, arg, len, ldl_le_p(args + 8));
    s->phase = SPL_PHASE_REPLY;
    switch (command) {
    case COMMAND_READ:
    case COMMAND_WRITE:
        s->phase = SPL_PHASE_COMMAND;
        if (!spl_in_buffer(arg, len)) {
            qemu_log_mask(LOG_GUEST_ERROR, "meta-glasses-mcu: no access to %u "
                          "bytes at 0x%08x\n", len, arg);
        } else if (len) {
            s->phase = command == COMMAND_READ ? SPL_PHASE_TO_SOC :
                       SPL_PHASE_FROM_SOC;
            s->offset = arg - BUFFER_BASE;
            s->left = len;
        }
        return;
    case COMMAND_CRC:
        data = spl_memory(s, arg, len);
        if (!data) {
            qemu_log_mask(LOG_GUEST_ERROR, "meta-glasses-mcu: no CRC of %u "
                          "bytes at 0x%08x\n", len, arg);
        }
        stl_le_p(args, data ? crc32(0, data, len) : 0);
        break;
    case COMMAND_FLASH:
        spl_flash(s, arg, len, ldl_le_p(args + 8));
        break;
    case COMMAND_CALL:
        success = spl_call(s, args);
        flags = deposit32(flags, 1, 1, success);
        stl_le_p(s->rx + PACKET_FLAGS, flags);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "meta-glasses-mcu: the loader has no command "
                      "%u\n", command);
        s->phase = SPL_PHASE_COMMAND;
        return;
    }
    stl_le_p(s->rx, crc32(0, s->rx + 4, sizeof(s->rx) - 4));
}

/* Set up what goes to the SoC in the next packet */
static void spl_prepare(MetaGlassesSpl *s)
{
    uint32_t len;

    memset(s->tx, 0, sizeof(s->tx));
    if (s->phase == SPL_PHASE_REPLY) {
        memcpy(s->tx, s->rx, sizeof(s->tx));
    } else if (s->phase == SPL_PHASE_TO_SOC) {
        len = MIN(s->left, sizeof(s->tx));
        memcpy(s->tx, memory_region_get_ram_ptr(&s->buffer) + s->offset, len);
    }
}

static void spl_packet(MetaGlassesSpl *s)
{
    uint32_t len = MIN(s->left, sizeof(s->rx));

    switch (s->phase) {
    case SPL_PHASE_COMMAND:
        spl_command(s);
        break;
    case SPL_PHASE_REPLY:
        s->phase = SPL_PHASE_COMMAND;
        break;
    case SPL_PHASE_FROM_SOC:
        memcpy(memory_region_get_ram_ptr(&s->buffer) + s->offset, s->rx, len);
        memory_region_set_dirty(&s->buffer, s->offset, len);
        /* fall through */
    case SPL_PHASE_TO_SOC:
        s->offset += len;
        s->left -= len;
        if (!s->left) {
            s->phase = SPL_PHASE_COMMAND;
        }
        break;
    default:
        g_assert_not_reached();
    }
    spl_prepare(s);
}

uint8_t meta_glasses_spl_transfer(MetaGlassesSpl *s, uint8_t val, bool *done)
{
    uint8_t ret = s->tx[s->pos];

    s->rx[s->pos++] = val;
    *done = s->pos == sizeof(s->rx);
    if (*done) {
        s->pos = 0;
        spl_packet(s);
    }
    return ret;
}

static bool spl_post_load(void *opaque, int version_id, Error **errp)
{
    MetaGlassesSpl *s = opaque;

    if (s->pos >= sizeof(s->rx) || s->phase > SPL_PHASE_FROM_SOC ||
        s->offset > BUFFER_SIZE || s->left > BUFFER_SIZE - s->offset) {
        error_setg(errp, "invalid state of the microcontroller's loader");
        return false;
    }
    return true;
}

const VMStateDescription vmstate_meta_glasses_spl = {
    .name = "meta-glasses-spl",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load_errp = spl_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(rx, MetaGlassesSpl),
        VMSTATE_BUFFER(tx, MetaGlassesSpl),
        VMSTATE_UINT32(pos, MetaGlassesSpl),
        VMSTATE_UINT32(phase, MetaGlassesSpl),
        VMSTATE_UINT32(offset, MetaGlassesSpl),
        VMSTATE_UINT32(left, MetaGlassesSpl),
        VMSTATE_BOOL(file_open, MetaGlassesSpl),
        VMSTATE_UINT32(file_crc, MetaGlassesSpl),
        VMSTATE_END_OF_LIST()
    },
};
