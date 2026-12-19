/*
 * Boot ROM of the companion microcontroller of Meta's glasses: serial download
 *
 * The i.MX RT700 starts its ROM after a reset. When the line "boot0" is high
 * then, or the flash holds nothing to start, the ROM waits for commands over
 * SPI instead. The SoC uses this to install the second loader of the
 * microcontroller, when that loader is gone: "tesserd" in Android falls back
 * to it, and so does the boot loader of the SoC, with "fastboot oem mcu".
 *
 * The protocol is NXP's for its ROMs and "blhost". Packets start with 0x5A
 * and a type:
 *
 *  0xA1        acknowledge, 2 bytes
 *  0xA2, 0xA3  not acknowledged, abort; 2 bytes
 *  0xA6        ping, 2 bytes; the ROM replies with 0xA7 and its version
 *  0xA4, 0xA5  command or response, data; with a length and a CRC-16 of the
 *              packet, then the payload
 *
 * Commands have a tag, flags, a reserved byte, the number of parameters, and
 * the parameters, which are 32-bit words. The ROM acknowledges each command
 * and data packet. The SoC acknowledges each response and data packet.
 *
 * The ROM lowers the interrupt line when the SoC can read. It takes some time
 * for each packet: the SoC's boot loader pads commands with zeros, which go
 * past before the ROM replies.
 *
 * The reference was tesserd's side of it. Not known, so assumed: the ROM's
 * versions; how long it takes for a packet; that SPI is a stream of bytes for
 * it, in which the SoC writes zeros to read; and the meaning of the options of
 * the flash, which are accepted without effect. Files in NXP's "secure binary"
 * format are accepted, but dropped: they are encrypted.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/misc/meta_glasses_rom.h"
#include "migration/vmstate.h"
#include "trace.h"

#define FLASH_BASE          0x08000000
#define FLASH_SECTOR        4096
/* Where the ROM looks for the second loader */
#define LOADER_ADDR         0x08004000
/* Assumed: the memory up to where the second loader keeps its buffer */
#define RAM_BASE            0x20000000
#define RAM_SIZE            0x00060000
/* Assumed: how long the ROM takes for a packet */
#define BUSY_NS             (100 * SCALE_US)

#define START               0x5a
#define TYPE_ACK            0xa1
#define TYPE_NAK            0xa2
#define TYPE_ABORT          0xa3
#define TYPE_COMMAND        0xa4
#define TYPE_DATA           0xa5
#define TYPE_PING           0xa6
#define TYPE_PING_RESPONSE  0xa7

enum {
    CMD_FLASH_ERASE_REGION = 0x02,
    CMD_READ_MEMORY = 0x03,
    CMD_WRITE_MEMORY = 0x04,
    CMD_GET_PROPERTY = 0x07,
    CMD_RECEIVE_SB_FILE = 0x08,
    CMD_SET_PROPERTY = 0x0c,
    CMD_CONFIGURE_MEMORY = 0x11,
};
#define FLAG_DATA           0x01

enum {
    RESPONSE_GENERIC = 0xa0,
    RESPONSE_READ_MEMORY = 0xa3,
    RESPONSE_GET_PROPERTY = 0xa7,
};

enum {
    PROPERTY_CURRENT_VERSION = 0x01,
    PROPERTY_MAX_PACKET_SIZE = 0x0b,
    PROPERTY_SECURITY_STATE = 0x11,
    PROPERTY_TARGET_VERSION = 0x18,
    PROPERTY_IRQ_PIN = 0x1c,
};
/* A part which isn't fused for secure boot. 0xC33CC33C would be one. */
#define SECURITY_OPEN       0x5aa55aa5
/* Assumed: "K" 3.0.0 and "T" 1.0.0 */
#define CURRENT_VERSION     0x4b030000
#define TARGET_VERSION      0x54010000

enum {
    STATUS_SUCCESS = 0,
    STATUS_INVALID_ARGUMENT = 4,
    STATUS_ALIGNMENT = 101,
    STATUS_UNKNOWN_COMMAND = 10000,
    STATUS_MEMORY_RANGE = 10200,
    STATUS_UNKNOWN_PROPERTY = 10300,
    STATUS_READ_ONLY_PROPERTY = 10301,
};

/* The ROM's protocol: 1.2.0 */
static const uint8_t ping_version[] = { 0, 2, 1, 'P' };

static void rom_update_irq(MetaGlassesRom *s)
{
    qemu_set_irq(*s->irq,
                 timer_pending(s->busy_timer) || s->tx_pos == s->tx_len);
}

static void rom_ready(void *opaque)
{
    rom_update_irq(opaque);
}

void meta_glasses_rom_init(MetaGlassesRom *s, qemu_irq *irq)
{
    s->irq = irq;
    s->busy_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rom_ready, s);
}

void meta_glasses_rom_realize(MetaGlassesRom *s, Object *owner,
                              MemoryRegion *flash)
{
    s->flash = flash;
    memory_region_init_ram(&s->ram, owner, "meta-glasses-mcu.rom-ram",
                           RAM_SIZE, &error_fatal);
}

void meta_glasses_rom_finalize(MetaGlassesRom *s)
{
    timer_free(s->busy_timer);
}

void meta_glasses_rom_stop(MetaGlassesRom *s)
{
    timer_del(s->busy_timer);
}

void meta_glasses_rom_start(MetaGlassesRom *s)
{
    timer_del(s->busy_timer);
    s->rx_len = 0;
    s->tx_pos = 0;
    s->tx_len = 0;
    s->data_tag = 0;
    s->data_left = 0;
    s->irq_pin = 0;
    rom_update_irq(s);
}

static uint16_t crc16(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

/* What the CRC of a packet covers: the header without it, and the payload */
static uint16_t packet_crc(const uint8_t *packet, size_t payload)
{
    return crc16(crc16(0, packet, 4), packet + META_GLASSES_ROM_HEADER,
                 payload);
}

/*
 * Memory
 */

/* Where data of the microcontroller's memory are, or NULL */
static uint8_t *rom_memory(MetaGlassesRom *s, uint32_t addr, uint32_t len,
                           bool *flash)
{
    uint64_t flash_size = memory_region_size(s->flash);

    *flash = addr >= FLASH_BASE && addr - FLASH_BASE < flash_size &&
             len <= flash_size - (addr - FLASH_BASE);
    if (*flash) {
        return (uint8_t *)memory_region_get_ram_ptr(s->flash) +
               (addr - FLASH_BASE);
    }
    if (addr >= RAM_BASE && addr - RAM_BASE < RAM_SIZE &&
        len <= RAM_SIZE - (addr - RAM_BASE)) {
        return (uint8_t *)memory_region_get_ram_ptr(&s->ram) +
               (addr - RAM_BASE);
    }
    return NULL;
}

static uint32_t rom_erase(MetaGlassesRom *s, uint32_t addr, uint32_t len)
{
    uint8_t *data;
    bool flash;

    if (addr % FLASH_SECTOR || len % FLASH_SECTOR) {
        return STATUS_ALIGNMENT;
    }
    data = rom_memory(s, addr, len, &flash);
    if (!data || !flash) {
        return STATUS_MEMORY_RANGE;
    }
    memset(data, 0xff, len);
    memory_region_set_dirty(s->flash, addr - FLASH_BASE, len);
    if (addr <= LOADER_ADDR && LOADER_ADDR - addr < len) {
        s->loader = false;
    }
    return STATUS_SUCCESS;
}

static void rom_write(MetaGlassesRom *s, const uint8_t *buf, uint32_t len)
{
    bool flash;
    uint8_t *data = rom_memory(s, s->data_addr, len, &flash);

    if (!data) {
        return;     /* checked with the command */
    }
    if (!flash) {
        memcpy(data, buf, len);
        return;
    }
    /* Programming NOR flash only clears bits */
    for (uint32_t i = 0; i < len; i++) {
        data[i] &= buf[i];
    }
    memory_region_set_dirty(s->flash, s->data_addr - FLASH_BASE, len);
    if (s->data_addr <= LOADER_ADDR && LOADER_ADDR - s->data_addr < len) {
        s->loader = true;
    }
}

/*
 * Output
 */

static void tx_bytes(MetaGlassesRom *s, const uint8_t *data, size_t len)
{
    if (s->tx_pos == s->tx_len) {
        s->tx_pos = s->tx_len = 0;
    }
    if (len > sizeof(s->tx) - s->tx_len) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "meta-glasses-mcu: the SoC doesn't read the ROM's "
                      "replies\n");
        return;
    }
    memcpy(s->tx + s->tx_len, data, len);
    s->tx_len += len;
}

static void send_simple(MetaGlassesRom *s, uint8_t type)
{
    const uint8_t packet[] = { START, type };

    tx_bytes(s, packet, sizeof(packet));
}

static void send_packet(MetaGlassesRom *s, uint8_t type, const uint8_t *payload,
                        size_t len)
{
    uint8_t packet[META_GLASSES_ROM_PACKET] = { START, type };

    stw_le_p(packet + 2, len);
    memcpy(packet + META_GLASSES_ROM_HEADER, payload, len);
    stw_le_p(packet + 4, packet_crc(packet, len));
    tx_bytes(s, packet, META_GLASSES_ROM_HEADER + len);
}

static void send_response(MetaGlassesRom *s, uint8_t tag, const uint32_t *param,
                          unsigned count)
{
    uint8_t payload[4 + 4 * 8] = { tag, 0, 0, count };

    for (unsigned i = 0; i < count; i++) {
        stl_le_p(payload + 4 + 4 * i, param[i]);
    }
    trace_meta_glasses_rom_response(tag, param[0]);
    send_packet(s, TYPE_COMMAND, payload, 4 + 4 * count);
}

static void send_generic(MetaGlassesRom *s, uint32_t status, uint8_t command)
{
    const uint32_t param[] = { status, command };

    send_response(s, RESPONSE_GENERIC, param, ARRAY_SIZE(param));
}

/* Data for the SoC: the next packet of it */
static void send_read_data(MetaGlassesRom *s)
{
    uint32_t len = MIN(s->data_left, META_GLASSES_ROM_MAX_PAYLOAD);
    bool flash;
    const uint8_t *data = rom_memory(s, s->data_addr, len, &flash);

    send_packet(s, TYPE_DATA, data, len);
    s->data_addr += len;
    s->data_left -= len;
    if (!s->data_left) {
        s->data_tag = 0;
        send_generic(s, STATUS_SUCCESS, CMD_READ_MEMORY);
    }
}

/*
 * Input
 */

static uint32_t get_property(MetaGlassesRom *s, uint32_t tag, uint32_t *value)
{
    switch (tag) {
    case PROPERTY_CURRENT_VERSION:
        *value = CURRENT_VERSION;
        break;
    case PROPERTY_MAX_PACKET_SIZE:
        *value = META_GLASSES_ROM_MAX_PAYLOAD;
        break;
    case PROPERTY_SECURITY_STATE:
        *value = SECURITY_OPEN;
        break;
    case PROPERTY_TARGET_VERSION:
        *value = TARGET_VERSION;
        break;
    case PROPERTY_IRQ_PIN:
        *value = s->irq_pin;
        break;
    default:
        return STATUS_UNKNOWN_PROPERTY;
    }
    return STATUS_SUCCESS;
}

static void rom_command(MetaGlassesRom *s, const uint8_t *payload, size_t len)
{
    uint8_t tag = payload[0];
    uint32_t param[7] = {};
    uint32_t status = STATUS_SUCCESS;
    uint32_t result[2] = {};
    uint8_t *data;
    bool flash;

    if (len < 4 || payload[3] > ARRAY_SIZE(param) ||
        len < 4 + 4 * payload[3]) {
        send_generic(s, STATUS_INVALID_ARGUMENT, tag);
        return;
    }
    for (unsigned i = 0; i < payload[3]; i++) {
        param[i] = ldl_le_p(payload + 4 + 4 * i);
    }
    trace_meta_glasses_rom_command(tag, param[0], param[1], param[2]);
    /* Another command ends one with data which was left */
    s->data_tag = 0;
    s->data_left = 0;

    switch (tag) {
    case CMD_GET_PROPERTY:
        result[0] = get_property(s, param[0], &result[1]);
        send_response(s, RESPONSE_GET_PROPERTY, result,
                      result[0] ? 1 : 2);
        return;
    case CMD_SET_PROPERTY:
        if (param[0] == PROPERTY_IRQ_PIN) {
            s->irq_pin = param[1];
        } else {
            status = get_property(s, param[0], &result[0]) ?:
                     STATUS_READ_ONLY_PROPERTY;
        }
        break;
    case CMD_CONFIGURE_MEMORY:
        /* The options for the flash are in memory: they have to be there */
        if (!rom_memory(s, param[1], 4, &flash) || flash) {
            status = STATUS_MEMORY_RANGE;
        }
        break;
    case CMD_FLASH_ERASE_REGION:
        status = rom_erase(s, param[0], param[1]);
        break;
    case CMD_READ_MEMORY:
    case CMD_WRITE_MEMORY:
        data = rom_memory(s, param[0], param[1], &flash);
        if (!data || !param[1]) {
            status = data ? STATUS_INVALID_ARGUMENT : STATUS_MEMORY_RANGE;
            break;
        }
        s->data_tag = tag;
        s->data_addr = param[0];
        s->data_left = param[1];
        if (tag == CMD_READ_MEMORY) {
            result[1] = param[1];
            send_response(s, RESPONSE_READ_MEMORY, result, 2);
            /* The data follow as the SoC reads them */
            return;
        }
        break;
    case CMD_RECEIVE_SB_FILE:
        qemu_log_mask(LOG_UNIMP, "meta-glasses-mcu: the ROM drops a file in "
                      "the secure binary format, of %u bytes\n", param[0]);
        s->data_tag = tag;
        s->data_left = param[0];
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "meta-glasses-mcu: ROM command 0x%02x\n", tag);
        status = STATUS_UNKNOWN_COMMAND;
        break;
    }
    send_generic(s, status, tag);
    if (s->data_tag && !s->data_left) {
        s->data_tag = 0;
        send_generic(s, STATUS_SUCCESS, tag);
    }
}

static void rom_data(MetaGlassesRom *s, const uint8_t *payload, size_t len)
{
    uint32_t n = MIN(len, s->data_left);

    if (s->data_tag != CMD_WRITE_MEMORY && s->data_tag != CMD_RECEIVE_SB_FILE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "meta-glasses-mcu: data for the ROM without a command\n");
        return;
    }
    if (s->data_tag == CMD_WRITE_MEMORY) {
        rom_write(s, payload, n);
    }
    s->data_addr += n;
    s->data_left -= n;
    if (!s->data_left) {
        uint8_t tag = s->data_tag;

        s->data_tag = 0;
        send_generic(s, STATUS_SUCCESS, tag);
    }
}

/* The length of the packet, as far as that is known already */
static uint32_t rx_size(MetaGlassesRom *s)
{
    switch (s->rx[1]) {
    case TYPE_COMMAND:
    case TYPE_DATA:
        return s->rx_len < META_GLASSES_ROM_HEADER ? META_GLASSES_ROM_HEADER :
               META_GLASSES_ROM_HEADER + lduw_le_p(s->rx + 2);
    }
    return 2;
}

static void rom_packet(MetaGlassesRom *s)
{
    size_t len = s->rx_len - META_GLASSES_ROM_HEADER;

    switch (s->rx[1]) {
    case TYPE_ACK:
        break;
    case TYPE_NAK:
    case TYPE_ABORT:
        s->data_tag = 0;
        s->data_left = 0;
        break;
    case TYPE_PING: {
        uint8_t reply[10] = { START, TYPE_PING_RESPONSE };

        memcpy(reply + 2, ping_version, sizeof(ping_version));
        stw_le_p(reply + 8, crc16(0, reply, 8));
        tx_bytes(s, reply, sizeof(reply));
        break;
    }
    case TYPE_COMMAND:
    case TYPE_DATA:
        if (lduw_le_p(s->rx + 4) != packet_crc(s->rx, len)) {
            send_simple(s, TYPE_NAK);
            break;
        }
        send_simple(s, TYPE_ACK);
        if (s->rx[1] == TYPE_COMMAND) {
            rom_command(s, s->rx + META_GLASSES_ROM_HEADER, len);
        } else {
            rom_data(s, s->rx + META_GLASSES_ROM_HEADER, len);
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "meta-glasses-mcu: packet of type 0x%02x for the ROM\n",
                      s->rx[1]);
        break;
    }
}

uint8_t meta_glasses_rom_transfer(MetaGlassesRom *s, uint8_t val)
{
    uint8_t ret = 0;

    if (s->rx_len == 0 && val != START) {
        /* The SoC reads, or writes filler */
        if (timer_pending(s->busy_timer)) {
            /* Nothing yet */
        } else if (s->tx_pos < s->tx_len) {
            ret = s->tx[s->tx_pos++];
        }
        if (s->tx_pos == s->tx_len && s->data_tag == CMD_READ_MEMORY &&
            s->data_left) {
            send_read_data(s);
        }
    } else {
        s->rx[s->rx_len++] = val;
        if (s->rx_len >= 2 && s->rx_len == rx_size(s)) {
            rom_packet(s);
            s->rx_len = 0;
        } else if (s->rx_len >= 2 && rx_size(s) > sizeof(s->rx)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "meta-glasses-mcu: packet too long for the ROM\n");
            send_simple(s, TYPE_NAK);
            s->rx_len = 0;
        }
        if (s->rx_len == 0) {
            timer_mod(s->busy_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BUSY_NS);
        }
    }
    rom_update_irq(s);
    trace_meta_glasses_rom_byte(val, ret);
    return ret;
}

static bool rom_post_load(void *opaque, int version_id, Error **errp)
{
    MetaGlassesRom *s = opaque;

    if (s->rx_len >= sizeof(s->rx) || s->tx_len > sizeof(s->tx) ||
        s->tx_pos > s->tx_len) {
        error_setg(errp, "invalid state of the microcontroller's ROM");
        return false;
    }
    return true;
}

const VMStateDescription vmstate_meta_glasses_rom = {
    .name = "meta-glasses-rom",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load_errp = rom_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(rx, MetaGlassesRom),
        VMSTATE_UINT32(rx_len, MetaGlassesRom),
        VMSTATE_BUFFER(tx, MetaGlassesRom),
        VMSTATE_UINT32(tx_pos, MetaGlassesRom),
        VMSTATE_UINT32(tx_len, MetaGlassesRom),
        VMSTATE_UINT8(data_tag, MetaGlassesRom),
        VMSTATE_UINT32(data_addr, MetaGlassesRom),
        VMSTATE_UINT32(data_left, MetaGlassesRom),
        VMSTATE_UINT32(irq_pin, MetaGlassesRom),
        VMSTATE_BOOL(loader, MetaGlassesRom),
        VMSTATE_TIMER_PTR(busy_timer, MetaGlassesRom),
        VMSTATE_END_OF_LIST()
    },
};
