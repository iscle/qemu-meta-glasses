/*
 * Boot ROM of the companion microcontroller of Meta's glasses: serial download
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_META_GLASSES_ROM_H
#define HW_MISC_META_GLASSES_ROM_H

#include "hw/core/irq.h"
#include "qemu/timer.h"
#include "system/memory.h"

#define META_GLASSES_ROM_HEADER       6
#define META_GLASSES_ROM_MAX_PAYLOAD  512
#define META_GLASSES_ROM_PACKET       (META_GLASSES_ROM_HEADER + \
                                       META_GLASSES_ROM_MAX_PAYLOAD)

typedef struct MetaGlassesRom {
    /* The flash memory, which the boot loader's model owns */
    MemoryRegion *flash;
    /* Memory for data which commands use, such as options of the flash */
    MemoryRegion ram;

    /* Low while the SoC can read a reply, which the ROM works out first */
    qemu_irq *irq;
    QEMUTimer *busy_timer;

    /* Packet from the SoC */
    uint8_t rx[META_GLASSES_ROM_PACKET];
    uint32_t rx_len;
    /* Bytes for the SoC */
    uint8_t tx[2 * META_GLASSES_ROM_PACKET + 2];
    uint32_t tx_pos, tx_len;

    /* The command with data which is in progress */
    uint8_t data_tag;
    uint32_t data_addr;
    uint32_t data_left;

    uint32_t irq_pin;

    /* Whether the flash holds the second loader, which the ROM starts */
    bool loader;
} MetaGlassesRom;

/* The ROM drives *@irq, the microcontroller's interrupt line to the SoC */
void meta_glasses_rom_init(MetaGlassesRom *s, qemu_irq *irq);
void meta_glasses_rom_realize(MetaGlassesRom *s, Object *owner,
                              MemoryRegion *flash);
void meta_glasses_rom_finalize(MetaGlassesRom *s);

/* The ROM waits for commands: after a reset in serial download mode */
void meta_glasses_rom_start(MetaGlassesRom *s);
/* The microcontroller is reset, so the ROM stops */
void meta_glasses_rom_stop(MetaGlassesRom *s);

/*
 * Transfer a byte over SPI. The ROM pulls the interrupt line low while the
 * SoC can read a reply.
 */
uint8_t meta_glasses_rom_transfer(MetaGlassesRom *s, uint8_t val);

extern const VMStateDescription vmstate_meta_glasses_rom;

#endif
