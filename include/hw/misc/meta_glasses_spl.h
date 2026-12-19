/*
 * Boot loader of the companion microcontroller of Meta's glasses
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_META_GLASSES_SPL_H
#define HW_MISC_META_GLASSES_SPL_H

#include "system/memory.h"

#define META_GLASSES_SPL_PACKET       4096
#define META_GLASSES_SPL_FILE_NAME    32

/* What the next transfer of a packet is for */
typedef enum MetaGlassesSplPhase {
    SPL_PHASE_COMMAND,
    SPL_PHASE_REPLY,
    SPL_PHASE_TO_SOC,       /* contents of the memory */
    SPL_PHASE_FROM_SOC,
} MetaGlassesSplPhase;

typedef struct MetaGlassesSpl {
    /* Where the SoC puts images, and the flash memory */
    MemoryRegion buffer;
    MemoryRegion flash;
    /* What the SoC compares with the platform that an image is for */
    char *platform;

    uint8_t rx[META_GLASSES_SPL_PACKET];
    uint8_t tx[META_GLASSES_SPL_PACKET];
    uint32_t pos;
    uint32_t phase;
    uint32_t offset;        /* in the buffer, for the two last phases */
    uint32_t left;

    /* The file which the SoC writes */
    bool file_open;
    uint32_t file_crc;
} MetaGlassesSpl;

void meta_glasses_spl_realize(MetaGlassesSpl *s, Object *owner);

/* The loader starts to wait for commands */
void meta_glasses_spl_start(MetaGlassesSpl *s);

/*
 * Transfer a byte over SPI. Sets *@done at the end of a packet, when the
 * loader is busy for a while.
 */
uint8_t meta_glasses_spl_transfer(MetaGlassesSpl *s, uint8_t val, bool *done);

extern const VMStateDescription vmstate_meta_glasses_spl;

#endif
