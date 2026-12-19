/*
 * Layout of tiled images of Qualcomm GPUs and display processors
 *
 * An image has blocks of 256 bytes, with its pixels in an order which mixes
 * the bits of the coordinates. 4x4 blocks are a macrotile of 4 KiB, and these
 * go in rows over the image. The addresses of blocks and macrotiles are
 * swizzled to use the channels and banks of the DRAM evenly, which depends on
 * settings ("highest bank bit" etc.) that all users of an image must share.
 *
 * With bandwidth compression (UBWC) the layout is the same: the blocks have
 * less data in the same place, and bytes elsewhere (flags) tell how much. All
 * devices of QEMU write uncompressed blocks, thus they need no flags to read
 * them.
 *
 * Based on the description in Mesa (src/freedreno/fdl/fd6_tiled_memcpy.cc).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_QCOM_TILE_H
#define HW_DISPLAY_QCOM_TILE_H

typedef struct QcomTileConfig {
    uint8_t highest_bank_bit;
    uint8_t swizzle_levels;     /* bit n is for level n + 1 */
    bool macrotile_8ch;
} QcomTileConfig;

typedef struct QcomTile {
    uint32_t pitch;
    uint32_t bank_mask;
    uint8_t bank_shift;
    uint8_t cpp_shift;
    uint8_t width_shift;        /* of a block, in pixels */
    uint8_t height_shift;
    uint8_t x_mask;
    uint8_t y_mask;
} QcomTile;

/* @cpp: bytes per pixel with all its samples; @r8g8: format has two bytes */
static inline void qcom_tile_init(QcomTile *t, const QcomTileConfig *config,
                                  unsigned cpp, bool r8g8, uint32_t pitch)
{
    unsigned stride, extra = r8g8 || cpp == 1;
    unsigned low = config->highest_bank_bit - 12 + extra;

    t->pitch = pitch;
    t->cpp_shift = ctz32(cpp);
    t->width_shift = cpp == 1 ? 5 : cpp == 2 ? (r8g8 ? 4 : 5) :
                     cpp == 4 ? 4 : cpp == 8 ? 3 : cpp <= 32 ? 2 : 1;
    t->height_shift = 8 - t->cpp_shift - t->width_shift;
    t->x_mask = cpp >= 16 ? 0 : config->macrotile_8ch ? 6 : 2;
    t->y_mask = cpp >= 16 || !config->macrotile_8ch ? 0 : 4;

    stride = pitch >> (t->width_shift + 2 + t->cpp_shift);
    t->bank_shift = config->highest_bank_bit - 1;
    t->bank_mask = 0;
    if (config->swizzle_levels & 2 && !(stride & ((1u << low) - 1))) {
        t->bank_mask |= 1;
    }
    if (config->swizzle_levels & 4 && !(stride & ((2u << low) - 1))) {
        t->bank_mask |= 2;
    }
    if (config->swizzle_levels & 1 && !(stride & ((4u << low) - 1))) {
        t->bank_mask |= 4;
    }
}

/* Offset of a pixel in bytes */
static inline uint64_t qcom_tile_offset(const QcomTile *t, unsigned x,
                                        unsigned y)
{
    unsigned bx = x >> t->width_shift, by = y >> t->height_shift;
    unsigned row = by >> 2;
    uint32_t block, pixel;

    x &= (1 << t->width_shift) - 1;
    y &= (1 << t->height_shift) - 1;
    pixel = (x & 1) | (y & 1) << 1 | (x & 2) << 1 | (y & 2) << 2 |
            (x & 0x1c) << 2 | (y & 4) << 5;
    block = ((bx & 1) * 7) ^ (bx & t->x_mask) ^ (bx >> 1 << 3) ^
            ((by & 1) * 6) ^ ((by >> 1 & 1) * 3) ^ (by & t->y_mask);
    return ((block << 8) ^ ((row & t->bank_mask) << t->bank_shift)) +
           (pixel << t->cpp_shift) +
           ((uint64_t)row * t->pitch << (t->height_shift + 2));
}

#endif
