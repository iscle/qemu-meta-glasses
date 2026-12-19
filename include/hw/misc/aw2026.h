/*
 * Awinic AW2026 LED driver with three channels
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_AW2026_H
#define HW_MISC_AW2026_H

#include "hw/i2c/i2c.h"
#include "hw/misc/led.h"
#include "qom/object.h"

#define TYPE_AW2026 "aw2026"
OBJECT_DECLARE_SIMPLE_TYPE(Aw2026State, AW2026)

#define AW2026_NUM_REGS 0x3f
#define AW2026_NUM_LEDS 3

struct Aw2026State {
    I2CSlave parent_obj;

    uint8_t regs[AW2026_NUM_REGS];
    uint8_t reg;
    bool selected;
    LEDState *led[AW2026_NUM_LEDS];
};

#endif
