/*
 * Awinic AW2026 LED driver with three channels
 *
 * The channels have a current each, a pulse width, and an automatic pattern.
 * The pattern has no effect here: the LED is on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/aw2026.h"
#include "hw/misc/led.h"
#include "migration/vmstate.h"

#define R_RESET         0x00
#define   CHIP_ID       0x31
#define   RESET_MAGIC   0x55
#define R_GCR           0x01
#define   GCR_ENABLE    BIT(0)
#define R_LED_ENABLE    0x07
#define R_CURRENT       0x10
#define R_PWM           0x1c

static void aw2026_update(Aw2026State *s)
{
    for (int i = 0; i < AW2026_NUM_LEDS; i++) {
        unsigned percent = 0;

        if ((s->regs[R_GCR] & GCR_ENABLE) &&
            extract32(s->regs[R_LED_ENABLE], i, 1)) {
            percent = s->regs[R_CURRENT + i] * s->regs[R_PWM + i] * 100 /
                      (255 * 255);
        }
        led_set_intensity(s->led[i], percent);
    }
}

static void aw2026_reset(Aw2026State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_RESET] = CHIP_ID;
    aw2026_update(s);
}

static int aw2026_event(I2CSlave *i2c, enum i2c_event event)
{
    Aw2026State *s = AW2026(i2c);

    if (event == I2C_START_SEND) {
        s->selected = false;
    }
    return 0;
}

static uint8_t aw2026_recv(I2CSlave *i2c)
{
    Aw2026State *s = AW2026(i2c);

    return s->reg < AW2026_NUM_REGS ? s->regs[s->reg++] : 0;
}

static int aw2026_send(I2CSlave *i2c, uint8_t data)
{
    Aw2026State *s = AW2026(i2c);

    if (!s->selected) {
        s->reg = data;
        s->selected = true;
        return 0;
    }
    if (s->reg == R_RESET) {
        if (data == RESET_MAGIC) {
            aw2026_reset(s);
        }
    } else if (s->reg < AW2026_NUM_REGS) {
        s->regs[s->reg] = data;
        aw2026_update(s);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "aw2026: no register 0x%x\n", s->reg);
    }
    s->reg++;
    return 0;
}

static void aw2026_reset_hold(Object *obj, ResetType type)
{
    Aw2026State *s = AW2026(obj);

    s->reg = 0;
    s->selected = false;
    aw2026_reset(s);
}

static void aw2026_realize(DeviceState *dev, Error **errp)
{
    Aw2026State *s = AW2026(dev);

    for (int i = 0; i < AW2026_NUM_LEDS; i++) {
        g_autofree char *name = g_strdup_printf("%s.%d", dev->id ?: "aw2026",
                                                i);

        s->led[i] = led_create_simple(OBJECT(dev), GPIO_POLARITY_ACTIVE_HIGH,
                                      LED_COLOR_WHITE, name);
    }
}

static const VMStateDescription vmstate_aw2026 = {
    .name = TYPE_AW2026,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Aw2026State),
        VMSTATE_UINT8_ARRAY(regs, Aw2026State, AW2026_NUM_REGS),
        VMSTATE_UINT8(reg, Aw2026State),
        VMSTATE_BOOL(selected, Aw2026State),
        VMSTATE_END_OF_LIST()
    },
};

static void aw2026_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *ic = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Awinic AW2026 LED driver";
    dc->realize = aw2026_realize;
    dc->vmsd = &vmstate_aw2026;
    ic->event = aw2026_event;
    ic->recv = aw2026_recv;
    ic->send = aw2026_send;
    rc->phases.hold = aw2026_reset_hold;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo aw2026_types[] = {
    {
        .name = TYPE_AW2026,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(Aw2026State),
        .class_init = aw2026_class_init,
    },
};
DEFINE_TYPES(aw2026_types)
