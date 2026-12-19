/*
 * I2C chips which software sees as a file of registers
 *
 * The first one or two bytes of a write select a register, big endian. The
 * register number increases with each byte after that. The registers store
 * what was written, and most have no effect in QEMU. The chips differ in the
 * size of the file, in the reset values, and in the read-only registers.
 *
 * The values come from the drivers of the chips. There are no public data
 * sheets for most of them, so registers which the drivers do not use read as
 * zero after a reset.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_I2C_REGFILE "i2c-regfile"
OBJECT_DECLARE_TYPE(I2CRegfileState, I2CRegfileClass, I2C_REGFILE)

typedef struct I2CRegfileReset {
    uint16_t reg;
    uint8_t value;
    bool read_only;
} I2CRegfileReset;

typedef struct I2CRegfileInfo {
    const char *name;
    const char *desc;
    /* The number of bytes in a register number: 1 or 2 */
    unsigned addr_len;
    uint32_t size;
    const I2CRegfileReset *reset;
    unsigned num_reset;
} I2CRegfileInfo;

struct I2CRegfileClass {
    I2CSlaveClass parent_class;

    const I2CRegfileInfo *info;
};

struct I2CRegfileState {
    I2CSlave parent_obj;

    uint8_t *regs;
    uint32_t size;
    uint32_t reg;
    /* How many bytes of the register number are missing */
    uint8_t addr_left;
};

static bool i2c_regfile_read_only(const I2CRegfileInfo *info, uint32_t reg)
{
    for (unsigned i = 0; i < info->num_reset; i++) {
        if (info->reset[i].reg == reg) {
            return info->reset[i].read_only;
        }
    }
    return false;
}

static int i2c_regfile_event(I2CSlave *i2c, enum i2c_event event)
{
    I2CRegfileState *s = I2C_REGFILE(i2c);

    if (event == I2C_START_SEND) {
        s->addr_left = I2C_REGFILE_GET_CLASS(s)->info->addr_len;
        s->reg = 0;
    }
    return 0;
}

static uint8_t i2c_regfile_recv(I2CSlave *i2c)
{
    I2CRegfileState *s = I2C_REGFILE(i2c);

    return s->reg < s->size ? s->regs[s->reg++] : 0;
}

static int i2c_regfile_send(I2CSlave *i2c, uint8_t data)
{
    I2CRegfileState *s = I2C_REGFILE(i2c);
    const I2CRegfileInfo *info = I2C_REGFILE_GET_CLASS(s)->info;

    if (s->addr_left) {
        s->reg = s->reg << 8 | data;
        s->addr_left--;
        return 0;
    }
    if (s->reg >= s->size) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: no register 0x%x\n", info->name,
                      s->reg);
        return 0;
    }
    if (!i2c_regfile_read_only(info, s->reg)) {
        s->regs[s->reg] = data;
    }
    s->reg++;
    return 0;
}

static void i2c_regfile_reset_hold(Object *obj, ResetType type)
{
    I2CRegfileState *s = I2C_REGFILE(obj);
    const I2CRegfileInfo *info = I2C_REGFILE_GET_CLASS(s)->info;

    memset(s->regs, 0, s->size);
    for (unsigned i = 0; i < info->num_reset; i++) {
        s->regs[info->reset[i].reg] = info->reset[i].value;
    }
    s->reg = 0;
    s->addr_left = 0;
}

static void i2c_regfile_init(Object *obj)
{
    I2CRegfileState *s = I2C_REGFILE(obj);

    s->size = I2C_REGFILE_GET_CLASS(s)->info->size;
    s->regs = g_malloc0(s->size);
}

static void i2c_regfile_finalize(Object *obj)
{
    g_free(I2C_REGFILE(obj)->regs);
}

static const VMStateDescription vmstate_i2c_regfile = {
    .name = TYPE_I2C_REGFILE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, I2CRegfileState),
        VMSTATE_VBUFFER_UINT32(regs, I2CRegfileState, 1, NULL, size),
        VMSTATE_UINT32(reg, I2CRegfileState),
        VMSTATE_UINT8(addr_left, I2CRegfileState),
        VMSTATE_END_OF_LIST()
    },
};

static void i2c_regfile_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *ic = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_i2c_regfile;
    ic->event = i2c_regfile_event;
    ic->recv = i2c_regfile_recv;
    ic->send = i2c_regfile_send;
    rc->phases.hold = i2c_regfile_reset_hold;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static void i2c_regfile_chip_class_init(ObjectClass *klass, const void *data)
{
    const I2CRegfileInfo *info = data;

    DEVICE_CLASS(klass)->desc = info->desc;
    I2C_REGFILE_CLASS(klass)->info = info;
}

static const I2CRegfileReset ktb8399_reset[] = {
    { 0x03, 0xa0, true },       /* the vendor, in the upper half */
};

/* The voltages are 3.3 V and 3.45 V, assumed from the Linux driver's range */
static const I2CRegfileReset rt6160_reset[] = {
    { 0x02, 0x01, true },       /* the output is good */
    { 0x03, 0xa0, true },       /* the vendor, in the upper half */
    { 0x04, 0x33 },
    { 0x05, 0x39 },
};

static const I2CRegfileReset op03010_reset[] = {
    { 0x0000, 0x03, true },     /* the chip's ID */
    { 0x0001, 0xa2, true },
    { 0x0002, 0x0a, true },
    /*
     * The temperature is ready at once, and this is 25 degrees Celsius:
     * 37106 / 146.6 - 228.1.
     */
    { 0x8200, 0xf2, true },
    { 0x8201, 0x90, true },
};

static const I2CRegfileInfo i2c_regfile_chips[] = {
    {
        .name = "da9172",
        .desc = "Renesas DA9172 display power supply",
        .addr_len = 2,
        .size = 0x2000,
    }, {
        .name = "ktb8399",
        .desc = "Kinetic KTB8399 buck converter",
        .addr_len = 1,
        .size = 6,
        .reset = ktb8399_reset,
        .num_reset = ARRAY_SIZE(ktb8399_reset),
    }, {
        .name = "max77813",
        .desc = "Maxim MAX77813 buck-boost converter",
        .addr_len = 1,
        .size = 5,
    }, {
        .name = "op03010",
        .desc = "OmniVision OP03010 LCOS panel",
        .addr_len = 2,
        .size = 0x10000,
        .reset = op03010_reset,
        .num_reset = ARRAY_SIZE(op03010_reset),
    }, {
        /* The driver prints the version in register 0x13. It is unknown. */
        .name = "ptn3222",
        .desc = "NXP PTN3222 eUSB2 repeater",
        .addr_len = 1,
        .size = 0x100,
    }, {
        .name = "raa491901",
        .desc = "Renesas RAA491901 LED driver",
        .addr_len = 1,
        .size = 0x100,
    }, {
        .name = "rt6160",
        .desc = "Richtek RT6160 buck-boost converter",
        .addr_len = 1,
        .size = 6,
        .reset = rt6160_reset,
        .num_reset = ARRAY_SIZE(rt6160_reset),
    },
};

static void i2c_regfile_register_types(void)
{
    static const TypeInfo base = {
        .name = TYPE_I2C_REGFILE,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(I2CRegfileState),
        .instance_init = i2c_regfile_init,
        .instance_finalize = i2c_regfile_finalize,
        .class_size = sizeof(I2CRegfileClass),
        .class_init = i2c_regfile_class_init,
        .abstract = true,
    };

    type_register_static(&base);
    for (unsigned i = 0; i < ARRAY_SIZE(i2c_regfile_chips); i++) {
        const TypeInfo info = {
            .name = i2c_regfile_chips[i].name,
            .parent = TYPE_I2C_REGFILE,
            .class_init = i2c_regfile_chip_class_init,
            .class_data = &i2c_regfile_chips[i],
        };

        type_register_static(&info);
    }
}

type_init(i2c_regfile_register_types)
