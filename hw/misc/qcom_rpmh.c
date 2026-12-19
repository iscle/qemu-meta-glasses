/*
 * Qualcomm RPMh shared resources
 *
 * The resources take requests from the RSCs of the subsystems, combine the
 * votes for a resource, and change its state. There are three kinds of them:
 * the voltage corners of the power rails (ARC), the regulators and clock
 * buffers of the PMICs (VRM), and the bandwidth of the buses (BCM).
 *
 * The registers are set up by the firmware of the always-on processor (AOP)
 * and there is no documentation. What is here was found out from that
 * firmware.
 *
 * Not implemented: every request completes at once, without any effect on the
 * regulators or clocks.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/qcom_rpmh.h"
#include "hw/misc/qcom_rpmh_rsc.h"
#include "migration/vmstate.h"
#include "trace.h"

/*
 * Voltage regulator manager
 */

/*
 * The firmware checks for versions before 2.0, and for 3.0 and later. This
 * is the version which belongs to the register layout of the RSCs.
 */
#define VRM_ID                  0xd000
#define   VRM_ID_2_7            0x00020700

static uint64_t vrm_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomRpmhState *s = opaque;
    uint32_t value = offset == VRM_ID ? VRM_ID_2_7 : s->vrm[offset / 4];

    trace_qcom_vrm_read(offset, value);
    return value;
}

static void vrm_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomRpmhState *s = opaque;

    trace_qcom_vrm_write(offset, value);
    s->vrm[offset / 4] = value;
}

static const MemoryRegionOps vrm_ops = {
    .read = vrm_read,
    .write = vrm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Bus clock manager
 *
 * A sequencer switches the clocks of the DRAM and of the shared cache. It
 * runs a program which the firmware loads. The meaning of the instructions
 * was derived from that program:
 *
 *   0x0nnn             wait nnn cycles
 *   0x1000             return, and stop at the outermost level
 *   0x18ll             jump to label ll
 *   0x1cnn             command nn
 *   001f cccc ccll llll  jump (f = 0) or call (f = 1) if condition c is true
 *   0x40nn, 0x50nn     clear, set output nn
 *   0x60nn, 0x70nn     wait until input nn is low, high; 0x0800 is an option
 *   0x80nn             load nn for command 6
 *
 * Each output that is followed by a wait starts a step in another unit, like
 * the memory controller, and the input tells that it is done. The steps take
 * no time here. The conditions are those of an idle system, i.e. false.
 */
#define BCM_SEQ_START           0x102c
#define   SEQ_START_PC          MAKE_64BIT_MASK(0, 10)
#define   SEQ_START_GO          BIT(10)
#define BCM_SEQ_PC              0x1034
#define BCM_SEQ_LABEL           0x1108
#define BCM_SEQ_MEM             0x1218
#define   SEQ_MEM_SIZE          0x400
#define BCM_EVENT               0x1700
#define BCM_IRQ_STATUS          0x180c
#define   IRQ_STATUS_SWITCH     BIT(25)
#define   IRQ_STATUS_EVENT      BIT(26)
#define BCM_IRQ_ENABLE          0x1810
#define BCM_IRQ_CLEAR           0x1814

/* Outputs which are pulsed at the end of a switch */
#define SEQ_OUT_DONE0           0x26
#define SEQ_OUT_DONE1           0x27
#define SEQ_CMD_EVENT           0x06

#define SEQ_STACK_SIZE          4
#define SEQ_MAX_STEPS           10000

/* Status bits for each interrupt; bit n of BCM_IRQ_ENABLE is for number n */
static const uint32_t bcm_irq_mask[BCM_NUM_IRQS] = {
    [0] = IRQ_STATUS_SWITCH,
    [1] = 0x01f00000,
    [3] = IRQ_STATUS_EVENT,
    [4] = BIT(27),
    [5] = BIT(29),
    [6] = BIT(28),
};

static void bcm_update_irq(QcomRpmhState *s)
{
    uint32_t status = s->bcm[BCM_IRQ_STATUS / 4];
    uint32_t enable = s->bcm[BCM_IRQ_ENABLE / 4];

    for (int i = 0; i < BCM_NUM_IRQS; i++) {
        qemu_set_irq(s->bcm_irq[i],
                     (enable & BIT(i)) && (status & bcm_irq_mask[i]));
    }
}

static void bcm_seq_command(QcomRpmhState *s, unsigned cmd)
{
    /* The others have no effect that the firmware could see */
    if (cmd == SEQ_CMD_EVENT) {
        s->bcm[BCM_EVENT / 4] = s->seq_imm;
        s->bcm[BCM_IRQ_STATUS / 4] |= IRQ_STATUS_EVENT;
    }
}

static void bcm_seq_set_output(QcomRpmhState *s, unsigned n, bool level)
{
    bool rise = level && !extract64(s->seq_out, n, 1);

    s->seq_out = deposit64(s->seq_out, n, 1, level);
    if (rise && (n == SEQ_OUT_DONE0 || n == SEQ_OUT_DONE1)) {
        s->bcm[BCM_IRQ_STATUS / 4] |= IRQ_STATUS_SWITCH;
    }
}

static unsigned bcm_seq_label(QcomRpmhState *s, unsigned n)
{
    return s->bcm[BCM_SEQ_LABEL / 4 + n] & SEQ_START_PC;
}

static void bcm_seq_run(QcomRpmhState *s, unsigned pc)
{
    unsigned stack[SEQ_STACK_SIZE];
    unsigned sp = 0;

    for (int step = 0; step < SEQ_MAX_STEPS; step++) {
        uint16_t insn;
        unsigned arg;

        pc &= SEQ_MEM_SIZE - 2;
        insn = extract32(s->bcm[(BCM_SEQ_MEM + pc) / 4], (pc & 2) * 8, 16);
        arg = insn & 0x3f;
        trace_qcom_bcm_seq(pc, insn);
        pc += 2;

        switch (insn >> 12) {
        case 0x0:
            break;
        case 0x1:
            switch (insn >> 8) {
            case 0x10:
                if (!sp) {
                    s->bcm[BCM_SEQ_PC / 4] = pc - 2;
                    bcm_update_irq(s);
                    return;
                }
                pc = stack[--sp];
                break;
            case 0x18:
                pc = bcm_seq_label(s, arg);
                break;
            case 0x1c:
                bcm_seq_command(s, insn & 0xff);
                break;
            default:
                goto bad;
            }
            break;
        case 0x2:
        case 0x3:
            /* All conditions are false */
            break;
        case 0x4:
        case 0x5:
            bcm_seq_set_output(s, arg, insn & 0x1000);
            break;
        case 0x6:
        case 0x7:
            break;
        case 0x8:
            s->seq_imm = insn;
            break;
        default:
            goto bad;
        }
        continue;
    bad:
        qemu_log_mask(LOG_UNIMP, "%s: unknown instruction 0x%04x at 0x%x\n",
                      TYPE_QCOM_RPMH, insn, pc - 2);
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: sequence does not end\n",
                  TYPE_QCOM_RPMH);
}

static uint64_t bcm_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomRpmhState *s = opaque;
    uint32_t value = s->bcm[offset / 4];

    trace_qcom_bcm_read(offset, value);
    return value;
}

static void bcm_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomRpmhState *s = opaque;
    uint32_t old = s->bcm[offset / 4];

    trace_qcom_bcm_write(offset, value);
    switch (offset) {
    case BCM_SEQ_PC:
    case BCM_EVENT:
    case BCM_IRQ_STATUS:
        break;
    case BCM_SEQ_START:
        s->bcm[offset / 4] = value;
        if ((value & SEQ_START_GO) && !(old & SEQ_START_GO)) {
            bcm_seq_run(s, value & SEQ_START_PC);
        }
        break;
    case BCM_IRQ_ENABLE:
        s->bcm[offset / 4] = value;
        bcm_update_irq(s);
        break;
    case BCM_IRQ_CLEAR:
        s->bcm[BCM_IRQ_STATUS / 4] &= ~value;
        bcm_update_irq(s);
        break;
    default:
        s->bcm[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps bcm_ops = {
    .read = bcm_read,
    .write = bcm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Aggregated resource controller
 *
 * Each resource is a power rail, and has a sequencer with a program in the
 * same instruction set as the one of the BCM. The programs only start steps
 * in other units and wait for them, so they are not executed: a resource is
 * always idle, at the start of its program.
 */
#define ARC_ENABLE              0x7000
#define ARC_SEQ_START           0x4080
#define ARC_NUM_RESOURCES       12
#define ARC_RES_STATUS          0x10880
#define   RES_STATUS_IDLE       BIT(0)
#define   RES_STATUS_PC_SHIFT   8
#define ARC_STATUS              0x11704
#define   ARC_STATUS_IDLE       BIT(0)

static uint64_t arc_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomRpmhState *s = opaque;
    uint32_t value = s->arc[offset / 4];
    bool enabled = s->arc[ARC_ENABLE / 4] & 1;

    switch (offset) {
    case ARC_RES_STATUS ... ARC_RES_STATUS + (ARC_NUM_RESOURCES - 1) * 4:
        value = s->arc[(ARC_SEQ_START + offset - ARC_RES_STATUS) / 4] <<
                RES_STATUS_PC_SHIFT;
        if (enabled) {
            value |= RES_STATUS_IDLE;
        }
        break;
    case ARC_STATUS:
        value = enabled ? ARC_STATUS_IDLE : 0;
        break;
    }
    trace_qcom_arc_read(offset, value);
    return value;
}

static void arc_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomRpmhState *s = opaque;

    trace_qcom_arc_write(offset, value);
    s->arc[offset / 4] = value;
}

static const MemoryRegionOps arc_ops = {
    .read = arc_read,
    .write = arc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rpmh_request(QcomRpmhIf *obj, QcomRpmhRequest *req)
{
    qcom_rpmh_complete(req, 0);
}

static void rpmh_reset_hold(Object *obj, ResetType type)
{
    QcomRpmhState *s = QCOM_RPMH(obj);

    memset(s->vrm, 0, sizeof(s->vrm));
    memset(s->bcm, 0, sizeof(s->bcm));
    memset(s->arc, 0, sizeof(s->arc));
    s->seq_out = 0;
    s->seq_imm = 0;
    bcm_update_irq(s);
}

static void rpmh_init(Object *obj)
{
    QcomRpmhState *s = QCOM_RPMH(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->vrm_iomem, obj, &vrm_ops, s, "qcom-rpmh.vrm",
                          VRM_NUM_REGS * 4);
    sysbus_init_mmio(sbd, &s->vrm_iomem);
    memory_region_init_io(&s->bcm_iomem, obj, &bcm_ops, s, "qcom-rpmh.bcm",
                          BCM_NUM_REGS * 4);
    sysbus_init_mmio(sbd, &s->bcm_iomem);
    memory_region_init_io(&s->arc_iomem, obj, &arc_ops, s, "qcom-rpmh.arc",
                          ARC_NUM_REGS * 4);
    sysbus_init_mmio(sbd, &s->arc_iomem);
    for (int i = 0; i < BCM_NUM_IRQS; i++) {
        sysbus_init_irq(sbd, &s->bcm_irq[i]);
    }
}

static const VMStateDescription vmstate_rpmh = {
    .name = TYPE_QCOM_RPMH,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(vrm, QcomRpmhState, VRM_NUM_REGS),
        VMSTATE_UINT32_ARRAY(bcm, QcomRpmhState, BCM_NUM_REGS),
        VMSTATE_UINT32_ARRAY(arc, QcomRpmhState, ARC_NUM_REGS),
        VMSTATE_UINT64(seq_out, QcomRpmhState),
        VMSTATE_UINT8(seq_imm, QcomRpmhState),
        VMSTATE_END_OF_LIST()
    },
};

static void rpmh_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm RPMh shared resources";
    dc->vmsd = &vmstate_rpmh;
    rc->phases.hold = rpmh_reset_hold;
    QCOM_RPMH_IF_CLASS(klass)->request = rpmh_request;
}

static const TypeInfo rpmh_types[] = {
    {
        .name = TYPE_QCOM_RPMH,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomRpmhState),
        .instance_init = rpmh_init,
        .class_init = rpmh_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_QCOM_RPMH_IF },
            { }
        },
    },
};
DEFINE_TYPES(rpmh_types)
