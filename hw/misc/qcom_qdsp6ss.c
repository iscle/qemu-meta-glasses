/*
 * Qualcomm Hexagon DSP subsystem (QDSP6SS)
 *
 * The public registers have a state machine which takes the core out of
 * reset. Secure software starts it once the firmware of the DSP is in memory.
 *
 * The core itself is not modelled, and the firmware does not run. A model of
 * what it does for the application processors is here instead: the DSP reports
 * through shared memory that it is ready, that it has taken over its power
 * votes, and later that it has stopped. Its services are in a separate file.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_qdsp6ss.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "trace.h"

#define QDSP6SS_BOOT_CMD        0x404
#define   BOOT_CMD_START        BIT(0)
#define QDSP6SS_BOOT_STATUS     0x408
#define   BOOT_STATUS_DONE      BIT(0)

/* Not measured on hardware */
#define FIRMWARE_START_MS       100
#define MUTEX_RETRY_US          10

/* State bits from one processor to another (SMP2P) */
#define SMP2P_SIGNAL            2       /* of the IPCC */
#define SMP2P_MAGIC             0x504d5324      /* "$SMP" */
#define SMP2P_VERSION           4
#define SMP2P_HOSTS             8
#define SMP2P_NUM_ENTRIES       12
#define SMP2P_ENTRIES           20
#define SMP2P_NAME_SIZE         16
#define SMP2P_ENTRY_SIZE        (SMP2P_NAME_SIZE + 4)
#define SMP2P_MAX_ENTRIES       16
#define SMP2P_SIZE              (SMP2P_ENTRIES + \
                                 SMP2P_MAX_ENTRIES * SMP2P_ENTRY_SIZE)

#define GLINK_SIGNAL            0       /* of the IPCC */

#define STATE_READY             BIT(1)
#define STATE_HANDOVER          BIT(2)
#define STATE_STOP_ACK          BIT(3)
#define REQUEST_STOP            BIT(0)

enum {
    PHASE_OFF,
    PHASE_STARTING,
    PHASE_RUNNING,
};

static uint32_t smp2p_item(QcomQdsp6ssState *s, unsigned item)
{
    uint32_t size = SMP2P_SIZE;

    return qcom_smem_get(&s->smem, item, &size);
}

/* Tell the application processors about the state of the firmware */
static void qdsp6ss_set_state(QcomQdsp6ssState *s, uint32_t state)
{
    uint32_t item = smp2p_item(s, s->smp2p_out);

    s->state = state;
    trace_qcom_qdsp6ss_state(s->smem.host, state);
    if (item) {
        qcom_smem_stl(item + SMP2P_ENTRIES + SMP2P_NAME_SIZE, state);
        smp_wmb();
        qcom_ipcc_send(s->ipcc, s->client,
                       QCOM_IPCC_ID(QCOM_IPCC_APSS, SMP2P_SIGNAL));
    }
}

static void qdsp6ss_ring(void *opaque)
{
    QcomQdsp6ssState *s = opaque;

    qcom_ipcc_send(s->ipcc, s->client,
                   QCOM_IPCC_ID(QCOM_IPCC_APSS, GLINK_SIGNAL));
}

/* Returns false to be called again */
static bool qdsp6ss_open_smem(QcomQdsp6ssState *s)
{
    static const char name[SMP2P_NAME_SIZE] = "slave-kernel";
    uint32_t in, out, version = 1;
    bool ok;

    if (!qcom_tcsr_mutex_trylock(s->mutex, QCOM_SMEM_MUTEX, s->smem.host + 1)) {
        return false;
    }
    out = qcom_smem_alloc(&s->smem, s->smp2p_out, SMP2P_SIZE);
    ok = qcom_glink_start(&s->glink);
    qcom_tcsr_mutex_unlock(s->mutex, QCOM_SMEM_MUTEX);
    if (!out || !ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "qdsp6ss: no shared memory for host "
                      "%u\n", s->smem.host);
        return true;
    }

    /* Speak the version of the other side, without optional features */
    in = smp2p_item(s, s->smp2p_in);
    if (in && qcom_smem_ldl(in) == SMP2P_MAGIC &&
        (qcom_smem_ldl(in + 4) & 0xff)) {
        version = qcom_smem_ldl(in + 4) & 0xff;
    }
    qcom_smem_stl(out + SMP2P_HOSTS, s->smem.host | QCOM_SMEM_HOST_APSS << 16);
    address_space_write(&address_space_memory, out + SMP2P_ENTRIES,
                        MEMTXATTRS_UNSPECIFIED, name, sizeof(name));
    qcom_smem_stl(out + SMP2P_ENTRIES + SMP2P_NAME_SIZE, 0);
    qcom_smem_stl(out + SMP2P_NUM_ENTRIES, SMP2P_MAX_ENTRIES | 1 << 16);
    qcom_smem_stl(out, SMP2P_MAGIC);
    smp_wmb();
    qcom_smem_stl(out + SMP2P_VERSION, version);
    return true;
}

static void qdsp6ss_run(void *opaque)
{
    QcomQdsp6ssState *s = opaque;

    if (s->phase != PHASE_STARTING) {
        return;
    }
    if (!qdsp6ss_open_smem(s)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            MUTEX_RETRY_US * SCALE_US);
        return;
    }
    s->phase = PHASE_RUNNING;
    qcom_ipcc_enable(s->ipcc, s->client,
                     QCOM_IPCC_ID(QCOM_IPCC_APSS, SMP2P_SIGNAL));
    qcom_ipcc_enable(s->ipcc, s->client,
                     QCOM_IPCC_ID(QCOM_IPCC_APSS, GLINK_SIGNAL));
    qdsp6ss_set_state(s, STATE_READY | STATE_HANDOVER);
}

/* Stop what the firmware does, without a word to the other side */
static void qdsp6ss_stop(QcomQdsp6ssState *s)
{
    qcom_glink_reset(&s->glink);
    s->apss_node = 0;
    if (s->audio) {
        qcom_spf_stop(s->audio);
    }
}

static void qdsp6ss_check_requests(QcomQdsp6ssState *s)
{
    uint32_t item = smp2p_item(s, s->smp2p_in), num;

    if (!item) {
        return;
    }
    smp_rmb();
    num = MIN(qcom_smem_lduw(item + SMP2P_NUM_ENTRIES + 2), SMP2P_MAX_ENTRIES);
    for (uint32_t i = 0; i < num; i++) {
        uint32_t entry = item + SMP2P_ENTRIES + i * SMP2P_ENTRY_SIZE;
        char name[SMP2P_NAME_SIZE];
        uint32_t state;

        address_space_read(&address_space_memory, entry,
                           MEMTXATTRS_UNSPECIFIED, name, sizeof(name));
        if (strncmp(name, "master-kernel", sizeof(name))) {
            continue;
        }
        state = qcom_smem_ldl(entry + SMP2P_NAME_SIZE) & REQUEST_STOP ?
                s->state | STATE_STOP_ACK : s->state & ~STATE_STOP_ACK;
        if (state != s->state) {
            if (state & STATE_STOP_ACK) {
                qdsp6ss_stop(s);
            }
            qdsp6ss_set_state(s, state);
        }
    }
}

static void qdsp6ss_irq(void *opaque, int n, int level)
{
    QcomQdsp6ssState *s = opaque;
    uint32_t signals = 0, id;

    if (!level) {
        return;
    }
    while ((id = qcom_ipcc_receive(s->ipcc, s->client)) != QCOM_IPCC_NONE) {
        signals |= BIT(id & 0x1f);
    }
    if (s->phase != PHASE_RUNNING) {
        return;
    }
    if (signals & BIT(SMP2P_SIGNAL)) {
        qdsp6ss_check_requests(s);
    }
    if ((signals & BIT(GLINK_SIGNAL)) && !(s->state & STATE_STOP_ACK)) {
        qcom_glink_notify(&s->glink);
    }
}

static uint64_t qdsp6ss_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomQdsp6ssState *s = opaque;

    if (offset == QDSP6SS_BOOT_STATUS) {
        return s->phase == PHASE_OFF ? 0 : BOOT_STATUS_DONE;
    }
    qemu_log_mask(LOG_UNIMP, "qdsp6ss %u: read of 0x%" HWADDR_PRIx "\n",
                  s->smem.host, offset);
    return s->regs[offset / 4];
}

static void qdsp6ss_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    QcomQdsp6ssState *s = opaque;

    trace_qcom_qdsp6ss_write(s->smem.host, offset, value);
    s->regs[offset / 4] = value;
    if (offset == QDSP6SS_BOOT_CMD && (value & BOOT_CMD_START)) {
        if (s->phase == PHASE_RUNNING) {
            qdsp6ss_set_state(s, 0);
        }
        qdsp6ss_stop(s);
        s->phase = PHASE_STARTING;
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            FIRMWARE_START_MS * SCALE_MS);
    }
}

static const MemoryRegionOps qdsp6ss_ops = {
    .read = qdsp6ss_read,
    .write = qdsp6ss_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void qdsp6ss_reset_enter(Object *obj, ResetType type)
{
    QcomQdsp6ssState *s = QCOM_QDSP6SS(obj);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->phase = PHASE_OFF;
    s->state = 0;
    qdsp6ss_stop(s);
}

static void qdsp6ss_realize(DeviceState *dev, Error **errp)
{
    QcomQdsp6ssState *s = QCOM_QDSP6SS(dev);

    if (!s->ipcc || !s->mutex) {
        error_setg(errp, "links 'ipcc' and 'mutex' must be set");
        return;
    }
    if (!qcom_smem_is_valid(&s->smem)) {
        error_setg(errp, "property 'smem-size' must be set");
        return;
    }
    if (s->client >= QCOM_IPCC_NUM_CLIENTS) {
        error_setg(errp, "there is no IPCC client %u", s->client);
        return;
    }
    s->glink.smem = s->smem;
    s->glink.doorbell = qdsp6ss_ring;
    s->glink.opaque = s;
    qcom_qdsp6ss_init_services(s);
}

static void qdsp6ss_init(Object *obj)
{
    QcomQdsp6ssState *s = QCOM_QDSP6SS(obj);

    memory_region_init_io(&s->iomem, obj, &qdsp6ss_ops, s, TYPE_QCOM_QDSP6SS,
                          QCOM_QDSP6SS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_in(DEVICE(obj), qdsp6ss_irq, 1);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, qdsp6ss_run, s);
    qcom_glink_init(&s->glink);
}

static void qdsp6ss_finalize(Object *obj)
{
    QcomQdsp6ssState *s = QCOM_QDSP6SS(obj);

    timer_free(s->timer);
    qcom_glink_finalize(&s->glink);
}

static const Property qdsp6ss_properties[] = {
    DEFINE_PROP_LINK("ipcc", QcomQdsp6ssState, ipcc, TYPE_QCOM_IPCC,
                     QcomIpccState *),
    DEFINE_PROP_LINK("mutex", QcomQdsp6ssState, mutex, TYPE_QCOM_TCSR_MUTEX,
                     QcomTcsrMutexState *),
    DEFINE_PROP_LINK("audio", QcomQdsp6ssState, audio, TYPE_QCOM_SPF,
                     QcomSpfState *),
    DEFINE_PROP_UINT32("smem-base", QcomQdsp6ssState, smem.base, 0),
    DEFINE_PROP_UINT32("smem-size", QcomQdsp6ssState, smem.size, 0),
    DEFINE_PROP_UINT8("client", QcomQdsp6ssState, client, 0),
    DEFINE_PROP_UINT16("host", QcomQdsp6ssState, smem.host, 0),
    DEFINE_PROP_UINT32("node", QcomQdsp6ssState, node, 0),
    DEFINE_PROP_UINT16("smp2p-in", QcomQdsp6ssState, smp2p_in, 0),
    DEFINE_PROP_UINT16("smp2p-out", QcomQdsp6ssState, smp2p_out, 0),
};

static const VMStateDescription vmstate_qdsp6ss = {
    .name = TYPE_QCOM_QDSP6SS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, QcomQdsp6ssState),
        VMSTATE_UINT32_ARRAY(regs, QcomQdsp6ssState, QCOM_QDSP6SS_SIZE / 4),
        VMSTATE_UINT32(phase, QcomQdsp6ssState),
        VMSTATE_UINT32(state, QcomQdsp6ssState),
        VMSTATE_STRUCT(glink, QcomQdsp6ssState, 1, vmstate_qcom_glink,
                       QcomGlink),
        VMSTATE_UINT32(apss_node, QcomQdsp6ssState),
        VMSTATE_END_OF_LIST()
    },
};

static void qdsp6ss_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm Hexagon DSP subsystem (without the DSP core)";
    dc->realize = qdsp6ss_realize;
    dc->vmsd = &vmstate_qdsp6ss;
    device_class_set_props(dc, qdsp6ss_properties);
    RESETTABLE_CLASS(klass)->phases.enter = qdsp6ss_reset_enter;
}

static const TypeInfo qdsp6ss_types[] = {
    {
        .name = TYPE_QCOM_QDSP6SS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomQdsp6ssState),
        .instance_init = qdsp6ss_init,
        .instance_finalize = qdsp6ss_finalize,
        .class_init = qdsp6ss_class_init,
    },
};
DEFINE_TYPES(qdsp6ss_types)
