/*
 * Qualcomm inter-processor communication controller (IPCC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_IPCC_H
#define HW_MISC_QCOM_IPCC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_IPCC "qcom-ipcc"
OBJECT_DECLARE_SIMPLE_TYPE(QcomIpccState, QCOM_IPCC)

#define QCOM_IPCC_NUM_CLIENTS   40
#define QCOM_IPCC_FRAME_SIZE    0x1000
#define QCOM_IPCC_NONE          UINT32_MAX

/* Numbers of clients, the same in all chips */
enum {
    QCOM_IPCC_AOP = 0,
    QCOM_IPCC_TZ = 1,
    QCOM_IPCC_LPASS = 3,
    QCOM_IPCC_CDSP = 6,
    QCOM_IPCC_APSS = 8,
    QCOM_IPCC_TME = 23,
};

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: one frame of registers for each client
 *  + sysbus IRQ n: interrupt to client n
 */
struct QcomIpccState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq[QCOM_IPCC_NUM_CLIENTS];

    uint32_t config[QCOM_IPCC_NUM_CLIENTS];
    /* Signals by receiver and sender, a bit for each */
    uint32_t pending[QCOM_IPCC_NUM_CLIENTS * QCOM_IPCC_NUM_CLIENTS];
    uint32_t enabled[QCOM_IPCC_NUM_CLIENTS * QCOM_IPCC_NUM_CLIENTS];
};

/* For models of clients: a client and signal, as in the registers */
#define QCOM_IPCC_ID(client, signal) ((uint32_t)(client) << 16 | (signal))

void qcom_ipcc_send(QcomIpccState *s, unsigned from, uint32_t id);
void qcom_ipcc_enable(QcomIpccState *s, unsigned client, uint32_t id);
/* Take the next signal to a client, or QCOM_IPCC_NONE */
uint32_t qcom_ipcc_receive(QcomIpccState *s, unsigned client);

#endif
