/*
 * Qualcomm Hexagon DSP subsystem (QDSP6SS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_QDSP6SS_H
#define HW_MISC_QCOM_QDSP6SS_H

#include "hw/audio/qcom_spf.h"
#include "hw/core/sysbus.h"
#include "hw/misc/qcom_glink.h"
#include "hw/misc/qcom_ipcc.h"
#include "hw/misc/qcom_smem.h"
#include "hw/misc/qcom_tcsr_mutex.h"
#include "qom/object.h"

#define TYPE_QCOM_QDSP6SS "qcom-qdsp6ss"
OBJECT_DECLARE_SIMPLE_TYPE(QcomQdsp6ssState, QCOM_QDSP6SS)

#define QCOM_QDSP6SS_SIZE       0x1000

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: public registers
 *  + link property "ipcc": doorbells to and from the DSP
 *  + link property "mutex": hardware mutexes, for the shared memory
 *  + link property "audio": audio firmware. Only the audio DSP has it.
 *  + properties "smem-base", "smem-size": shared memory
 *  + property "client": number of the DSP in the IPCC
 *  + property "host": number of the DSP in the shared memory
 *  + property "node": number of the DSP in the IPC router
 *  + properties "smp2p-in", "smp2p-out": shared memory items with the state
 *    of the application processors and of the DSP
 *  + unnamed GPIO input 0: interrupt of the IPCC
 */
struct QcomQdsp6ssState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer *timer;
    QcomIpccState *ipcc;
    QcomTcsrMutexState *mutex;
    QcomSpfState *audio;
    QcomSmem smem;
    uint8_t client;
    uint32_t node;
    uint16_t smp2p_in;
    uint16_t smp2p_out;

    uint32_t regs[QCOM_QDSP6SS_SIZE / 4];
    uint32_t phase;     /* of the start of the firmware */
    uint32_t state;     /* as told to the application processors */

    QcomGlink glink;
    uint32_t apss_node;
};

/* For the parts of the model: set up the channels of the firmware */
void qcom_qdsp6ss_init_services(QcomQdsp6ssState *s);

#endif
