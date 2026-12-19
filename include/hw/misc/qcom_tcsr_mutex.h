/*
 * Qualcomm TCSR hardware mutexes
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_TCSR_MUTEX_H
#define HW_MISC_QCOM_TCSR_MUTEX_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_TCSR_MUTEX "qcom-tcsr-mutex"
OBJECT_DECLARE_SIMPLE_TYPE(QcomTcsrMutexState, QCOM_TCSR_MUTEX)

#define QCOM_TCSR_NUM_MUTEXES   32
#define QCOM_TCSR_MUTEX_STRIDE  0x1000

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: a page for each mutex
 */
struct QcomTcsrMutexState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t owner[QCOM_TCSR_NUM_MUTEXES];  /* 0: free */
};

/* For models of processors. The owner must not be 0. */
bool qcom_tcsr_mutex_trylock(QcomTcsrMutexState *s, unsigned n, uint32_t owner);
void qcom_tcsr_mutex_unlock(QcomTcsrMutexState *s, unsigned n);

#endif
