/*
 * Qualcomm RPMh resource state coordinator (RSC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_QCOM_RPMH_RSC_H
#define HW_MISC_QCOM_RPMH_RSC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define RSC_MAX_DRVS    4
#define RSC_MAX_TCS     32
#define RSC_MAX_CMDS    16

typedef struct QcomRpmhRscState QcomRpmhRscState;

/* A command on its way from a triggered command set (TCS) to a resource */
typedef struct QcomRpmhRequest {
    QcomRpmhRscState *rsc;
    uint8_t drv;        /* DRV of the RSC */
    uint8_t tcs;
    uint8_t cmd;
    bool pending;
    /* Number of the DRV among all RSCs, resources keep one vote for each */
    uint8_t voter;
    bool write;
    uint32_t addr;
    uint32_t data;
} QcomRpmhRequest;

/* The resources, which execute the commands of all RSCs */
#define TYPE_QCOM_RPMH_IF "qcom-rpmh-if"
typedef struct QcomRpmhIfClass QcomRpmhIfClass;
DECLARE_CLASS_CHECKERS(QcomRpmhIfClass, QCOM_RPMH_IF, TYPE_QCOM_RPMH_IF)
#define QCOM_RPMH_IF(obj) INTERFACE_CHECK(QcomRpmhIf, (obj), TYPE_QCOM_RPMH_IF)
typedef struct QcomRpmhIf QcomRpmhIf;

struct QcomRpmhIfClass {
    InterfaceClass parent_class;

    /*
     * Execute @req. Call qcom_rpmh_complete() when the resource has reached
     * the requested state, either before this returns or at a later time.
     */
    void (*request)(QcomRpmhIf *obj, QcomRpmhRequest *req);
};

/* @data is the response to a read */
void qcom_rpmh_complete(QcomRpmhRequest *req, uint32_t data);

#define TYPE_QCOM_RPMH_RSC "qcom-rpmh-rsc"
OBJECT_DECLARE_SIMPLE_TYPE(QcomRpmhRscState, QCOM_RPMH_RSC)

#define RSC_NUM_REGS    (0x10000 / 4)

typedef struct QcomRpmhDrv {
    QcomRpmhRscState *rsc;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[RSC_NUM_REGS];
    QcomRpmhRequest req[RSC_MAX_TCS][RSC_MAX_CMDS];
} QcomRpmhDrv;

/*
 * QEMU interface:
 *  + QOM property "rpmh": the resources, an object with TYPE_QCOM_RPMH_IF
 *  + QOM property "version": value of the identification register
 *  + QOM property "tcs-offset": offset of the first TCS within a DRV
 *  + QOM property "cmds-per-tcs"
 *  + QOM property "seq-words": size of the memory of the sequencer
 *  + QOM property "first-voter": number of DRV 0 among all RSCs
 *  + QOM array property "num-tcs": number of TCSs of each DRV
 *  + sysbus MMIO region n: registers of DRV n
 *  + sysbus IRQ n: a TCS of DRV n has completed
 */
struct QcomRpmhRscState {
    SysBusDevice parent_obj;

    QcomRpmhIf *rpmh;
    uint32_t version;
    uint32_t tcs_offset;
    uint32_t cmds_per_tcs;
    uint32_t seq_words;
    uint32_t first_voter;
    uint32_t num_drvs;
    uint32_t *num_tcs;

    QcomRpmhDrv drv[RSC_MAX_DRVS];
};

/* For subsystems with signals of their own to the sequencer of DRV @n */
void qcom_rpmh_rsc_set_sleep(QcomRpmhRscState *s, unsigned n, bool sleep);

#endif
