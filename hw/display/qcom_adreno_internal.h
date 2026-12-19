/*
 * Qualcomm Adreno 600 series GPU, interface between its parts
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_QCOM_ADRENO_INTERNAL_H
#define HW_DISPLAY_QCOM_ADRENO_INTERNAL_H

#include "hw/display/qcom_adreno.h"

/* Bits of the interrupt registers of the RBBM */
#define RBBM_INT_CP_GMU         BIT(4)
#define RBBM_INT_CP_SW          BIT(8)
#define RBBM_INT_CP_HW_ERROR    BIT(9)
#define RBBM_INT_CP_IB2         BIT(13)
#define RBBM_INT_CP_IB1         BIT(14)
#define RBBM_INT_CP_RB          BIT(15)
#define RBBM_INT_RB_DONE_TS     BIT(17)
#define RBBM_INT_WT_DONE_TS     BIT(18)
#define RBBM_INT_CACHE_FLUSH_TS BIT(20)

uint32_t qcom_adreno_reg_read(QcomAdrenoState *s, uint32_t reg);
void qcom_adreno_reg_write(QcomAdrenoState *s, uint32_t reg, uint32_t value);
void qcom_adreno_raise(QcomAdrenoState *s, uint32_t bits);

/* Command processor */
void qcom_adreno_cp_init(QcomAdrenoState *s);
void qcom_adreno_cp_reset(QcomAdrenoState *s);
bool qcom_adreno_cp_busy(QcomAdrenoState *s);
void qcom_adreno_cp_reg_written(QcomAdrenoState *s, uint32_t reg,
                                uint32_t value);

/* Graphics pipeline */
extern const VMStateDescription vmstate_qcom_adreno_3d;
QcomAdreno3d *qcom_adreno_3d_new(QcomAdrenoState *s);
void qcom_adreno_3d_reset(QcomAdreno3d *g);
void qcom_adreno_load_state(QcomAdreno3d *g, const uint32_t *p,
                            unsigned count);
void qcom_adreno_draw(QcomAdreno3d *g, uint32_t initiator, uint32_t instances,
                      uint32_t count, uint32_t first, uint64_t index_base,
                      uint32_t max_indices);
void qcom_adreno_resolve(QcomAdreno3d *g);
void qcom_adreno_blit(QcomAdreno3d *g);
uint64_t qcom_adreno_sample_count(QcomAdreno3d *g);
/* Give up pointers to memory, before others may look at it */
void qcom_adreno_unmap_all(QcomAdreno3d *g);

#endif
