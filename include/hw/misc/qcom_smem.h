/*
 * Qualcomm shared memory (SMEM), for models of processors which use it
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_SMEM_H
#define HW_MISC_QCOM_SMEM_H

/* The hardware mutex which protects the allocation of items */
#define QCOM_SMEM_MUTEX         3
#define QCOM_SMEM_HOST_APSS     0

typedef struct QcomSmem {
    uint32_t base;
    uint32_t size;
    uint16_t host;      /* number of the processor with this view */
} QcomSmem;

uint32_t qcom_smem_ldl(uint32_t addr);
uint16_t qcom_smem_lduw(uint32_t addr);
void qcom_smem_stl(uint32_t addr, uint32_t value);

/*
 * Find an item in the partition shared with the application processors, with at
 * least *@size bytes. Returns the address of the data or 0, and updates @size.
 */
uint32_t qcom_smem_get(const QcomSmem *s, unsigned item, uint32_t *size);
/* The same, but create the item if necessary. The mutex must be held. */
uint32_t qcom_smem_alloc(const QcomSmem *s, unsigned item, uint32_t size);
bool qcom_smem_is_valid(const QcomSmem *s);

#endif
