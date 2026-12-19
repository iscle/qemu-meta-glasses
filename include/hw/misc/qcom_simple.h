/*
 * Small Qualcomm SoC peripherals: PRNG and MPM sleep counter
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_SIMPLE_H
#define HW_MISC_QCOM_SIMPLE_H

/* Random number generator: one 4 KiB execution environment per sysbus MMIO */
#define TYPE_QCOM_PRNG          "qcom-prng"
/* Free-running 32768 Hz always-on counter */
#define TYPE_QCOM_SLEEP_COUNTER "qcom-sleep-counter"

#endif
