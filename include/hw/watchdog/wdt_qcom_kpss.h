/*
 * Qualcomm KPSS watchdog
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_WATCHDOG_WDT_QCOM_KPSS_H
#define HW_WATCHDOG_WDT_QCOM_KPSS_H

#include "qom/object.h"

#define TYPE_QCOM_KPSS_WDT "qcom-kpss-wdt"
OBJECT_DECLARE_SIMPLE_TYPE(QcomKpssWdtState, QCOM_KPSS_WDT)

#endif
