/*
 * Qualcomm WCN7850 wireless chip
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_WCN7850_H
#define HW_NET_WCN7850_H

#include "qom/object.h"

#define TYPE_WCN7850 "wcn7850"
typedef struct WcnState WcnState;
DECLARE_INSTANCE_CHECKER(WcnState, WCN7850, TYPE_WCN7850)

#endif
