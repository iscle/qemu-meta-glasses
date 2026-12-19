/*
 * Qualcomm WCN7850 wireless chip: Bluetooth
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_WCN7850_BT_H
#define HW_NET_WCN7850_BT_H

#include "chardev/char.h"
#include "hw/core/qdev.h"
#include "qom/object.h"

/*
 * Bluetooth has its own processor in the chip, which is connected to a UART
 * of the host.
 *
 * Named GPIO input "enable": the chip runs while it is high.
 * Named GPIO output "tx": the line which is the "rx" of the host. It is high
 * while idle. Hosts use it as an interrupt while their UART is off.
 *
 * Property "hci": a character device with another Bluetooth controller, in
 * the UART protocol (H4), which becomes the radio.
 */
#define TYPE_WCN7850_BT "wcn7850-bt"
OBJECT_DECLARE_SIMPLE_TYPE(WcnBtState, WCN7850_BT)

/* Create the chip; *chr is what to connect to the UART */
DeviceState *wcn7850_bt_create(Object *parent, Chardev **chr);

#endif
