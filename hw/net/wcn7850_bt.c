/*
 * Qualcomm WCN7850 wireless chip ("Hamilton"): Bluetooth
 *
 * This part of the chip is connected to a UART and speaks the host controller
 * interface (HCI) of the Bluetooth specification:
 *
 *  - After power on, only its boot ROM runs. The host sends the actual
 *    firmware and a configuration ("NVM") with vendor commands. Neither is
 *    executed here, but the parts which matter to the host are respected:
 *    which replies it wants, the address, and whether to use:
 *  - In-band sleep: single bytes between packets tell when one side stops to
 *    send. It has to wake the other side before it sends again.
 *  - Then it is a Bluetooth controller. This one works, but it is alone: no
 *    device is in reach, so searches find nothing and connections time out.
 *
 * Optionally, the radio is another controller: after the host's first reset
 * of the controller, the commands of the specification and all data go to
 * the character device "hci", as packets of the UART protocol (H4), and the
 * packets which come from it go to the host. This connects the glasses to
 * the virtual radio of Android's emulator, "netsimd --hci-port", or to a
 * real controller. The commands of the vendor and those about the path from
 * the chip to the antenna are about the glasses and not the radio: they
 * remain with this model.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/fifo8.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "chardev/char-fe.h"
#include "crypto/cipher.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/net/wcn7850_bt.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "trace.h"

/* Packets on the UART, and the bytes of the in-band sleep protocol */
#define PKT_COMMAND             0x01
#define PKT_ACL                 0x02
#define PKT_SCO                 0x03
#define PKT_EVENT               0x04
#define PKT_ISO                 0x05
#define IBS_WAKE_ACK            0xfc
#define IBS_WAKE_IND            0xfd
#define IBS_SLEEP_IND           0xfe

#define EV_INQUIRY_COMPLETE     0x01
#define EV_CONNECTION_COMPLETE  0x03
#define EV_REMOTE_NAME_COMPLETE 0x07
#define EV_COMMAND_COMPLETE     0x0e
#define EV_COMMAND_STATUS       0x0f
#define EV_LE                   0x3e
#define LE_EV_CONNECTION        0x01
#define LE_EV_CONNECTION_V2     0x0a

#define ERR_UNKNOWN_COMMAND     0x01
#define ERR_NO_CONNECTION       0x02
#define ERR_PAGE_TIMEOUT        0x04
#define ERR_DISALLOWED          0x0c
#define ERR_INVALID_PARAMETERS  0x12

/* Identity, as the host finds it in its file with the firmware */
#define PRODUCT_ID              0x19
#define ROM_VERSION             0x0200
#define SOC_ID                  0x40170200

/* Bluetooth 5.4; a fully updated chip says the same */
#define HCI_VERSION             13
#define MANUFACTURER_QUALCOMM   29

#define ACL_LEN                 1021
#define SCO_LEN                 240
#define LE_LEN                  251
#define NUM_PACKETS             8
#define LIST_SIZE               32      /* of other devices; assumed */
#define TX_POWER                10      /* dBm */

#define LATENCY_US              100
#define SLEEP_AFTER_MS          20
#define WAKE_RETRY_MS           50

#define RX_SIZE                 (5 + 4096)
#define OUT_SIZE                (8 * 1024)
#define SETTINGS_SIZE           640
#define HEADER_SIZE             40

typedef struct WcnBtChardev WcnBtChardev;

struct WcnBtState {
    DeviceState parent_obj;

    WcnBtChardev *chr;
    qemu_irq tx_line;
    bool enabled;

    /* Packet from the host */
    uint8_t rx[RX_SIZE];
    uint32_t rx_len;
    /* Bytes for the host, and packets which wait until it is awake */
    Fifo8 out, waiting;
    QEMUTimer out_timer;

    /* In-band sleep */
    bool ibs, ibs_configured;
    bool awake, waking;
    QEMUTimer sleep_timer;

    /* The file in transfer: its header, and what the host wants */
    uint8_t header[HEADER_SIZE];
    uint32_t file_pos, file_size;
    bool quiet;
    uint32_t patch_version;
    /* The entry of the configuration in transfer */
    uint8_t tag[12 + ETH_ALEN];
    uint32_t tag_pos;

    uint8_t address[ETH_ALEN];
    uint8_t settings[SETTINGS_SIZE];
    uint8_t le_event_mask[8];

    /* The other controller, and the packet which comes from it */
    CharFrontend hci;
    bool remote;
    uint8_t hci_rx[RX_SIZE];
    uint32_t hci_rx_len;

    QEMUTimer inquiry_timer;
    QEMUTimer page_timer;
    uint16_t page_command;              /* which one waits for the timer */
    uint8_t page_address[ETH_ALEN];
    bool le_connecting;
};

#define TYPE_CHARDEV_WCN7850_BT "chardev-wcn7850-bt"
OBJECT_DECLARE_SIMPLE_TYPE(WcnBtChardev, CHARDEV_WCN7850_BT)

struct WcnBtChardev {
    Chardev parent;

    WcnBtState *bt;
};

/*
 * Output
 */

static int64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

/* A start bit on the line to the host */
static void start_bit(WcnBtState *s)
{
    qemu_set_irq(s->tx_line, 0);
    qemu_set_irq(s->tx_line, 1);
}

static void flush_output(void *opaque)
{
    WcnBtState *s = opaque;
    Chardev *chr = CHARDEV(s->chr);
    int space;

    /*
     * A UART which sleeps does not take bytes, but the chip sends them all
     * the same: the host then wakes from the edge on its receive pin. Here
     * the bytes wait until it takes them.
     */
    if (!fifo8_is_empty(&s->out) && !qemu_chr_be_can_write(chr)) {
        start_bit(s);
    }

    while (!fifo8_is_empty(&s->out) && (space = qemu_chr_be_can_write(chr))) {
        uint32_t len;
        const uint8_t *data = fifo8_pop_bufptr(&s->out,
                                               MIN(space,
                                                   fifo8_num_used(&s->out)),
                                               &len);

        start_bit(s);
        qemu_chr_be_write(chr, data, len);
    }
    if (s->remote) {
        qemu_chr_fe_accept_input(&s->hci);
    }
}

static void output(WcnBtState *s, const uint8_t *data, size_t len)
{
    if (len > fifo8_num_free(&s->out)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850-bt: the host does not read\n");
        return;
    }
    fifo8_push_all(&s->out, data, len);
    if (!timer_pending(&s->out_timer)) {
        timer_mod(&s->out_timer,
                  qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + LATENCY_US);
    }
}

static void output_byte(WcnBtState *s, uint8_t value)
{
    trace_wcn7850_bt_sleep("chip", value);
    output(s, &value, 1);
}

static void send_packet(WcnBtState *s, const uint8_t *data, size_t len)
{
    if (!s->ibs || s->awake) {
        output(s, data, len);
        if (s->ibs) {
            timer_mod(&s->sleep_timer, now_ms() + SLEEP_AFTER_MS);
        }
        return;
    }
    if (len > fifo8_num_free(&s->waiting)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850-bt: the host stays asleep\n");
        return;
    }
    fifo8_push_all(&s->waiting, data, len);
    if (!s->waking) {
        s->waking = true;
        output_byte(s, IBS_WAKE_IND);
        timer_mod(&s->sleep_timer, now_ms() + WAKE_RETRY_MS);
    }
}

static void sleep_timer(void *opaque)
{
    WcnBtState *s = opaque;

    if (s->waking) {
        /* Once more, unless the last one still waits for the host */
        if (fifo8_is_empty(&s->out)) {
            output_byte(s, IBS_WAKE_IND);
        } else {
            flush_output(s);
        }
        timer_mod(&s->sleep_timer, now_ms() + WAKE_RETRY_MS);
    } else if (s->awake) {
        s->awake = false;
        output_byte(s, IBS_SLEEP_IND);
    }
}

static void receive_sleep_byte(WcnBtState *s, uint8_t value)
{
    trace_wcn7850_bt_sleep("host", value);
    switch (value) {
    case IBS_WAKE_IND:
        output_byte(s, IBS_WAKE_ACK);
        break;
    case IBS_WAKE_ACK:
        if (s->waking) {
            s->waking = false;
            s->awake = true;
            while (!fifo8_is_empty(&s->waiting)) {
                uint8_t data = fifo8_pop(&s->waiting);

                output(s, &data, 1);
            }
            timer_mod(&s->sleep_timer, now_ms() + SLEEP_AFTER_MS);
        }
        break;
    }
}

static void send_event(WcnBtState *s, uint8_t event, const uint8_t *data,
                       size_t len)
{
    uint8_t packet[3 + 255] = { PKT_EVENT, event, len };

    assert(len <= 255);
    memcpy(packet + 3, data, len);
    trace_wcn7850_bt_event(event, len);
    send_packet(s, packet, 3 + len);
}

static void command_status(WcnBtState *s, uint16_t op, uint8_t status)
{
    const uint8_t data[] = { status, 1, op, op >> 8 };

    send_event(s, EV_COMMAND_STATUS, data, sizeof(data));
}

static void command_complete(WcnBtState *s, uint16_t op, uint8_t status,
                             const void *result, size_t len)
{
    uint8_t data[255] = { 1, op, op >> 8, status };

    assert(len <= sizeof(data) - 4);
    if (len) {
        memcpy(data + 4, result, len);
    }
    send_event(s, EV_COMMAND_COMPLETE, data, 4 + len);
}

/*
 * Settings which the host can read back. The first command reads one, the
 * second writes it.
 */
typedef struct Setting {
    uint16_t read, write;
    uint8_t size;
    uint8_t value[4];           /* after a reset */
    uint8_t octet, bit;         /* of the first command, see below */
} Setting;

/* Those which something else depends on */
enum {
    SETTING_NAME,
    SETTING_SIMPLE_PAIRING,
    SETTING_LE_HOST,
    SETTING_SECURE_HOST,
    SETTING_RF_PATH,
};

static const Setting settings[] = {
    [SETTING_NAME]           = { 0x0c14, 0x0c13, 248, { }, 7, 1 },
    [SETTING_SIMPLE_PAIRING] = { 0x0c55, 0x0c56, 1, { }, 17, 5 },
    [SETTING_LE_HOST]        = { 0x0c6c, 0x0c6d, 2, { }, 24, 5 },
    [SETTING_SECURE_HOST]    = { 0x0c79, 0x0c7a, 1, { }, 32, 2 },
    /* The losses of the board between the chip and the antenna */
    [SETTING_RF_PATH]        = { 0x204c, 0x204d, 4, { }, 39, 0 },
    { 0x080e, 0x080f, 2, { }, 5, 3 },                   /* link policy */
    { 0x0c09, 0x0c0a, 1, { }, 6, 2 },                   /* type of PIN */
    { 0x0c15, 0x0c16, 2, { 0xa0, 0x1f }, 7, 2 },        /* accept timeout */
    { 0x0c17, 0x0c18, 2, { 0x00, 0x20 }, 7, 4 },        /* page timeout */
    { 0x0c19, 0x0c1a, 1, { }, 7, 6 },                   /* scan enable */
    { 0x0c1b, 0x0c1c, 4, { 0x00, 0x08, 0x12, 0x00 }, 8, 0 }, /* page scan */
    { 0x0c1d, 0x0c1e, 4, { 0x00, 0x10, 0x12, 0x00 }, 8, 2 }, /* inquiry scan */
    { 0x0c1f, 0x0c20, 1, { }, 8, 4 },                   /* authentication */
    { 0x0c23, 0x0c24, 3, { }, 9, 0 },                   /* class of device */
    { 0x0c25, 0x0c26, 2, { 0x60, 0x00 }, 9, 2 },        /* voice */
    { 0x0c29, 0x0c2a, 1, { 1 }, 9, 6 },                 /* broadcasts */
    { 0x0c2e, 0x0c2f, 1, { }, 10, 3 },                  /* SCO flow control */
    { 0x0c42, 0x0c43, 1, { }, 12, 4 },                  /* inquiry scan type */
    { 0x0c44, 0x0c45, 1, { }, 12, 6 },                  /* inquiry mode */
    { 0x0c46, 0x0c47, 1, { }, 13, 0 },                  /* page scan type */
    { 0x0c48, 0x0c49, 1, { 1 }, 13, 2 },                /* AFH assessment */
    { 0x0c51, 0x0c52, 241, { }, 17, 0 },                /* inquiry response */
    { 0x0c58, 0x0c59, 1, { }, 18, 0 },                  /* inquiry power */
    { 0x0c5a, 0x0c5b, 1, { }, 18, 2 },                  /* erroneous data */
    { 0x2023, 0x2024, 4, { 27, 0, 0x48, 0x01 }, 33, 7 }, /* data length */
};

static uint8_t *setting(WcnBtState *s, unsigned index)
{
    unsigned offset = 0;

    for (unsigned i = 0; i < index; i++) {
        offset += settings[i].size;
    }
    assert(offset + settings[index].size <= SETTINGS_SIZE);
    return s->settings + offset;
}

static bool setting_command(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    for (unsigned i = 0; i < ARRAY_SIZE(settings); i++) {
        if (settings[i].read == op) {
            command_complete(s, op, 0, setting(s, i), settings[i].size);
            return true;
        }
        if (settings[i].write == op) {
            if (len != settings[i].size) {
                command_complete(s, op, ERR_INVALID_PARAMETERS, NULL, 0);
            } else {
                memcpy(setting(s, i), param, len);
                command_complete(s, op, 0, NULL, 0);
            }
            return true;
        }
    }
    return false;
}

/*
 * The standard commands. Octet and bit are where the list of supported
 * commands has each.
 */
typedef struct Command {
    uint16_t op;
    uint8_t octet, bit;
    enum {
        SUCCEED,                /* has no effect that anybody could notice */
        NO_LINK_STATUS,         /* all which need a connection fail */
        NO_LINK_HANDLE,         /* likewise; the reply has the handle */
        NO_LINK_ADDRESS,        /* likewise; the reply has the address */
        CALL,
    } kind;
    void (*call)(WcnBtState *s, uint16_t op, const uint8_t *param, size_t len);
} Command;

/* Features for BR/EDR, on page 0 */
static const uint8_t features[] = {
    0, 1, 2, 3,                 /* long packets, encryption, slot offset */
    5, 7, 9, 11, 12, 13,        /* role switch, sniff, power control, SCO */
    14, 15, 16, 17, 18, 19,     /* voice formats, paging, power control */
    23, 25, 26, 27, 28, 29, 30, /* EDR, faster scans, RSSI in inquiries */
    31, 32, 33, 35, 36, 38, 39, /* eSCO, AFH, LE */
    40, 41, 42, 43, 44, 45, 46, 47,     /* sniff subrating, AFH, eSCO */
    48, 49, 51, 52, 53, 54, 56, 57, 58, /* EIR, pairing, both modes at once */
    63,                         /* there are more pages */
};

/*
 * LE: encryption, connection parameters, reject, features, ping, long data,
 * privacy, filters, 2M and coded PHY, extended advertising
 */
#define LE_FEATURES     0x19ff

static void features_page(WcnBtState *s, unsigned page, uint8_t *data)
{
    memset(data, 0, 8);
    switch (page) {
    case 0:
        for (unsigned i = 0; i < ARRAY_SIZE(features); i++) {
            data[features[i] / 8] |= BIT(features[i] % 8);
        }
        break;
    case 1:     /* what the host supports */
        data[0] = (setting(s, SETTING_SIMPLE_PAIRING)[0] & 1) |
                  (setting(s, SETTING_LE_HOST)[0] & 1) << 1 |
                  (setting(s, SETTING_SECURE_HOST)[0] & 1) << 3;
        break;
    case 2:     /* secure connections, ping */
        data[1] = BIT(0) | BIT(1);
        break;
    }
}

static void cmd_reset(WcnBtState *s, uint16_t op, const uint8_t *param,
                      size_t len);

static void cmd_inquiry(WcnBtState *s, uint16_t op, const uint8_t *param,
                        size_t len)
{
    if (len < 5) {
        command_status(s, op, ERR_INVALID_PARAMETERS);
        return;
    }
    command_status(s, op, 0);
    timer_mod(&s->inquiry_timer, now_ms() + param[3] * 1280);
}

static void cmd_inquiry_cancel(WcnBtState *s, uint16_t op,
                               const uint8_t *param, size_t len)
{
    bool active = timer_pending(&s->inquiry_timer);

    timer_del(&s->inquiry_timer);
    command_complete(s, op, active ? 0 : ERR_DISALLOWED, NULL, 0);
}

static void inquiry_timer(void *opaque)
{
    const uint8_t status = 0;

    send_event(opaque, EV_INQUIRY_COMPLETE, &status, 1);
}

/* Connect, or ask for the name: both call another device first */
static void cmd_page(WcnBtState *s, uint16_t op, const uint8_t *param,
                     size_t len)
{
    if (len < ETH_ALEN || timer_pending(&s->page_timer)) {
        command_status(s, op, len < ETH_ALEN ? ERR_INVALID_PARAMETERS
                                             : ERR_DISALLOWED);
        return;
    }
    command_status(s, op, 0);
    s->page_command = op;
    memcpy(s->page_address, param, ETH_ALEN);
    timer_mod(&s->page_timer, now_ms() + 5120);
}

static void page_result(WcnBtState *s, uint8_t status)
{
    if (s->page_command == 0x0405) {
        uint8_t data[11] = { status };

        memcpy(data + 3, s->page_address, ETH_ALEN);
        data[9] = 1;                    /* ACL */
        send_event(s, EV_CONNECTION_COMPLETE, data, sizeof(data));
    } else {
        uint8_t data[7 + 248] = { status };

        memcpy(data + 1, s->page_address, ETH_ALEN);
        send_event(s, EV_REMOTE_NAME_COMPLETE, data, sizeof(data));
    }
}

static void page_timer(void *opaque)
{
    page_result(opaque, ERR_PAGE_TIMEOUT);
}

static void cmd_page_cancel(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    uint8_t address[ETH_ALEN] = {};
    bool active = timer_pending(&s->page_timer);

    memcpy(address, param, MIN(len, sizeof(address)));
    command_complete(s, op, active ? 0 : ERR_NO_CONNECTION, address,
                     sizeof(address));
    if (active) {
        timer_del(&s->page_timer);
        page_result(s, ERR_NO_CONNECTION);
    }
}

static void cmd_stored_keys(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    const uint8_t none[4] = {};

    /* The reply to the one which deletes has only their number */
    command_complete(s, op, 0, none, op == 0x0c12 ? 2 : 4);
}

static void cmd_read_iacs(WcnBtState *s, uint16_t op, const uint8_t *param,
                          size_t len)
{
    const uint8_t general[] = { 1, 0x33, 0x8b, 0x9e };

    command_complete(s, op, 0, general, op == 0x0c38 ? 1 : sizeof(general));
}

static void cmd_local_oob(WcnBtState *s, uint16_t op, const uint8_t *param,
                          size_t len)
{
    uint8_t data[32];

    qemu_guest_getrandom_nofail(data, sizeof(data));
    command_complete(s, op, 0, data, sizeof(data));
}

static void cmd_version(WcnBtState *s, uint16_t op, const uint8_t *param,
                        size_t len)
{
    uint8_t data[8] = { HCI_VERSION };

    stw_le_p(data + 1, ROM_VERSION);
    data[3] = HCI_VERSION;
    stw_le_p(data + 4, MANUFACTURER_QUALCOMM);
    stw_le_p(data + 6, s->patch_version);
    command_complete(s, op, 0, data, sizeof(data));
}

static void cmd_supported(WcnBtState *s, uint16_t op, const uint8_t *param,
                          size_t len);

static void cmd_features(WcnBtState *s, uint16_t op, const uint8_t *param,
                         size_t len)
{
    uint8_t data[8];

    features_page(s, 0, data);
    command_complete(s, op, 0, data, sizeof(data));
}

static void cmd_extended_features(WcnBtState *s, uint16_t op,
                                  const uint8_t *param, size_t len)
{
    uint8_t data[10] = { len ? param[0] : 0, 2 };

    features_page(s, data[0], data + 2);
    command_complete(s, op, data[0] <= 2 ? 0 : ERR_INVALID_PARAMETERS, data,
                     sizeof(data));
}

static void cmd_buffer_size(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    uint8_t data[7];

    stw_le_p(data, ACL_LEN);
    data[2] = SCO_LEN;
    stw_le_p(data + 3, NUM_PACKETS);
    stw_le_p(data + 5, NUM_PACKETS);
    command_complete(s, op, 0, data, sizeof(data));
}

static void cmd_address(WcnBtState *s, uint16_t op, const uint8_t *param,
                        size_t len)
{
    command_complete(s, op, 0, s->address, sizeof(s->address));
}

static void cmd_codecs(WcnBtState *s, uint16_t op, const uint8_t *param,
                       size_t len)
{
    /* CVSD, transparent and mSBC; none of the vendor */
    const uint8_t data[] = { 3, 0x02, 0x03, 0x05, 0 };

    command_complete(s, op, 0, data, sizeof(data));
}

static void cmd_le_event_mask(WcnBtState *s, uint16_t op, const uint8_t *param,
                              size_t len)
{
    memcpy(s->le_event_mask, param, MIN(len, sizeof(s->le_event_mask)));
    command_complete(s, op, 0, NULL, 0);
}

static void cmd_le_read(WcnBtState *s, uint16_t op, const uint8_t *param,
                        size_t len)
{
    uint8_t data[8] = {};
    unsigned size = 1;

    switch (op) {
    case 0x2002:        /* buffers */
        stw_le_p(data, LE_LEN);
        data[2] = NUM_PACKETS;
        size = 3;
        break;
    case 0x2003:        /* features */
        stq_le_p(data, LE_FEATURES);
        size = 8;
        break;
    case 0x2007:        /* power for advertising */
    case 0x2036:        /* likewise, the reply to its parameters */
        data[0] = TX_POWER;
        break;
    case 0x200f:        /* entries in the list of devices to accept */
    case 0x202a:        /* entries in the list of private addresses */
        data[0] = LIST_SIZE;
        break;
    case 0x201c:        /* what it can do at the same time: anything */
        stq_le_p(data, 0x000003ffffffffff);
        size = 8;
        break;
    case 0x202f:        /* data length */
        stw_le_p(data, LE_LEN);
        stw_le_p(data + 2, 2120);
        stw_le_p(data + 4, LE_LEN);
        stw_le_p(data + 6, 2120);
        size = 8;
        break;
    case 0x203a:        /* bytes in an advertisement */
        stw_le_p(data, 1650);
        size = 2;
        break;
    case 0x203b:        /* number of advertisements */
        data[0] = 16;
        break;
    case 0x204b:        /* range of the power */
        data[0] = -20;
        data[1] = TX_POWER;
        size = 2;
        break;
    default:
        g_assert_not_reached();
    }
    command_complete(s, op, 0, data, size);
}

/* Tries until it is cancelled */
static void cmd_le_connect(WcnBtState *s, uint16_t op, const uint8_t *param,
                           size_t len)
{
    command_status(s, op, s->le_connecting ? ERR_DISALLOWED : 0);
    s->le_connecting = true;
}

static void cmd_le_connect_cancel(WcnBtState *s, uint16_t op,
                                  const uint8_t *param, size_t len)
{
    bool v2 = s->le_event_mask[1] & BIT(LE_EV_CONNECTION_V2 - 1 - 8);
    uint8_t data[31] = {
        v2 ? LE_EV_CONNECTION_V2 : LE_EV_CONNECTION, ERR_NO_CONNECTION,
    };

    command_complete(s, op, s->le_connecting ? 0 : ERR_DISALLOWED, NULL, 0);
    if (s->le_connecting) {
        s->le_connecting = false;
        send_event(s, EV_LE, data, v2 ? sizeof(data) : 19);
    }
}

/* Numbers have their least significant byte first, unlike in AES */
static void cmd_le_encrypt(WcnBtState *s, uint16_t op, const uint8_t *param,
                           size_t len)
{
    g_autoptr(QCryptoCipher) cipher = NULL;
    uint8_t key[16], data[16], result[16];

    if (len != 32) {
        command_complete(s, op, ERR_INVALID_PARAMETERS, NULL, 0);
        return;
    }
    for (unsigned i = 0; i < 16; i++) {
        key[i] = param[15 - i];
        data[i] = param[31 - i];
    }
    cipher = qcrypto_cipher_new(QCRYPTO_CIPHER_ALGO_AES_128,
                                QCRYPTO_CIPHER_MODE_ECB, key, sizeof(key),
                                &error_abort);
    qcrypto_cipher_encrypt(cipher, data, result, sizeof(data), &error_abort);
    for (unsigned i = 0; i < 8; i++) {
        uint8_t t = result[i];

        result[i] = result[15 - i];
        result[15 - i] = t;
    }
    command_complete(s, op, 0, result, sizeof(result));
}

static void cmd_le_random(WcnBtState *s, uint16_t op, const uint8_t *param,
                          size_t len)
{
    uint8_t data[8];

    qemu_guest_getrandom_nofail(data, sizeof(data));
    command_complete(s, op, 0, data, sizeof(data));
}

#define NO_BIT 0xff

static const Command commands[] = {
    /* Links */
    { 0x0401, 0, 0, CALL, cmd_inquiry },
    { 0x0402, 0, 1, CALL, cmd_inquiry_cancel },
    { 0x0405, 0, 4, CALL, cmd_page },           /* connect */
    { 0x0406, 0, 5, NO_LINK_STATUS },           /* disconnect */
    { 0x0408, 0, 7, CALL, cmd_page_cancel },
    { 0x0409, 1, 0, NO_LINK_STATUS },           /* accept */
    { 0x040a, 1, 1, NO_LINK_STATUS },           /* reject */
    { 0x040b, 1, 2, NO_LINK_ADDRESS },          /* link key */
    { 0x040c, 1, 3, NO_LINK_ADDRESS },
    { 0x040d, 1, 4, NO_LINK_ADDRESS },          /* PIN */
    { 0x040e, 1, 5, NO_LINK_ADDRESS },
    { 0x040f, 1, 6, NO_LINK_STATUS },           /* packet types */
    { 0x0411, 1, 7, NO_LINK_STATUS },           /* authenticate */
    { 0x0413, 2, 0, NO_LINK_STATUS },           /* encrypt */
    { 0x0419, 2, 3, CALL, cmd_page },           /* remote name */
    { 0x041a, 2, 4, CALL, cmd_page_cancel },
    { 0x041b, 2, 5, NO_LINK_STATUS },           /* remote features */
    { 0x041c, 2, 6, NO_LINK_STATUS },
    { 0x041d, 2, 7, NO_LINK_STATUS },           /* remote version */
    { 0x041f, 3, 0, NO_LINK_STATUS },           /* clock offset */
    { 0x0428, 16, 3, NO_LINK_STATUS },          /* synchronous connection */
    { 0x0429, 16, 4, NO_LINK_STATUS },
    { 0x042a, 16, 5, NO_LINK_STATUS },
    { 0x042b, 18, 7, NO_LINK_ADDRESS },         /* simple pairing */
    { 0x042c, 19, 0, NO_LINK_ADDRESS },
    { 0x042d, 19, 1, NO_LINK_ADDRESS },
    { 0x042e, 19, 2, NO_LINK_ADDRESS },
    { 0x042f, 19, 3, NO_LINK_ADDRESS },
    { 0x0430, 19, 4, NO_LINK_ADDRESS },
    { 0x0433, 19, 7, NO_LINK_ADDRESS },
    { 0x0434, 20, 3, NO_LINK_ADDRESS },
    { 0x043d, 29, 3, NO_LINK_STATUS },
    { 0x043e, 29, 4, NO_LINK_STATUS },
    /* Link policy */
    { 0x0801, 4, 1, NO_LINK_STATUS },           /* hold */
    { 0x0803, 4, 2, NO_LINK_STATUS },           /* sniff */
    { 0x0804, 4, 3, NO_LINK_STATUS },
    { 0x0807, 4, 6, NO_LINK_STATUS },           /* quality of service */
    { 0x0809, 4, 7, NO_LINK_HANDLE },           /* role */
    { 0x080b, 5, 0, NO_LINK_STATUS },
    { 0x080c, 5, 1, NO_LINK_HANDLE },           /* policy */
    { 0x080d, 5, 2, NO_LINK_HANDLE },
    { 0x0811, 17, 4, NO_LINK_HANDLE },          /* sniff subrating */
    /* Controller */
    { 0x0c01, 5, 6, SUCCEED },                  /* event mask */
    { 0x0c03, 5, 7, CALL, cmd_reset },
    { 0x0c05, 6, 0, SUCCEED },                  /* event filter */
    { 0x0c08, 6, 1, NO_LINK_HANDLE },           /* flush */
    { 0x0c0d, 6, 5, CALL, cmd_stored_keys },
    { 0x0c12, 6, 7, CALL, cmd_stored_keys },
    { 0x0c27, 9, 4, NO_LINK_HANDLE },           /* flush timeout */
    { 0x0c28, 9, 5, NO_LINK_HANDLE },
    { 0x0c2d, 10, 2, NO_LINK_HANDLE },          /* transmit power */
    { 0x0c31, 10, 5, SUCCEED },                 /* flow control */
    { 0x0c33, 10, 6, SUCCEED },                 /* buffers of the host */
    { 0x0c36, 11, 0, NO_LINK_HANDLE },          /* supervision timeout */
    { 0x0c37, 11, 1, NO_LINK_HANDLE },
    { 0x0c38, 11, 2, CALL, cmd_read_iacs },
    { 0x0c39, 11, 3, CALL, cmd_read_iacs },
    { 0x0c3a, 11, 4, SUCCEED },
    { 0x0c3f, 12, 1, SUCCEED },                 /* channels */
    { 0x0c57, 17, 7, CALL, cmd_local_oob },
    { 0x0c5f, 19, 6, NO_LINK_STATUS },          /* enhanced flush */
    { 0x0c63, 22, 2, SUCCEED },                 /* event mask */
    { 0x0c7b, 32, 4, NO_LINK_HANDLE },          /* payload timeout */
    { 0x0c7c, 32, 5, NO_LINK_HANDLE },
    /* Information and status */
    { 0x1001, 14, 3, CALL, cmd_version },
    { 0x1002, NO_BIT, 0, CALL, cmd_supported },
    { 0x1003, 14, 5, CALL, cmd_features },
    { 0x1004, 14, 6, CALL, cmd_extended_features },
    { 0x1005, 14, 7, CALL, cmd_buffer_size },
    { 0x1009, 15, 1, CALL, cmd_address },
    { 0x100b, 29, 5, CALL, cmd_codecs },
    { 0x1401, 15, 2, NO_LINK_HANDLE },          /* failed contacts */
    { 0x1402, 15, 3, NO_LINK_HANDLE },
    { 0x1403, 15, 4, NO_LINK_HANDLE },          /* quality */
    { 0x1405, 15, 5, NO_LINK_HANDLE },          /* signal strength */
    { 0x1406, 15, 6, NO_LINK_HANDLE },          /* channels */
    { 0x1408, 20, 4, NO_LINK_HANDLE },          /* size of the key */
    /* Low energy */
    { 0x2001, 25, 0, CALL, cmd_le_event_mask },
    { 0x2002, 25, 1, CALL, cmd_le_read },
    { 0x2003, 25, 2, CALL, cmd_le_read },
    { 0x2005, 25, 4, SUCCEED },                 /* random address */
    { 0x2006, 25, 5, SUCCEED },                 /* advertise */
    { 0x2007, 25, 6, CALL, cmd_le_read },
    { 0x2008, 25, 7, SUCCEED },
    { 0x2009, 26, 0, SUCCEED },
    { 0x200a, 26, 1, SUCCEED },
    { 0x200b, 26, 2, SUCCEED },                 /* scan */
    { 0x200c, 26, 3, SUCCEED },
    { 0x200d, 26, 4, CALL, cmd_le_connect },
    { 0x200e, 26, 5, CALL, cmd_le_connect_cancel },
    { 0x200f, 26, 6, CALL, cmd_le_read },
    { 0x2010, 26, 7, SUCCEED },                 /* devices to accept */
    { 0x2011, 27, 0, SUCCEED },
    { 0x2012, 27, 1, SUCCEED },
    { 0x2013, 27, 2, NO_LINK_STATUS },          /* connection parameters */
    { 0x2014, 27, 3, SUCCEED },                 /* channels */
    { 0x2015, 27, 4, NO_LINK_HANDLE },
    { 0x2016, 27, 5, NO_LINK_STATUS },          /* remote features */
    { 0x2017, 27, 6, CALL, cmd_le_encrypt },
    { 0x2018, 27, 7, CALL, cmd_le_random },
    { 0x2019, 28, 0, NO_LINK_STATUS },          /* encryption */
    { 0x201a, 28, 1, NO_LINK_HANDLE },
    { 0x201b, 28, 2, NO_LINK_HANDLE },
    { 0x201c, 28, 3, CALL, cmd_le_read },
    { 0x2020, 33, 4, NO_LINK_HANDLE },          /* connection parameters */
    { 0x2021, 33, 5, NO_LINK_HANDLE },
    { 0x2022, 33, 6, NO_LINK_HANDLE },          /* data length */
    { 0x2027, 34, 3, SUCCEED },                 /* private addresses */
    { 0x2028, 34, 4, SUCCEED },
    { 0x2029, 34, 5, SUCCEED },
    { 0x202a, 34, 6, CALL, cmd_le_read },
    { 0x202d, 35, 1, SUCCEED },
    { 0x202e, 35, 2, SUCCEED },
    { 0x202f, 35, 3, CALL, cmd_le_read },
    { 0x2030, 35, 4, NO_LINK_HANDLE },          /* PHY */
    { 0x2031, 35, 5, SUCCEED },
    { 0x2032, 35, 6, NO_LINK_STATUS },
    { 0x2035, 36, 1, SUCCEED },                 /* extended advertising */
    { 0x2036, 36, 2, CALL, cmd_le_read },
    { 0x2037, 36, 3, SUCCEED },
    { 0x2038, 36, 4, SUCCEED },
    { 0x2039, 36, 5, SUCCEED },
    { 0x203a, 36, 6, CALL, cmd_le_read },
    { 0x203b, 36, 7, CALL, cmd_le_read },
    { 0x203c, 37, 0, SUCCEED },
    { 0x203d, 37, 1, SUCCEED },
    { 0x2041, 37, 5, SUCCEED },                 /* extended scan */
    { 0x2042, 37, 6, SUCCEED },
    { 0x2043, 37, 7, CALL, cmd_le_connect },
    { 0x204b, 38, 7, CALL, cmd_le_read },
    { 0x204e, 39, 2, SUCCEED },                 /* privacy mode */
};

static void cmd_supported(WcnBtState *s, uint16_t op, const uint8_t *param,
                          size_t len)
{
    uint8_t data[64] = {};

    for (unsigned i = 0; i < ARRAY_SIZE(commands); i++) {
        if (commands[i].octet != NO_BIT) {
            data[commands[i].octet] |= BIT(commands[i].bit);
        }
    }
    for (unsigned i = 0; i < ARRAY_SIZE(settings); i++) {
        unsigned read = settings[i].octet * 8 + settings[i].bit;
        /* Usually the one to write is next. The name has it the other way. */
        unsigned write = i == SETTING_NAME ? read - 1 : read + 1;

        data[read / 8] |= BIT(read % 8);
        data[write / 8] |= BIT(write % 8);
    }
    command_complete(s, op, 0, data, sizeof(data));
}

static void reset_controller(WcnBtState *s)
{
    for (unsigned i = 0; i < ARRAY_SIZE(settings); i++) {
        uint8_t *value = setting(s, i);

        memset(value, 0, settings[i].size);
        memcpy(value, settings[i].value, MIN(settings[i].size, 4));
    }
    stq_le_p(s->le_event_mask, 0x1f);
    timer_del(&s->inquiry_timer);
    timer_del(&s->page_timer);
    s->le_connecting = false;
}

static void cmd_reset(WcnBtState *s, uint16_t op, const uint8_t *param,
                      size_t len)
{
    reset_controller(s);
    /* This also makes it use the configuration */
    if (s->ibs_configured && !s->ibs) {
        s->ibs = true;
        s->awake = true;
    }
    if (qemu_chr_fe_backend_connected(&s->hci)) {
        /* From now on, the other controller is the radio */
        const uint8_t packet[] = { PKT_COMMAND, op, op >> 8, 0 };

        s->remote = true;
        s->hci_rx_len = 0;
        trace_wcn7850_bt_remote("host", PKT_COMMAND, sizeof(packet), op);
        qemu_chr_fe_write_all(&s->hci, packet, sizeof(packet));
        qemu_chr_fe_accept_input(&s->hci);
        return;
    }
    command_complete(s, op, 0, NULL, 0);
}

/*
 * Vendor commands: the files for the chip
 */

#define FILE_FIRMWARE           1
#define FILE_CONFIGURATION      2
/* In the header of the firmware: which replies the host wants */
#define FIRMWARE_REPLIES        14
#define   REPLIES_NONE          3
#define FIRMWARE_VERSION        20

#define TAG_HEADER              12
#define TAG_ADDRESS             2
#define TAG_SLEEP               27
#define   SLEEP_IN_BAND         BIT(0)  /* in the second byte */

/* The configuration is a list of tags: number, length, 8 bytes, value */
static void receive_configuration(WcnBtState *s, uint8_t value)
{
    uint16_t len;

    if (s->tag_pos < sizeof(s->tag)) {
        s->tag[s->tag_pos] = value;
    }
    s->tag_pos++;
    len = lduw_le_p(s->tag + 2);
    if (s->tag_pos < TAG_HEADER || s->tag_pos < TAG_HEADER + len) {
        return;
    }
    switch (lduw_le_p(s->tag)) {
    case TAG_ADDRESS:
        if (len == ETH_ALEN) {
            memcpy(s->address, s->tag + TAG_HEADER, ETH_ALEN);
        }
        break;
    case TAG_SLEEP:
        s->ibs_configured = len > 1 &&
                            (s->tag[TAG_HEADER + 1] & SLEEP_IN_BAND);
        break;
    }
    s->tag_pos = 0;
}

/* Returns whether this part needs a reply */
static bool receive_file(WcnBtState *s, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (s->file_pos < HEADER_SIZE) {
            s->header[s->file_pos] = data[i];
        }
        s->file_pos++;
        if (s->file_pos == 4) {
            s->file_size = 4 + extract32(ldl_le_p(s->header), 8, 24);
            s->tag_pos = 0;
            s->quiet = false;
        }
        if (s->file_pos > 4 && s->header[0] == FILE_CONFIGURATION) {
            receive_configuration(s, data[i]);
        }
    }
    if (s->file_pos >= HEADER_SIZE && s->header[0] == FILE_FIRMWARE) {
        s->quiet = s->header[FIRMWARE_REPLIES] == REPLIES_NONE;
    }
    if (s->file_pos < s->file_size) {
        return !s->quiet;
    }
    trace_wcn7850_bt_file(s->header[0], s->file_size);
    if (s->header[0] == FILE_FIRMWARE) {
        s->patch_version = lduw_le_p(s->header + FIRMWARE_VERSION);
    }
    s->file_pos = 0;
    return true;
}

static void vendor_download(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    enum {
        VERSION = 0x19, SEND_FILE = 0x1e, BUILD = 0x20, BOARD = 0x23,
        CONFIGURE = 0x28,
    };
    uint8_t data[40] = { len ? param[0] : 0 };

    switch (data[0]) {
    case VERSION:
        data[1] = 12;
        stl_le_p(data + 2, PRODUCT_ID);
        stw_le_p(data + 6, s->patch_version);
        stw_le_p(data + 8, ROM_VERSION);
        stl_le_p(data + 10, SOC_ID);
        command_complete(s, op, 0, data, 14);
        break;
    case SEND_FILE:
        if (len < 2 || len < 2 + param[1]) {
            command_complete(s, op, ERR_INVALID_PARAMETERS, data, 1);
        } else if (receive_file(s, param + 2, param[1])) {
            command_complete(s, op, 0, data, 1);
        }
        break;
    case BUILD:
        data[1] = snprintf((char *)data + 2, sizeof(data) - 2,
                           "BTFW.HAMILTON.2.0.0-%05u", s->patch_version);
        command_complete(s, op, 0, data, 2 + data[1]);
        break;
    case BOARD:
        /* Not programmed: the host takes the default configuration */
        data[1] = 2;
        command_complete(s, op, 0, data, 4);
        break;
    case CONFIGURE:
        command_complete(s, op, 0, data, 1);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850-bt: function 0x%x\n", data[0]);
        command_complete(s, op, ERR_UNKNOWN_COMMAND, data, 1);
        break;
    }
}

static void vendor_command(WcnBtState *s, uint16_t op, const uint8_t *param,
                           size_t len)
{
    uint8_t data[12] = { len ? param[0] : 0 };

    switch (op) {
    case 0xfc00:
        vendor_download(s, op, param, len);
        break;
    case 0xfc08:        /* it will be turned off */
        command_complete(s, op, 0, NULL, 0);
        break;
    case 0xfc09:        /* fuses: nothing is programmed */
        data[1] = len > 1 ? param[1] : 0;
        data[2] = 0;
        command_complete(s, op, 0, data, 3);
        break;
    case 0xfc0b:        /* change the configuration */
        if (len == 3 + ETH_ALEN && param[0] == 1 && param[1] == TAG_ADDRESS) {
            memcpy(s->address, param + 3, ETH_ALEN);
        }
        command_complete(s, op, 0, data, 1);
        break;
    case 0xfc14:
        if (len == ETH_ALEN) {
            memcpy(s->address, param, ETH_ALEN);
        }
        command_complete(s, op, 0, NULL, 0);
        break;
    case 0xfc17:        /* messages for debugging */
        command_complete(s, op, 0, data, 1);
        break;
    case 0xfc1d:        /* optional functions: none */
        stw_le_p(data, PRODUCT_ID);
        stw_le_p(data + 2, 1);
        command_complete(s, op, 0, data, sizeof(data));
        break;
    case 0xfc48:        /* speed of the UART; 1 means success here */
        command_complete(s, op, 1, NULL, 0);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850-bt: vendor command 0x%04x\n", op);
        command_complete(s, op, ERR_UNKNOWN_COMMAND, NULL, 0);
        break;
    }
}

static void receive_command(WcnBtState *s, uint16_t op, const uint8_t *param,
                            size_t len)
{
    uint8_t reply[ETH_ALEN] = {};

    trace_wcn7850_bt_command(op, len);
    if (op >> 10 == 0x3f) {
        vendor_command(s, op, param, len);
        return;
    }
    if (op == 0x0c35) {
        return;         /* the host has free buffers: without a reply */
    }
    if (setting_command(s, op, param, len)) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(commands); i++) {
        if (commands[i].op != op) {
            continue;
        }
        memcpy(reply, param, MIN(len, sizeof(reply)));
        switch (commands[i].kind) {
        case SUCCEED:
            command_complete(s, op, 0, NULL, 0);
            break;
        case NO_LINK_STATUS:
            command_status(s, op, ERR_NO_CONNECTION);
            break;
        case NO_LINK_HANDLE:
            command_complete(s, op, ERR_NO_CONNECTION, reply, 2);
            break;
        case NO_LINK_ADDRESS:
            command_complete(s, op, ERR_NO_CONNECTION, reply, ETH_ALEN);
            break;
        case CALL:
            commands[i].call(s, op, param, len);
            break;
        }
        return;
    }
    qemu_log_mask(LOG_UNIMP, "wcn7850-bt: command 0x%04x\n", op);
    command_complete(s, op, ERR_UNKNOWN_COMMAND, NULL, 0);
}

/* Whether the command in the buffer stays with this model, with a radio */
static bool local_command(WcnBtState *s)
{
    uint16_t op = lduw_le_p(s->rx + 1);

    return s->rx[0] == PKT_COMMAND &&
           (op >> 10 == 0x3f || op == settings[SETTING_RF_PATH].read ||
            op == settings[SETTING_RF_PATH].write);
}

/* How long a packet is, as far as that is known already */
static size_t packet_size(const uint8_t *packet, size_t len)
{
    switch (packet[0]) {
    case PKT_COMMAND:
    case PKT_SCO:
        return len < 4 ? 4 : 4 + packet[3];
    case PKT_EVENT:
        return len < 3 ? 3 : 3 + packet[2];
    case PKT_ACL:
        return len < 5 ? 5 : 5 + lduw_le_p(packet + 3);
    case PKT_ISO:
        return len < 5 ? 5 : 5 + (lduw_le_p(packet + 3) & 0x3fff);
    }
    return 1;
}

static void receive_byte(WcnBtState *s, uint8_t value)
{
    if (s->rx_len == 0 && value >= IBS_WAKE_ACK) {
        receive_sleep_byte(s, value);
        return;
    }
    if (s->rx_len < RX_SIZE) {
        s->rx[s->rx_len] = value;
    }
    s->rx_len++;
    if (s->rx_len < packet_size(s->rx, s->rx_len)) {
        return;
    }
    if (s->rx_len > RX_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850-bt: packet too long\n");
    } else if (s->remote && !local_command(s)) {
        trace_wcn7850_bt_remote("host", s->rx[0], s->rx_len,
                                lduw_le_p(s->rx + 1));
        qemu_chr_fe_write_all(&s->hci, s->rx, s->rx_len);
    } else if (s->rx[0] == PKT_COMMAND) {
        receive_command(s, lduw_le_p(s->rx + 1), s->rx + 4, s->rx[3]);
    } else {
        /* Data for a connection, but there is none */
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850-bt: packet of type 0x%x\n",
                      s->rx[0]);
    }
    s->rx_len = 0;
}

/*
 * The other controller
 */

static int hci_can_read(void *opaque)
{
    WcnBtState *s = opaque;
    uint32_t space = MIN(fifo8_num_free(&s->out), fifo8_num_free(&s->waiting));

    /* Room for a whole packet, so that none is cut */
    if (!s->remote || space < RX_SIZE) {
        return 0;
    }
    return RX_SIZE - s->hci_rx_len;
}

static void hci_read(void *opaque, const uint8_t *buf, int size)
{
    WcnBtState *s = opaque;

    for (int i = 0; i < size; i++) {
        if (s->hci_rx_len == 0 &&
            (buf[i] < PKT_COMMAND || buf[i] > PKT_ISO)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "wcn7850-bt: packet of type 0x%x from \"hci\"\n",
                          buf[i]);
            continue;
        }
        s->hci_rx[s->hci_rx_len++] = buf[i];
        if (s->hci_rx_len < packet_size(s->hci_rx, s->hci_rx_len)) {
            if (s->hci_rx_len == RX_SIZE) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "wcn7850-bt: packet too long from \"hci\"\n");
                s->hci_rx_len = 0;
            }
            continue;
        }
        trace_wcn7850_bt_remote("controller", s->hci_rx[0], s->hci_rx_len,
                                lduw_le_p(s->hci_rx + 1));
        if (s->enabled && s->remote) {
            send_packet(s, s->hci_rx, s->hci_rx_len);
        }
        s->hci_rx_len = 0;
    }
}

static void hci_event(void *opaque, QEMUChrEvent event)
{
    WcnBtState *s = opaque;

    if (event == CHR_EVENT_CLOSED && s->remote) {
        qemu_log_mask(LOG_UNIMP,
                      "wcn7850-bt: the other controller is gone\n");
    }
}

/*
 * The device
 */

static void wcn7850_bt_reset_hold(Object *obj, ResetType type)
{
    WcnBtState *s = WCN7850_BT(obj);

    s->rx_len = 0;
    fifo8_reset(&s->out);
    fifo8_reset(&s->waiting);
    s->ibs = false;
    s->ibs_configured = false;
    s->awake = false;
    s->waking = false;
    s->file_pos = 0;
    s->file_size = 0;
    s->quiet = false;
    s->patch_version = 0;
    s->tag_pos = 0;
    memset(s->address, 0, sizeof(s->address));
    s->remote = false;
    s->hci_rx_len = 0;
    timer_del(&s->out_timer);
    timer_del(&s->sleep_timer);
    reset_controller(s);
}

static void wcn7850_bt_reset_exit(Object *obj, ResetType type)
{
    qemu_set_irq(WCN7850_BT(obj)->tx_line, 1);
}

static void wcn7850_bt_enable(void *opaque, int n, int level)
{
    WcnBtState *s = opaque;

    if (level != s->enabled) {
        trace_wcn7850_bt_enable(level);
        s->enabled = level;
        device_cold_reset(DEVICE(s));
    }
}

static void wcn7850_bt_init(Object *obj)
{
    WcnBtState *s = WCN7850_BT(obj);

    fifo8_create(&s->out, OUT_SIZE);
    fifo8_create(&s->waiting, OUT_SIZE);
    timer_init_us(&s->out_timer, QEMU_CLOCK_VIRTUAL, flush_output, s);
    timer_init_ms(&s->sleep_timer, QEMU_CLOCK_VIRTUAL, sleep_timer, s);
    timer_init_ms(&s->inquiry_timer, QEMU_CLOCK_VIRTUAL, inquiry_timer, s);
    timer_init_ms(&s->page_timer, QEMU_CLOCK_VIRTUAL, page_timer, s);
    qdev_init_gpio_in_named(DEVICE(obj), wcn7850_bt_enable, "enable", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->tx_line, "tx", 1);
}

static void wcn7850_bt_realize(DeviceState *dev, Error **errp)
{
    WcnBtState *s = WCN7850_BT(dev);

    qemu_chr_fe_set_handlers(&s->hci, hci_can_read, hci_read, hci_event,
                             NULL, s, NULL, true);
}

static void wcn7850_bt_finalize(Object *obj)
{
    WcnBtState *s = WCN7850_BT(obj);

    timer_del(&s->out_timer);
    timer_del(&s->sleep_timer);
    timer_del(&s->inquiry_timer);
    timer_del(&s->page_timer);
    fifo8_destroy(&s->out);
    fifo8_destroy(&s->waiting);
}

static int wcn7850_bt_post_load(void *opaque, int version_id)
{
    WcnBtState *s = opaque;

    if (s->rx_len > 5 + UINT16_MAX || s->hci_rx_len >= RX_SIZE) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_wcn7850_bt = {
    .name = TYPE_WCN7850_BT,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = wcn7850_bt_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(enabled, WcnBtState),
        VMSTATE_UINT8_ARRAY(rx, WcnBtState, RX_SIZE),
        VMSTATE_UINT32(rx_len, WcnBtState),
        VMSTATE_FIFO8(out, WcnBtState),
        VMSTATE_FIFO8(waiting, WcnBtState),
        VMSTATE_TIMER(out_timer, WcnBtState),
        VMSTATE_BOOL(ibs, WcnBtState),
        VMSTATE_BOOL(ibs_configured, WcnBtState),
        VMSTATE_BOOL(awake, WcnBtState),
        VMSTATE_BOOL(waking, WcnBtState),
        VMSTATE_TIMER(sleep_timer, WcnBtState),
        VMSTATE_UINT8_ARRAY(header, WcnBtState, HEADER_SIZE),
        VMSTATE_UINT32(file_pos, WcnBtState),
        VMSTATE_UINT32(file_size, WcnBtState),
        VMSTATE_BOOL(quiet, WcnBtState),
        VMSTATE_UINT32(patch_version, WcnBtState),
        VMSTATE_UINT8_ARRAY(tag, WcnBtState, 12 + ETH_ALEN),
        VMSTATE_UINT32(tag_pos, WcnBtState),
        VMSTATE_UINT8_ARRAY(address, WcnBtState, ETH_ALEN),
        VMSTATE_UINT8_ARRAY(settings, WcnBtState, SETTINGS_SIZE),
        VMSTATE_UINT8_ARRAY(le_event_mask, WcnBtState, 8),
        VMSTATE_TIMER(inquiry_timer, WcnBtState),
        VMSTATE_TIMER(page_timer, WcnBtState),
        VMSTATE_UINT16(page_command, WcnBtState),
        VMSTATE_UINT8_ARRAY(page_address, WcnBtState, ETH_ALEN),
        VMSTATE_BOOL(le_connecting, WcnBtState),
        VMSTATE_BOOL(remote, WcnBtState),
        VMSTATE_UINT8_ARRAY(hci_rx, WcnBtState, RX_SIZE),
        VMSTATE_UINT32(hci_rx_len, WcnBtState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property wcn7850_bt_properties[] = {
    DEFINE_PROP_CHR("hci", WcnBtState, hci),
};

static void wcn7850_bt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = wcn7850_bt_reset_hold;
    rc->phases.exit = wcn7850_bt_reset_exit;
    dc->realize = wcn7850_bt_realize;
    dc->vmsd = &vmstate_wcn7850_bt;
    device_class_set_props(dc, wcn7850_bt_properties);
    dc->desc = "Qualcomm WCN7850 wireless chip: Bluetooth";
    dc->user_creatable = false;
}

/*
 * The side of the UART
 */

static int bt_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    WcnBtState *s = CHARDEV_WCN7850_BT(chr)->bt;

    for (int i = 0; s && s->enabled && i < len; i++) {
        receive_byte(s, buf[i]);
    }
    return len;
}

static void bt_chr_accept_input(Chardev *chr)
{
    WcnBtState *s = CHARDEV_WCN7850_BT(chr)->bt;

    if (s && !timer_pending(&s->out_timer)) {
        flush_output(s);
    }
}

static bool bt_chr_open(Chardev *chr, ChardevBackend *backend, Error **errp)
{
    return true;
}

static void bt_chr_class_init(ObjectClass *klass, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(klass);

    cc->internal = true;
    cc->chr_open = bt_chr_open;
    cc->chr_write = bt_chr_write;
    cc->chr_accept_input = bt_chr_accept_input;
}

DeviceState *wcn7850_bt_create(Object *parent, Chardev **chr)
{
    DeviceState *dev = qdev_new(TYPE_WCN7850_BT);
    WcnBtState *s = WCN7850_BT(dev);

    object_property_add_child(parent, "bluetooth", OBJECT(dev));
    *chr = qemu_chardev_new("bluetooth", TYPE_CHARDEV_WCN7850_BT, NULL, NULL,
                            &error_fatal);
    s->chr = CHARDEV_WCN7850_BT(*chr);
    s->chr->bt = s;
    return dev;
}

static const TypeInfo wcn7850_bt_types[] = {
    {
        .name = TYPE_WCN7850_BT,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(WcnBtState),
        .instance_init = wcn7850_bt_init,
        .instance_finalize = wcn7850_bt_finalize,
        .class_init = wcn7850_bt_class_init,
    },
    {
        .name = TYPE_CHARDEV_WCN7850_BT,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(WcnBtChardev),
        .class_init = bt_chr_class_init,
    },
};
DEFINE_TYPES(wcn7850_bt_types)
