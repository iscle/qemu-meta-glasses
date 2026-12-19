/*
 * Qualcomm WCN7850 wireless chip: host/target communication (HTC)
 *
 * Every message on the copy engines begins with a header which names the
 * service ("endpoint") it is for. The host connects to the services it needs
 * first. Some of them only accept as many messages as the host has credits.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "wcn7850_internal.h"
#include "trace.h"

#define HTC_HEADER              8
#define HTC_FLAG_NEED_CREDITS   BIT(0)  /* from the host */
#define HTC_FLAG_TRAILER        BIT(1)  /* to the host */

enum {
    HTC_MSG_READY = 1,
    HTC_MSG_CONNECT = 2,
    HTC_MSG_CONNECT_RESPONSE = 3,
    HTC_MSG_SETUP_COMPLETE_EX = 5,
    HTC_MSG_SUSPENDED = 6,
};

#define HTC_VERSION_2_1         1
#define HTC_STATUS_OK           0
#define HTC_STATUS_NOT_FOUND    1
#define HTC_STATUS_NO_RESOURCES 3
#define HTC_RECORD_CREDITS      1

#define HTC_CREDITS             20
#define HTC_CREDIT_SIZE         4096
#define HTC_MAX_MESSAGE         4088

/* Where messages of endpoint 0 go to */
#define HTC_CONTROL_CE          2

void wcn7850_htc_send(WcnState *s, unsigned ep, const void *data, size_t len)
{
    g_autofree uint8_t *msg = g_malloc0(HTC_HEADER + len);
    unsigned ce = ep ? s->ep[ep].ce : HTC_CONTROL_CE;

    stl_le_p(msg, ep | len << 16);
    memcpy(msg + HTC_HEADER, data, len);
    wcn7850_ce_send(s, ce, msg, HTC_HEADER + len);
}

int wcn7850_htc_endpoint(WcnState *s, unsigned service)
{
    for (unsigned i = 1; i < WCN7850_ENDPOINTS; i++) {
        if (s->ep[i].service == service) {
            return i;
        }
    }
    return -1;
}

static void return_credits(WcnState *s, unsigned ep, unsigned credits)
{
    uint8_t msg[HTC_HEADER + 8] = {};

    stl_le_p(msg, HTC_FLAG_TRAILER << 8 | 8 << 16);
    msg[4] = 8;                         /* size of the trailer */
    msg[HTC_HEADER] = HTC_RECORD_CREDITS;
    msg[HTC_HEADER + 1] = 4;            /* size of the record */
    msg[HTC_HEADER + 4] = ep;
    msg[HTC_HEADER + 5] = credits;
    wcn7850_ce_send(s, HTC_CONTROL_CE, msg, sizeof(msg));
}

static void connect_service(WcnState *s, unsigned service)
{
    uint8_t msg[12] = {};
    unsigned status = HTC_STATUS_NOT_FOUND;
    unsigned ep = 0;

    for (unsigned i = 0; i < s->num_services; i++) {
        if (s->service[i].service != service ||
            s->service[i].ce >= WCN7850_CES) {
            continue;
        }
        status = HTC_STATUS_NO_RESOURCES;
        for (ep = 1; ep < WCN7850_ENDPOINTS; ep++) {
            if (!s->ep[ep].service || s->ep[ep].service == service) {
                s->ep[ep] = s->service[i];
                status = HTC_STATUS_OK;
                break;
            }
        }
        break;
    }
    trace_wcn7850_htc_connect(service, ep, status);
    stl_le_p(msg, HTC_MSG_CONNECT_RESPONSE | service << 16);
    stl_le_p(msg + 4, status | (status ? 0 : ep) << 8 | HTC_MAX_MESSAGE << 16);
    wcn7850_htc_send(s, 0, msg, sizeof(msg));
}

static void control_message(WcnState *s, const uint8_t *data, size_t len)
{
    switch (lduw_le_p(data)) {
    case HTC_MSG_CONNECT:
        connect_service(s, lduw_le_p(data + 2));
        break;
    case HTC_MSG_SETUP_COMPLETE_EX:
        wcn7850_wmi_start(s);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: HTC message %u\n", lduw_le_p(data));
        break;
    }
}

void wcn7850_htc_receive(WcnState *s, unsigned ce, const uint8_t *data,
                         size_t len)
{
    unsigned ep, flags, size;

    if (len < HTC_HEADER + 4) {
        return;
    }
    ep = data[0];
    flags = data[1];
    size = lduw_le_p(data + 2);
    if (size > len - HTC_HEADER || ep >= WCN7850_ENDPOINTS) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: bad HTC header\n");
        return;
    }
    data += HTC_HEADER;
    if (ep == 0) {
        control_message(s, data, size);
        return;
    }
    switch (s->ep[ep].service) {
    case WCN7850_SERVICE_WMI:
        s->credits_used += DIV_ROUND_UP(size + HTC_HEADER, HTC_CREDIT_SIZE);
        /* Before any reply: the host must have them when the chip suspends */
        if ((flags & HTC_FLAG_NEED_CREDITS) || s->credits_used > 1) {
            return_credits(s, ep, s->credits_used);
            s->credits_used = 0;
        }
        wcn7850_wmi_receive(s, data, size);
        break;
    case WCN7850_SERVICE_HTT:
        wcn7850_htt_receive(s, data, size);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: message for service 0x%x\n",
                      s->ep[ep].service);
        break;
    }
}

void wcn7850_htc_suspended(WcnState *s)
{
    uint8_t msg[4] = { HTC_MSG_SUSPENDED };

    wcn7850_htc_send(s, 0, msg, sizeof(msg));
}

void wcn7850_htc_start(WcnState *s)
{
    uint8_t msg[12] = {};

    memset(s->ep, 0, sizeof(s->ep));
    s->credits_used = 0;
    stl_le_p(msg, HTC_MSG_READY | HTC_CREDITS << 16);
    stl_le_p(msg + 4, HTC_CREDIT_SIZE | WCN7850_ENDPOINTS << 16);
    stl_le_p(msg + 8, HTC_VERSION_2_1);
    wcn7850_htc_send(s, 0, msg, sizeof(msg));
}
