/*
 * Qualcomm WCN7850 wireless chip: the access point in its surroundings
 *
 * There is no radio. Instead, one access point with an open network is always
 * near. It connects to the network backend of the device.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* IEEE 802.11 frames: the first byte has the type and subtype */
enum {
    FRAME_ASSOC_REQUEST = 0x00,
    FRAME_ASSOC_RESPONSE = 0x10,
    FRAME_REASSOC_REQUEST = 0x20,
    FRAME_REASSOC_RESPONSE = 0x30,
    FRAME_PROBE_REQUEST = 0x40,
    FRAME_PROBE_RESPONSE = 0x50,
    FRAME_BEACON = 0x80,
    FRAME_DISASSOC = 0xa0,
    FRAME_AUTH = 0xb0,
    FRAME_DEAUTH = 0xc0,
};

#define MGMT_HEADER             24
#define CAPABILITY_ESS          BIT(0)
#define CAPABILITY_SHORT_SLOT   BIT(10)
#define BEACON_INTERVAL         100     /* units of 1024 us */
#define ASSOCIATION_ID          0xc001

enum { IE_SSID = 0, IE_RATES = 1, IE_DS = 3, IE_EXT_RATES = 50 };

const uint8_t wcn7850_ap_bssid[ETH_ALEN] = {
    0x52, 0x54, 0x00, 0xa9, 0x00, 0x01,
};

static void put16(GByteArray *a, uint16_t value)
{
    value = cpu_to_le16(value);
    g_byte_array_append(a, (uint8_t *)&value, sizeof(value));
}

static void put_ie(GByteArray *a, uint8_t id, const void *data, uint8_t len)
{
    g_byte_array_append(a, &id, 1);
    g_byte_array_append(a, &len, 1);
    g_byte_array_append(a, data, len);
}

static GByteArray *new_frame(WcnState *s, uint8_t type, const uint8_t *dest)
{
    GByteArray *a = g_byte_array_new();

    put16(a, type);
    put16(a, 0);
    g_byte_array_append(a, dest, ETH_ALEN);
    g_byte_array_append(a, wcn7850_ap_bssid, ETH_ALEN);
    g_byte_array_append(a, wcn7850_ap_bssid, ETH_ALEN);
    put16(a, s->ap_sequence++ << 4);
    return a;
}

static void send_frame(WcnState *s, GByteArray *a)
{
    wcn7850_wmi_rx_frame(s, WCN7850_AP_FREQ, a->data, a->len);
    g_byte_array_free(a, true);
}

static void put_rates(GByteArray *a)
{
    /* units of 500 kbit/s; the highest bit marks those all must support */
    static const uint8_t rates[] = {
        0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36,
    };
    static const uint8_t more[] = { 48, 72, 96, 108 };

    put_ie(a, IE_RATES, rates, sizeof(rates));
    put_ie(a, IE_EXT_RATES, more, sizeof(more));
}

static void send_probe_response(WcnState *s, uint8_t type, const uint8_t *dest)
{
    GByteArray *a = new_frame(s, type, dest);
    uint64_t tsf = cpu_to_le64(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));

    g_byte_array_append(a, (uint8_t *)&tsf, sizeof(tsf));
    put16(a, BEACON_INTERVAL);
    put16(a, CAPABILITY_ESS | CAPABILITY_SHORT_SLOT);
    put_ie(a, IE_SSID, s->ssid, strlen(s->ssid));
    put_rates(a);
    put_ie(a, IE_DS, &(uint8_t) { WCN7850_AP_CHANNEL }, 1);
    send_frame(s, a);
}

void wcn7850_ap_beacon(WcnState *s)
{
    static const uint8_t broadcast[ETH_ALEN] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    };

    send_probe_response(s, FRAME_BEACON, broadcast);
}

void wcn7850_ap_receive(WcnState *s, const uint8_t *frame, size_t len)
{
    const uint8_t *sender = frame + 10;
    GByteArray *a;

    if (len < MGMT_HEADER) {
        return;
    }
    trace_wcn7850_ap_receive(frame[0], len);
    switch (frame[0]) {
    case FRAME_PROBE_REQUEST:
        send_probe_response(s, FRAME_PROBE_RESPONSE, sender);
        break;
    case FRAME_AUTH:
        if (len < MGMT_HEADER + 6) {
            return;
        }
        a = new_frame(s, FRAME_AUTH, sender);
        put16(a, 0);                            /* open system */
        put16(a, 2);                            /* second message */
        /* Success, or unsupported algorithm */
        put16(a, lduw_le_p(frame + MGMT_HEADER) == 0 ? 0 : 13);
        send_frame(s, a);
        break;
    case FRAME_ASSOC_REQUEST:
    case FRAME_REASSOC_REQUEST:
        a = new_frame(s, frame[0] == FRAME_ASSOC_REQUEST ?
                         FRAME_ASSOC_RESPONSE : FRAME_REASSOC_RESPONSE,
                      sender);
        put16(a, CAPABILITY_ESS | CAPABILITY_SHORT_SLOT);
        put16(a, 0);                            /* success */
        put16(a, ASSOCIATION_ID);
        put_rates(a);
        send_frame(s, a);
        break;
    case FRAME_DEAUTH:
    case FRAME_DISASSOC:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: frame of type 0x%02x\n", frame[0]);
        break;
    }
}
