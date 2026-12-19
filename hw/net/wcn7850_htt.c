/*
 * Qualcomm WCN7850 wireless chip: messages about the data path
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* Messages from the host and to it */
enum {
    H2T_VERSION_REQUEST = 0x0,
    H2T_RING_SETUP = 0xb,
    H2T_RX_RING_CONFIG = 0xc,
};
enum {
    T2H_VERSION = 0x0,
    T2H_PEER_UNMAP = 0x1f,
    T2H_PEER_MAP = 0x2b,
};

#define HTT_MAJOR               3
#define HTT_MINOR               112

/* Rings for received packets: of the firmware, and from the host to it */
#define RING_RXDMA              0
#define RING_HOST_TO_FW         5

#define RING_SETUP_SIZE         56
#define RX_RING_CONFIG_SIZE     68
#define RX_CONFIG_COMPACT       BIT(23)

static void send_message(WcnState *s, const uint32_t *words, unsigned count)
{
    int ep = wcn7850_htc_endpoint(s, WCN7850_SERVICE_HTT);
    uint32_t data[8];

    assert(count <= ARRAY_SIZE(data));
    for (unsigned i = 0; i < count; i++) {
        data[i] = cpu_to_le32(words[i]);
    }
    if (ep > 0) {
        wcn7850_htc_send(s, ep, data, count * 4);
    }
}

void wcn7850_htt_peer(WcnState *s, unsigned vdev, unsigned id,
                      const uint8_t *mac, bool present)
{
    const uint32_t map[8] = {
        T2H_PEER_MAP | vdev << 8 | id << 16,
        ldl_le_p(mac),
        lduw_le_p(mac + 4) | 0xffffu << 16,     /* no number for multicasts */
        id | (id & 0xf) << 16,
    };
    const uint32_t unmap[5] = {
        T2H_PEER_UNMAP | vdev << 8 | id << 16,
        ldl_le_p(mac), lduw_le_p(mac + 4),
    };

    trace_wcn7850_peer(vdev, id, present);
    if (present) {
        send_message(s, map, ARRAY_SIZE(map));
    } else {
        send_message(s, unmap, ARRAY_SIZE(unmap));
    }
}

static void ring_setup(WcnState *s, const uint32_t *msg)
{
    unsigned ring = extract32(msg[0], 16, 8);

    trace_wcn7850_ring_setup(ring, deposit64(msg[1], 32, 32, msg[2]),
                             extract32(msg[3], 0, 16));
    if (ring != RING_HOST_TO_FW) {
        /* The firmware would use the others to give buffers to the hardware */
        return;
    }
    s->rx.base = deposit64(msg[1], 32, 32, msg[2]);
    s->rx.size = extract32(msg[3], 0, 16);
    s->rx.entry = extract32(msg[3], 16, 8);
    s->rx.head_addr = deposit64(msg[4], 32, 32, msg[5]);
    s->rx.tail_addr = deposit64(msg[6], 32, 32, msg[7]);
    s->rx.tail = 0;
    if (s->rx.entry < 2 || s->rx.size % s->rx.entry) {
        s->rx.size = 0;
    }
}

static void rx_ring_config(WcnState *s, const uint32_t *msg)
{
    unsigned ring = extract32(msg[0], 16, 8);
    bool compact = msg[11] & RX_CONFIG_COMPACT;

    trace_wcn7850_rx_config(ring, msg[1], msg[7], msg[8], msg[9],
                            compact ? msg[14] : 0, compact ? msg[15] : 0);
    if (ring != RING_RXDMA) {
        return;
    }
    s->rx.buffer_size = extract32(msg[1], 0, 16);
    s->rx.packet_offset = extract32(msg[7], 0, 16);
    s->rx.mpdu_start_offset = extract32(msg[8], 16, 16);
    s->rx.msdu_end_offset = extract32(msg[9], 0, 16);
    s->rx.mpdu_start_mask = compact ? extract32(msg[14], 0, 16) : UINT32_MAX;
    s->rx.msdu_end_mask = compact ? extract32(msg[15], 0, 17) : UINT32_MAX;
}

void wcn7850_htt_receive(WcnState *s, const uint8_t *data, size_t len)
{
    uint32_t msg[RX_RING_CONFIG_SIZE / 4] = {};

    if (len < 4) {
        return;
    }
    for (unsigned i = 0; i < MIN(len / 4, ARRAY_SIZE(msg)); i++) {
        msg[i] = ldl_le_p(data + i * 4);
    }
    trace_wcn7850_htt_receive(data[0], len);
    switch (data[0]) {
    case H2T_VERSION_REQUEST:
        msg[0] = T2H_VERSION | HTT_MINOR << 8 | HTT_MAJOR << 16;
        send_message(s, msg, 1);
        break;
    case H2T_RING_SETUP:
        if (len >= RING_SETUP_SIZE) {
            ring_setup(s, msg);
        }
        break;
    case H2T_RX_RING_CONFIG:
        if (len >= RX_RING_CONFIG_SIZE) {
            rx_ring_config(s, msg);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: HTT message 0x%x\n", data[0]);
        break;
    }
}
