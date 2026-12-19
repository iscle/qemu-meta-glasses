/*
 * Qualcomm WCN7850 wireless chip: wireless module interface (WMI)
 *
 * The commands with which the host controls the wireless functions of the
 * firmware, and the events which the firmware reports. Both are lists of
 * records with a header which has their type and size.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* Types of records */
enum {
    TAG_ARRAY_U32 = 16,
    TAG_ARRAY_BYTE = 17,
    TAG_ARRAY_STRUCT = 18,
    TAG_SERVICE_READY = 32,
    TAG_HAL_REG_CAPS = 33,
    TAG_READY = 35,
    TAG_SCAN_EVENT = 36,
    TAG_VDEV_STARTED = 40,
    TAG_VDEV_STOPPED = 41,
    TAG_MGMT_RX = 44,
    TAG_WOW_EVENT = 49,
    TAG_MGMT_TX_COMPLETION = 423,
    TAG_STATS = 70,
    TAG_IFACE_LINK_STATS_EVENT = 287,
    TAG_RADIO_LINK_STATS_EVENT = 288,
    TAG_PEER_LINK_STATS_EVENT = 289,
    TAG_RADIO_LINK_STATS = 291,
    TAG_PEER_LINK_STATS = 293,
    TAG_AC_STATS = 294,
    TAG_IFACE_LINK_STATS = 295,
    TAG_SERVICE_READY_EXT = 428,
    TAG_PEER_ASSOC_CONF = 434,
    TAG_VDEV_DELETED = 450,
    TAG_PEER_DELETED = 451,
    TAG_MAC_PHY_CAPS = 528,
    TAG_HW_MODE_CAPS = 529,
    TAG_SOC_HW_MODE_CAPS = 530,
    TAG_HAL_REG_CAPS_EXT = 531,
    TAG_SOC_HAL_REG_CAPS = 532,
    TAG_SERVICE_AVAILABLE = 559,
    TAG_PEER_STATS_INFO = 603,
    TAG_PEER_STATS_INFO_EVENT = 604,
    TAG_REG_RULE = 608,
    TAG_REG_CHAN_LIST = 609,
    TAG_SERVICE_READY_EXT2 = 820,
};

enum {
    CMD_INIT = 0x1,
    CMD_START_SCAN = 0x3001,
    CMD_STOP_SCAN = 0x3002,
    CMD_VDEV_CREATE = 0x5001,
    CMD_VDEV_DELETE = 0x5002,
    CMD_VDEV_START = 0x5003,
    CMD_VDEV_RESTART = 0x5004,
    CMD_VDEV_UP = 0x5005,
    CMD_VDEV_STOP = 0x5006,
    CMD_VDEV_DOWN = 0x5007,
    CMD_PEER_CREATE = 0x6001,
    CMD_PEER_DELETE = 0x6002,
    CMD_PEER_ASSOC = 0x6005,
    CMD_MGMT_TX = 0x7008,
    CMD_PDEV_SUSPEND = 0x11001,
    CMD_PDEV_RESUME = 0x11002,
    CMD_WOW_ENABLE = 0x13004,
    CMD_WOW_WAKEUP = 0x13005,
    CMD_REQUEST_STATS = 0x16001,
    CMD_REQUEST_LINK_STATS = 0x16004,
    CMD_REQUEST_PEER_STATS_INFO = 0x1600c,
    CMD_SET_COUNTRY = 0x3a001,
    CMD_SET_INIT_COUNTRY = 0x3a004,
};

enum {
    EV_SERVICE_READY = 0x1,
    EV_READY = 0x2,
    EV_SERVICE_AVAILABLE = 0x3,
    EV_SCAN = 0x3001,
    EV_SERVICE_READY_EXT = 0x4009,
    EV_SERVICE_READY_EXT2 = 0x4022,
    EV_VDEV_STARTED = 0x5001,
    EV_VDEV_STOPPED = 0x5002,
    EV_VDEV_DELETED = 0x5006,
    EV_PEER_ASSOC_CONF = 0x6006,
    EV_PEER_DELETED = 0x6007,
    EV_MGMT_RX = 0x7001,
    EV_MGMT_TX_COMPLETION = 0x7006,
    EV_WOW_WAKEUP = 0x13001,
    EV_IFACE_LINK_STATS = 0x16002,
    EV_PEER_LINK_STATS = 0x16003,
    EV_RADIO_LINK_STATS = 0x16004,
    EV_PEER_STATS_INFO = 0x1600b,
    EV_STATS = 0x1d004,
    EV_REG_CHAN_LIST = 0x3a001,
};

/* Functions of the firmware */
enum {
    SERVICE_SCAN_OFFLOAD = 1,
    SERVICE_11AC = 8,
    SERVICE_MGMT_TX_WMI = 76,
    SERVICE_EXT_MSG = 77,
    SERVICE_PEER_ASSOC_CONF = 79,
    SERVICE_SYNC_DELETE_CMDS = 92,
    SERVICE_REGULATORY_DB = 117,
    SERVICE_PEER_MAP_UNMAP_V2 = 143,
    SERVICE_EXT2_MSG = 220,
    SERVICE_WORDS = 10,
};

static const uint16_t services[] = {
    SERVICE_SCAN_OFFLOAD,
    SERVICE_11AC,
    SERVICE_MGMT_TX_WMI,
    SERVICE_EXT_MSG,
    SERVICE_PEER_ASSOC_CONF,
    SERVICE_SYNC_DELETE_CMDS,
    SERVICE_REGULATORY_DB,
    SERVICE_PEER_MAP_UNMAP_V2,
    SERVICE_EXT2_MSG,
};

/* Version of the interface */
static const uint32_t abi_version[6] = {
    1 << 24, 1228, 0x5f414351, 0x00004c4d, 0, 0,
};

#define FW_BUILD                0x00000228      /* 2.0.c4-00552 */

#define PHY_11NAG               6       /* both bands; 7 is for 5 GHz only */
#define HT_CAPS                 0x387b  /* SGI, STBC, LDPC, 40 MHz */
#define VHT_CAPS                0x039071b2
#define VHT_MCS                 0xfffafffa      /* 2 streams, MCS 0 to 9 */
/* 11a, b, g, n and ac up to 80 MHz */
#define WIRELESS_MODES          0x001ff80d
#define SUPPORTS_11BGANAC       0x1f
#define BAND_2G                 BIT(0)
#define BAND_5G                 BIT(1)
#define WIDTH_40                1
#define WIDTH_80                2
#define CHAINS                  2
#define CHAIN_MASK              3
/* Edges of the bands, not centers of channels */
#define LOW_2G                  2402
#define HIGH_2G                 2494
#define LOW_5G                  5170
#define HIGH_5G                 5895

/* Strengths in dBm. The access point is near. */
#define SIGNAL                  (-40)
#define NOISE                   (-96)
/* Speed of the data in kbit/s: the highest without 11n */
#define DATA_RATE               54000

/*
 * Building of events: records are nested by remembering where one began.
 */
static void put32(GByteArray *a, uint32_t value)
{
    value = cpu_to_le32(value);
    g_byte_array_append(a, (uint8_t *)&value, sizeof(value));
}

static guint begin(GByteArray *a, unsigned tag)
{
    put32(a, tag << 16);
    return a->len;
}

static void end(GByteArray *a, guint start)
{
    stw_le_p(a->data + start - 4, a->len - start);
}

static void record(GByteArray *a, unsigned tag, const uint32_t *values,
                   size_t count)
{
    guint start = begin(a, tag);

    for (size_t i = 0; i < count; i++) {
        put32(a, values[i]);
    }
    end(a, start);
}

#define RECORD(a, tag, values)  record(a, tag, values, ARRAY_SIZE(values))

static GByteArray *new_event(uint32_t id)
{
    GByteArray *a = g_byte_array_new();

    put32(a, id);
    return a;
}

static void send_event(WcnState *s, GByteArray *a)
{
    int ep = wcn7850_htc_endpoint(s, WCN7850_SERVICE_WMI);

    trace_wcn7850_wmi_event(ldl_le_p(a->data), a->len - 4);
    if (ep > 0) {
        wcn7850_htc_send(s, ep, a->data, a->len);
    }
    g_byte_array_free(a, true);
}

static void send_service_ready(WcnState *s)
{
    GByteArray *a = new_event(EV_SERVICE_READY);
    uint32_t words[SERVICE_WORDS] = {};
    uint32_t old_words[32] = {};
    const uint32_t ready[] = {
        FW_BUILD,
        abi_version[0], abi_version[1], abi_version[2], abi_version[3],
        abi_version[4], abi_version[5],
        PHY_11NAG,
        2,                      /* fragments of a frame */
        CHAINS,
        HT_CAPS, VHT_CAPS, VHT_MCS,
        0, 60,                  /* transmit power, in units of 0.5 dBm */
        0, 0, 0,
        0,                      /* requests for memory */
        64,                     /* channels of a scan */
        0xff,                   /* board number */
        0, 0, 0, 0, 0,
        1,                      /* MACs */
        0, 0,
        CHAIN_MASK << 16 | CHAIN_MASK,
        0,
        0x400,                  /* descriptors for frames */
    };
    const uint32_t reg_caps[] = {
        0, 0, 0, 0, WIRELESS_MODES, LOW_2G, HIGH_2G, LOW_5G, HIGH_5G, 0,
    };
    guint start;

    for (unsigned i = 0; i < ARRAY_SIZE(services); i++) {
        words[services[i] / 32] |= BIT(services[i] % 32);
        if (services[i] < 128) {
            /* The oldest ones are spread over more words */
            old_words[services[i] / 4] |= BIT(services[i] % 4);
        }
    }
    RECORD(a, TAG_SERVICE_READY, ready);
    RECORD(a, TAG_HAL_REG_CAPS, reg_caps);
    RECORD(a, TAG_ARRAY_U32, old_words);
    record(a, TAG_ARRAY_STRUCT, NULL, 0);
    send_event(s, a);

    a = new_event(EV_SERVICE_AVAILABLE);
    start = begin(a, TAG_SERVICE_AVAILABLE);
    put32(a, 128);              /* the first one in this event */
    for (unsigned i = 0; i < 4; i++) {
        put32(a, words[4 + i]);
    }
    end(a, start);
    record(a, TAG_ARRAY_U32, &words[8], SERVICE_WORDS - 8);
    send_event(s, a);
}

static void send_service_ready_ext(WcnState *s)
{
    GByteArray *a = new_event(EV_SERVICE_READY_EXT);
    const uint32_t ready[19] = {};
    const uint32_t num_modes[] = { 1, 0 };
    const uint32_t mode[] = { 0, BIT(0), 0 };   /* one radio */
    const uint32_t caps[59] = {
        [0] = 0,                        /* hardware mode */
        [1] = 1,                        /* radio */
        [2] = 0,                        /* PHY */
        [3] = SUPPORTS_11BGANAC,
        [4] = BAND_2G | BAND_5G,
        [6] = WIDTH_40, [7] = HT_CAPS, [8] = 0, [9] = VHT_MCS,
        [12] = CHAIN_MASK, [13] = CHAIN_MASK,
        [14] = WIDTH_80, [15] = HT_CAPS, [16] = VHT_CAPS, [17] = VHT_MCS,
        [20] = CHAIN_MASK, [21] = CHAIN_MASK,
        [53] = WIRELESS_MODES,
        [54] = LOW_2G, [55] = HIGH_2G, [56] = LOW_5G, [57] = HIGH_5G,
    };
    const uint32_t num_phys[] = { 1 };
    const uint32_t reg_caps[] = {
        0, 0, 0, 0, 0, WIRELESS_MODES, LOW_2G, HIGH_2G, LOW_5G, HIGH_5G,
    };
    guint start;

    RECORD(a, TAG_SERVICE_READY_EXT, ready);
    RECORD(a, TAG_SOC_HW_MODE_CAPS, num_modes);
    start = begin(a, TAG_ARRAY_STRUCT);
    RECORD(a, TAG_HW_MODE_CAPS, mode);
    end(a, start);
    start = begin(a, TAG_ARRAY_STRUCT);
    RECORD(a, TAG_MAC_PHY_CAPS, caps);
    end(a, start);
    RECORD(a, TAG_SOC_HAL_REG_CAPS, num_phys);
    start = begin(a, TAG_ARRAY_STRUCT);
    RECORD(a, TAG_HAL_REG_CAPS_EXT, reg_caps);
    end(a, start);
    send_event(s, a);
}

static void send_service_ready_ext2(WcnState *s)
{
    GByteArray *a = new_event(EV_SERVICE_READY_EXT2);
    const uint32_t ready[15] = {
        [1] = 60 << 16, [2] = 60 << 16,
    };

    RECORD(a, TAG_SERVICE_READY_EXT2, ready);
    send_event(s, a);
}

static void send_ready(WcnState *s, uint32_t peers)
{
    GByteArray *a = new_event(EV_READY);
    const uint32_t ready[] = {
        abi_version[0], abi_version[1], abi_version[2], abi_version[3],
        abi_version[4], abi_version[5],
        ldl_le_p(s->mac), lduw_le_p(s->mac + 4),
        0,                      /* status */
        0, 0,
        peers,                  /* what the host asked for */
        WCN7850_VDEVS,          /* the station itself is also a peer */
        peers + WCN7850_VDEVS,  /* highest index in the address table */
        0, 0, 0, 0,
    };

    RECORD(a, TAG_READY, ready);
    send_event(s, a);
}

void wcn7850_wmi_start(WcnState *s)
{
    send_service_ready(s);
    send_service_ready_ext(s);
    send_service_ready_ext2(s);
}

/*
 * Which channels may be used. The firmware has a database for this; here, it
 * is always the rules of the United States, whatever country the host sets.
 */
static void send_regulatory(WcnState *s, uint32_t country)
{
    enum { RADAR = BIT(3) };
    static const struct {
        uint16_t low, high, width, flags;
        uint8_t power;
    } rules[] = {
        { 2402, 2472, 40, 0, 30 },
        { 5170, 5250, 80, 0, 24 },
        { 5250, 5330, 80, RADAR, 24 },
        { 5490, 5730, 80, RADAR, 24 },
        { 5735, 5835, 80, 0, 30 },
    };
    GByteArray *a = new_event(EV_REG_CHAN_LIST);
    const uint32_t list[] = {
        0,                      /* success */
        0,                      /* PHY */
        country,
        1,                      /* PHYs */
        840, 0x3a,              /* country and domain */
        1,                      /* radar detection as of the FCC */
        0,                      /* all kinds of PHY */
        20, 40, 20, 80,         /* channel widths */
        1, ARRAY_SIZE(rules) - 1,
    };
    guint start;

    RECORD(a, TAG_REG_CHAN_LIST, list);
    start = begin(a, TAG_ARRAY_STRUCT);
    for (unsigned i = 0; i < ARRAY_SIZE(rules); i++) {
        const uint32_t rule[] = {
            rules[i].low | rules[i].high << 16,
            rules[i].width | rules[i].power << 16,
            rules[i].flags,
        };

        RECORD(a, TAG_REG_RULE, rule);
    }
    end(a, start);
    send_event(s, a);
}

/* An event with nothing but a few words */
static void send_simple(WcnState *s, uint32_t id, unsigned tag,
                        const uint32_t *values, size_t count)
{
    GByteArray *a = new_event(id);

    record(a, tag, values, count);
    send_event(s, a);
}

#define SEND_SIMPLE(s, id, tag, values) \
    send_simple(s, id, tag, values, ARRAY_SIZE(values))

void wcn7850_wmi_rx_frame(WcnState *s, unsigned freq, const uint8_t *frame,
                          size_t len)
{
    GByteArray *a = new_event(EV_MGMT_RX);
    uint32_t channel = freq == 2484 ? 14 :
                       freq < 5000 ? (freq - 2407) / 5 : (freq - 5000) / 5;
    const uint32_t header[] = {
        channel,
        SIGNAL - NOISE,
        freq < 5000 ? 10 : 60,  /* rate, in units of 100 kbit/s */
        freq < 5000,            /* mode: 11a or 11g */
        len,
        0,                      /* status */
        0x80, 0x80, 0x80, 0x80, /* antennas: no values */
        0,
        SIGNAL,
        0, 0, 0,
        0,                      /* radio */
        freq,
    };
    static const uint8_t padding[3];
    guint start;

    RECORD(a, TAG_MGMT_RX, header);
    start = begin(a, TAG_ARRAY_BYTE);
    g_byte_array_append(a, frame, len);
    g_byte_array_append(a, padding, -len & 3);
    end(a, start);
    send_event(s, a);
}

/*
 * Scans
 */
enum {
    SCAN_EVENT_STARTED = BIT(0),
    SCAN_EVENT_COMPLETED = BIT(1),
    SCAN_EVENT_FOREIGN_CHANNEL = BIT(3),
};

enum {
    SCAN_REASON_COMPLETED = 0,
    SCAN_REASON_CANCELLED = 1,
    SCAN_REASON_NONE = 0xff,
};

#define SCAN_DEFAULT_DWELL      40      /* ms */
#define SCAN_MAX_DWELL          1000

static void send_scan_event(WcnState *s, uint32_t event, uint32_t reason)
{
    const uint32_t values[] = {
        event, reason,
        s->scan.channel ? s->scan.freq[s->scan.channel - 1] : 0,
        s->scan.requestor, s->scan.id, s->scan.vdev,
        qemu_clock_get_us(QEMU_CLOCK_VIRTUAL),
    };

    SEND_SIMPLE(s, EV_SCAN, TAG_SCAN_EVENT, values);
}

static void scan_end(WcnState *s, uint32_t reason)
{
    timer_del(&s->scan.timer);
    s->scan.active = false;
    send_scan_event(s, SCAN_EVENT_COMPLETED, reason);
}

static void scan_next(void *opaque)
{
    WcnState *s = opaque;

    if (s->scan.channel == s->scan.channels) {
        scan_end(s, SCAN_REASON_COMPLETED);
        return;
    }
    s->scan.channel++;
    send_scan_event(s, SCAN_EVENT_FOREIGN_CHANNEL, SCAN_REASON_NONE);
    if (s->scan.freq[s->scan.channel - 1] == WCN7850_AP_FREQ) {
        wcn7850_ap_beacon(s);
    }
    timer_mod(&s->scan.timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->scan.dwell);
}

static void start_scan(WcnState *s, const uint32_t *cmd, const uint8_t *list,
                       size_t len)
{
    if (s->scan.active) {
        /* The firmware would queue it; the host only starts one at a time */
        qemu_log_mask(LOG_UNIMP, "wcn7850: more than one scan\n");
        scan_end(s, SCAN_REASON_CANCELLED);
    }
    s->scan.id = cmd[1];
    s->scan.requestor = cmd[2];
    s->scan.vdev = cmd[3];
    s->scan.dwell = cmd[6] ? MIN(cmd[6], SCAN_MAX_DWELL) : SCAN_DEFAULT_DWELL;
    s->scan.channel = 0;
    s->scan.channels = MIN(len / 4, WCN7850_SCAN_CHANNELS);
    for (unsigned i = 0; i < s->scan.channels; i++) {
        /* There are flags above the frequency */
        s->scan.freq[i] = lduw_le_p(list + i * 4);
    }
    trace_wcn7850_scan(s->scan.id, s->scan.channels, s->scan.dwell);
    s->scan.active = true;
    send_scan_event(s, SCAN_EVENT_STARTED, SCAN_REASON_NONE);
    scan_next(s);
}

static void send_mgmt_frame(WcnState *s, const uint32_t *cmd)
{
    const uint32_t done[] = { cmd[2], 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    uint64_t addr = deposit64(cmd[4], 32, 32, cmd[5]);
    uint8_t frame[WCN7850_MAX_MGMT_FRAME];
    size_t len = MIN(cmd[6], sizeof(frame));

    if (!pci_dma_read(PCI_DEVICE(s), addr, frame, len)) {
        wcn7850_ap_receive(s, frame, len);
    }
    SEND_SIMPLE(s, EV_MGMT_TX_COMPLETION, TAG_MGMT_TX_COMPLETION, done);
}

/*
 * The stations which an interface knows are the access point and itself.
 * They need a number; that of the access point is always the same.
 */
static void set_peer(WcnState *s, const uint32_t *cmd, bool present)
{
    uint8_t mac[ETH_ALEN];
    unsigned id = WCN7850_AP_PEER_ID;

    stl_le_p(mac, cmd[2]);
    stw_le_p(mac + 4, cmd[3]);
    if (memcmp(mac, wcn7850_ap_bssid, ETH_ALEN)) {
        id += 1 + cmd[1] % WCN7850_VDEVS;
    } else if (cmd[1] < WCN7850_VDEVS) {
        s->vdev[cmd[1]].associated = present;
    }
    wcn7850_htt_peer(s, cmd[1], id, mac, present);
}

/*
 * Statistics. The host asks for them all the time, and restarts the chip if
 * there is no reply. Times and the counters for errors stay 0.
 */
static void send_stats(WcnState *s, uint32_t kinds, unsigned vdev)
{
    enum { AP = BIT(1), VDEV = BIT(3), PEER = BIT(0) };
    GByteArray *a = new_event(EV_STATS);
    const WcnVdev *v = &s->vdev[vdev];
    bool want_vdev = kinds & VDEV;
    bool want_peer = v->associated && (kinds & (PEER | AP));
    const uint32_t event[14] = {
        [0] = kinds, [2] = want_vdev, [3] = want_peer,
        [11] = BIT(31) | BIT(0),        /* this is the last event */
    };
    const uint32_t vdev_stats[41] = {
        [0] = vdev,
        [1] = v->associated ? SIGNAL - NOISE : 0,       /* beacons */
        [2] = v->associated ? SIGNAL - NOISE : 0,       /* data */
        [3] = v->tx_packets,
        [7] = v->rx_packets,
    };
    const uint32_t peer_stats[5] = {
        ldl_le_p(wcn7850_ap_bssid), lduw_le_p(wcn7850_ap_bssid + 4),
        SIGNAL - NOISE, DATA_RATE, DATA_RATE,
    };
    guint start;

    RECORD(a, TAG_STATS, event);
    start = begin(a, TAG_ARRAY_BYTE);
    for (unsigned i = 0; want_vdev && i < ARRAY_SIZE(vdev_stats); i++) {
        put32(a, vdev_stats[i]);
    }
    for (unsigned i = 0; want_peer && i < ARRAY_SIZE(peer_stats); i++) {
        put32(a, peer_stats[i]);
    }
    end(a, start);
    send_event(s, a);
}

static void send_link_stats(WcnState *s, uint32_t kinds, unsigned vdev,
                            uint32_t request)
{
    enum { RADIO = BIT(0), IFACE = BIT(1), PEERS = BIT(2), ACS = 4 };
    const WcnVdev *v = &s->vdev[vdev];
    GByteArray *a;
    guint start;

    if (kinds & RADIO) {
        const uint32_t event[5] = { request, 1 };
        const uint32_t radio[77] = {};

        a = new_event(EV_RADIO_LINK_STATS);
        RECORD(a, TAG_RADIO_LINK_STATS_EVENT, event);
        start = begin(a, TAG_ARRAY_STRUCT);
        RECORD(a, TAG_RADIO_LINK_STATS, radio);
        end(a, start);
        record(a, TAG_ARRAY_STRUCT, NULL, 0);           /* channels */
        send_event(s, a);
    }
    if (kinds & IFACE) {
        const uint32_t event[3] = { request, vdev };
        const uint32_t iface[27] = {
            [4] = v->associated ? SIGNAL - NOISE : 0,   /* management */
            [5] = v->associated ? SIGNAL - NOISE : 0,   /* data */
            [6] = v->associated ? SIGNAL - NOISE : 0,   /* acknowledgements */
            [7] = v->associated,
            [8] = v->associated,
            [9] = ACS,
        };

        a = new_event(EV_IFACE_LINK_STATS);
        RECORD(a, TAG_IFACE_LINK_STATS_EVENT, event);
        start = begin(a, TAG_ARRAY_STRUCT);
        RECORD(a, TAG_IFACE_LINK_STATS, iface);
        end(a, start);
        start = begin(a, TAG_ARRAY_STRUCT);
        for (unsigned i = 0; i < ACS; i++) {
            /* Access categories. All data has the first one: best effort. */
            const uint32_t ac[16] = {
                i, i ? 0 : v->tx_packets, i ? 0 : v->rx_packets,
            };

            RECORD(a, TAG_AC_STATS, ac);
        }
        end(a, start);
        record(a, TAG_ARRAY_STRUCT, NULL, 0);           /* offloads */
        send_event(s, a);
    }
    if ((kinds & PEERS) && v->associated) {
        const uint32_t event[5] = { request, 1, 1, 0, vdev };
        const uint32_t peer[5] = {
            1,                                          /* access point */
            ldl_le_p(wcn7850_ap_bssid), lduw_le_p(wcn7850_ap_bssid + 4),
        };

        a = new_event(EV_PEER_LINK_STATS);
        RECORD(a, TAG_PEER_LINK_STATS_EVENT, event);
        start = begin(a, TAG_ARRAY_STRUCT);
        RECORD(a, TAG_PEER_LINK_STATS, peer);
        end(a, start);
        record(a, TAG_ARRAY_STRUCT, NULL, 0);           /* rates */
        send_event(s, a);
    }
}

static void send_peer_stats_info(WcnState *s, unsigned vdev)
{
    GByteArray *a = new_event(EV_PEER_STATS_INFO);
    const WcnVdev *v = &s->vdev[vdev];
    const uint32_t event[] = { vdev, v->associated, 0 };
    const uint32_t peer[28] = {
        ldl_le_p(wcn7850_ap_bssid), lduw_le_p(wcn7850_ap_bssid + 4),
        v->tx_bytes, v->tx_bytes >> 32, v->tx_packets, v->tx_packets >> 32,
        v->rx_bytes, v->rx_bytes >> 32, v->rx_packets, v->rx_packets >> 32,
        [14] = DATA_RATE, [15] = DATA_RATE,
        [16] = SIGNAL,
        [17] = v->tx_packets,
    };
    guint start;

    RECORD(a, TAG_PEER_STATS_INFO_EVENT, event);
    start = begin(a, TAG_ARRAY_STRUCT);
    if (v->associated) {
        RECORD(a, TAG_PEER_STATS_INFO, peer);
    }
    end(a, start);
    record(a, TAG_ARRAY_U32, NULL, 0);
    record(a, TAG_ARRAY_U32, NULL, 0);
    send_event(s, a);
}

void wcn7850_wmi_reset(WcnState *s)
{
    s->suspended = false;
    timer_del(&s->scan.timer);
    s->scan.active = false;
}

void wcn7850_wmi_init(WcnState *s)
{
    timer_init_ms(&s->scan.timer, QEMU_CLOCK_VIRTUAL, scan_next, s);
}

void wcn7850_wmi_receive(WcnState *s, const uint8_t *data, size_t len)
{
    uint32_t cmd[16] = {};
    uint32_t id, size;

    if (len < 8) {
        return;
    }
    id = extract32(ldl_le_p(data), 0, 24);
    size = lduw_le_p(data + 4);
    data += 4;
    len -= 4;
    trace_wcn7850_wmi_command(id, len);
    /* All begin with a record; cmd[1] is the word after its header */
    size = MIN(size + 4, len);
    for (unsigned i = 0; i < MIN(size / 4, ARRAY_SIZE(cmd)); i++) {
        cmd[i] = ldl_le_p(data + i * 4);
    }
    data += size;
    len -= size;

    switch (id) {
    case CMD_INIT:
        /* In this order: the host needs the channels once this is ready */
        send_regulatory(s, 'U' | 'S' << 8);
        /* The second record is the configuration */
        send_ready(s, len >= 12 ? ldl_le_p(data + 8) : 0);
        break;
    case CMD_REQUEST_STATS:
        if (cmd[2] < WCN7850_VDEVS) {
            send_stats(s, cmd[1], cmd[2]);
        }
        break;
    case CMD_REQUEST_LINK_STATS:
        if (cmd[2] < WCN7850_VDEVS) {
            send_link_stats(s, cmd[1], cmd[2], cmd[3]);
        }
        break;
    case CMD_REQUEST_PEER_STATS_INFO:
        if (cmd[2] < WCN7850_VDEVS) {
            send_peer_stats_info(s, cmd[2]);
        }
        break;
    case CMD_SET_COUNTRY:
        send_regulatory(s, cmd[2]);
        break;
    case CMD_SET_INIT_COUNTRY:
        send_regulatory(s, cmd[2] == 0 ? cmd[3] & 0xffffff : 'U' | 'S' << 8);
        break;
    case CMD_START_SCAN:
        if (len >= 4) {
            start_scan(s, cmd, data + 4, MIN(lduw_le_p(data), len - 4));
        }
        break;
    case CMD_STOP_SCAN:
        if (s->scan.active) {
            scan_end(s, SCAN_REASON_CANCELLED);
        }
        break;
    case CMD_VDEV_START:
    case CMD_VDEV_RESTART: {
        const uint32_t values[] = {
            cmd[1], cmd[2], id == CMD_VDEV_RESTART, 0, CHAIN_MASK, 0, 0,
            CHAINS, CHAINS, 60, 0, 0,
        };

        SEND_SIMPLE(s, EV_VDEV_STARTED, TAG_VDEV_STARTED, values);
        break;
    }
    case CMD_VDEV_CREATE:
        if (cmd[1] < WCN7850_VDEVS) {
            stl_le_p(s->vdev[cmd[1]].mac, cmd[4]);
            stw_le_p(s->vdev[cmd[1]].mac + 4, cmd[5]);
            s->vdev[cmd[1]].up = false;
            s->vdev[cmd[1]].associated = false;
            s->vdev[cmd[1]].tx_packets = s->vdev[cmd[1]].tx_bytes = 0;
            s->vdev[cmd[1]].rx_packets = s->vdev[cmd[1]].rx_bytes = 0;
        }
        break;
    case CMD_VDEV_UP:
    case CMD_VDEV_DOWN:
        if (cmd[1] < WCN7850_VDEVS) {
            s->vdev[cmd[1]].up = id == CMD_VDEV_UP;
        }
        break;
    case CMD_PEER_CREATE:
        set_peer(s, cmd, true);
        break;
    case CMD_VDEV_STOP:
        send_simple(s, EV_VDEV_STOPPED, TAG_VDEV_STOPPED, &cmd[1], 1);
        break;
    case CMD_VDEV_DELETE:
        send_simple(s, EV_VDEV_DELETED, TAG_VDEV_DELETED, &cmd[1], 1);
        break;
    case CMD_PEER_DELETE:
        set_peer(s, cmd, false);
        send_simple(s, EV_PEER_DELETED, TAG_PEER_DELETED, &cmd[1], 3);
        break;
    case CMD_PEER_ASSOC: {
        const uint32_t values[] = { cmd[3], cmd[1], cmd[2], 0 };

        SEND_SIMPLE(s, EV_PEER_ASSOC_CONF, TAG_PEER_ASSOC_CONF, values);
        break;
    }
    case CMD_MGMT_TX:
        send_mgmt_frame(s, cmd);
        break;
    case CMD_PDEV_RESUME:
        s->suspended = false;
        break;
    case CMD_PDEV_SUSPEND:
    case CMD_WOW_ENABLE:
        s->suspended = true;
        wcn7850_htc_suspended(s);
        break;
    case CMD_WOW_WAKEUP: {
        const uint32_t values[4] = {};

        s->suspended = false;
        SEND_SIMPLE(s, EV_WOW_WAKEUP, TAG_WOW_EVENT, values);
        break;
    }
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: WMI command 0x%x\n", id);
        break;
    }
}
