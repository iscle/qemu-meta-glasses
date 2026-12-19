/*
 * Qualcomm WCN7850 wireless chip: data path
 *
 * On the chip, this is a chain of hardware blocks which pass packets on
 * through rings. Those at the ends are in the memory of the host:
 *
 *  - TCL takes packets to send. The memory is returned through WBM.
 *  - RXDMA puts received packets into buffers, which the firmware gets from
 *    the host. REO then tells the host about them, after having restored
 *    their order. It has a queue for each station and traffic class, and a
 *    ring for commands about these.
 *
 * The host never sees the headers of 802.11: these blocks convert from and to
 * Ethernet. So this only moves Ethernet frames between the rings and the
 * network backend. Nothing gets lost or comes out of order, thus there is
 * nothing behind the queues.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "net/checksum.h"
#include "net/eth.h"
#include "system/dma.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* Buffer manager */
#define WBM_COOKIE_CFG0         0xa34040
#define WBM_COOKIE_CONVERT_CFG  0xa34094
#define   WBM_CONVERT_ENABLE    BIT(8)
#define   WBM2SW_CONVERT(n)     BIT(1 + (n))
#define WBM2SW(n)               (0xa34e08 + (n) * 0x78)
#define WBM2SW_PTR(n)           (0xa370c8 + (n) * 8)
#define WBM2SW_RINGS            7
/* Number of the first ring as "return buffer manager" */
#define WBM2SW_RBM              5

/* Reorder block */
#define REO_COOKIE_CFG0         0xa38050
#define REO_COOKIE_CFG1         0xa38054
#define   REO_CONVERT_ENABLE    (BIT(19) | BIT(20))
#define REO_CMD                 0xa3828c
#define REO_CMD_PTR             0xa3b020
#define REO2SW1                 0xa384e4
#define REO2SW1_PTR             0xa3b048
#define REO_STATUS              0xa38a84
#define REO_STATUS_PTR          0xa3b0a8

/* Classifier */
#define SW2TCL(n)               (0xa44900 + (n) * 0x78)
#define SW2TCL_PTR(n)           (0xa46000 + (n) * 8)
#define SW2TCL_RINGS            3

#define RING_HP                 0x0

/* Counts of the rounds of rings */
enum {
    LOOP_REO2SW1,
    LOOP_REO_STATUS,
    LOOP_WBM2SW,
};
QEMU_BUILD_BUG_ON(LOOP_WBM2SW + WBM2SW_RINGS != WCN7850_DP_LOOPS);

/* The table for cookies: how the cookie is split, if tables are aligned */
#define COOKIE_CFG1(cfg0)       ((cfg0) + 4)
#define COOKIE_PAGE_MSB(v)      extract32(v, 8, 5)
#define COOKIE_OFFSET_MSB(v)    extract32(v, 13, 5)
#define COOKIE_PAGE_ALIGNED     BIT(18)

#define MAX_PACKET              (16 * KiB)

/* Sizes in units of 4 bytes */
#define TCL_ENTRY               8
#define TCL_EXT_DESC            18
#define WBM_ENTRY               8
#define REO_ENTRY               8
#define REO_CMD_ENTRY           12
#define REO_STATUS_ENTRY        28
#define BUF_ENTRY               2

#define TLV_RX_MPDU_START       194
#define RX_MPDU_START_WORDS     30
#define TLV_RX_MSDU_END         197
#define RX_MSDU_END_WORDS       32

/*
 * Descriptors of the host have a number, the "cookie". The chip replaces it by
 * the address of the descriptor. There are two levels of tables for that, the
 * first one is in the memory of the chip.
 */
static bool convert_cookie(WcnState *s, uint32_t cfg0, uint32_t cookie,
                           uint32_t *desc)
{
    uint32_t base, cfg, page;
    uint64_t addr;
    unsigned offset_bits;

    wcn7850_reg_read(s, cfg0, &base);
    wcn7850_reg_read(s, COOKIE_CFG1(cfg0), &cfg);
    offset_bits = COOKIE_OFFSET_MSB(cfg) + 1;
    page = (cookie & MAKE_64BIT_MASK(0, COOKIE_PAGE_MSB(cfg) + 1)) >>
           offset_bits;
    if (!(cfg & COOKIE_PAGE_ALIGNED) ||
        !wcn7850_reg_read(s, base + page * 4, &page) ||
        ldq_le_pci_dma(PCI_DEVICE(s), ((uint64_t)page << 12) +
                       (cookie & MAKE_64BIT_MASK(0, offset_bits)) * 8,
                       &addr, MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: no descriptor for cookie "
                      "0x%x\n", cookie);
        return false;
    }
    desc[0] = addr;
    desc[1] = addr >> 32;
    return true;
}

/*
 * Add an entry to a ring for the host. The last word tells how often the chip
 * went around the ring; @loop is the index of that count.
 */
static bool put_entry(WcnState *s, unsigned loop, uint32_t ring, uint32_t ptr,
                      uint32_t *entry, unsigned size)
{
    uint32_t hp;

    if (!wcn7850_ring_has_space(s, ring, ptr, size)) {
        return false;
    }
    wcn7850_reg_read(s, ptr + RING_HP, &hp);
    if (hp == 0) {
        s->dp_loop[loop]++;
    }
    entry[size - 1] |= s->dp_loop[loop] << 28;
    return wcn7850_ring_put(s, ring, ptr, entry, size);
}

/*
 * Transmission
 */

/* Make one packet out of a larger one, whose headers are at the start */
static void segment_packet(uint8_t *packet, size_t len, const uint32_t *ext)
{
    size_t l3 = eth_get_l2_hdr_length(packet);
    uint8_t *ip = packet + l3, *tcp;
    uint16_t flags, mask = extract32(ext[0], 16, 9);

    if (len < l3 + sizeof(struct ip6_header) + sizeof(tcp_header)) {
        return;
    }
    if (ip[0] >> 4 == IP_HEADER_VERSION_4) {
        stw_be_p(ip + offsetof(struct ip_header, ip_len), len - l3);
        stw_be_p(ip + offsetof(struct ip_header, ip_id), ext[3]);
        tcp = ip + (ip[0] & 0xf) * 4;
    } else {
        stw_be_p(ip + offsetof(struct ip6_header, ip6_plen),
                 len - l3 - sizeof(struct ip6_header));
        tcp = ip + sizeof(struct ip6_header);
    }
    if (tcp + sizeof(tcp_header) > packet + len) {
        return;
    }
    stl_be_p(tcp + offsetof(tcp_header, th_seq), ext[2]);
    flags = lduw_be_p(tcp + offsetof(tcp_header, th_offset_flags));
    flags = (flags & ~mask) | (extract32(ext[0], 7, 9) & mask);
    stw_be_p(tcp + offsetof(tcp_header, th_offset_flags), flags);
}

/* Returns the size of the packet, or 0 */
static size_t tx_gather(WcnState *s, const uint32_t *desc, uint8_t *packet)
{
    uint64_t addr = deposit64(desc[0], 32, 8, desc[1]);
    uint32_t ext[TCL_EXT_DESC];
    size_t len = 0;

    if (!(desc[2] & BIT(1))) {
        len = MIN(extract32(desc[4], 0, 16), MAX_PACKET);
        return pci_dma_read(PCI_DEVICE(s), addr + extract32(desc[4], 23, 9),
                            packet, len) ? 0 : len;
    }

    /* It is in up to 6 pieces */
    if (pci_dma_read(PCI_DEVICE(s), addr, ext, sizeof(ext))) {
        return 0;
    }
    for (unsigned i = 0; i < TCL_EXT_DESC; i++) {
        le32_to_cpus(&ext[i]);
    }
    for (unsigned i = 6; i < TCL_EXT_DESC; i += 2) {
        size_t size = MIN(extract32(ext[i + 1], 16, 16), MAX_PACKET - len);

        if (!size) {
            break;
        }
        if (pci_dma_read(PCI_DEVICE(s), deposit64(ext[i], 32, 8, ext[i + 1]),
                         packet + len, size)) {
            return 0;
        }
        len += size;
    }
    if (ext[0] & BIT(0)) {
        segment_packet(packet, len, ext);
    }
    return len;
}

static void tx_complete(WcnState *s, const uint32_t *desc, bool sent)
{
    enum { SOURCE_TQM = 0, TYPE_BUFFER = 0, TYPE_EXT_DESC = 1 };
    enum { REASON_ACKED = 0, REASON_REMOVED = 1 };
    unsigned ring = extract32(desc[1], 8, 4) - WBM2SW_RBM;
    uint32_t cookie = extract32(desc[1], 12, 20);
    uint32_t entry[WBM_ENTRY] = {
        desc[0], desc[1],
        SOURCE_TQM |
        (desc[2] & BIT(1) ? TYPE_EXT_DESC : TYPE_BUFFER) << 6 |
        extract32(desc[1], 8, 4) << 9 |
        (sent ? REASON_ACKED : REASON_REMOVED) << 13 |
        extract32(cookie, 0, 12) << 18,
        1 << 24,                /* sent once */
        BIT(8) | BIT(9),        /* a packet of its own */
        0, 0,
        WCN7850_AP_PEER_ID | extract32(cookie, 12, 8) << 20,
    };
    uint32_t convert;

    if (ring >= WBM2SW_RINGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: buffer from unknown manager "
                      "%u\n", extract32(desc[1], 8, 4));
        return;
    }
    wcn7850_reg_read(s, WBM_COOKIE_CONVERT_CFG, &convert);
    if ((convert & WBM_CONVERT_ENABLE) && (convert & WBM2SW_CONVERT(ring)) &&
        convert_cookie(s, WBM_COOKIE_CFG0, cookie, entry)) {
        entry[2] |= BIT(30);
    }
    if (!put_entry(s, LOOP_WBM2SW + ring, WBM2SW(ring), WBM2SW_PTR(ring),
                   entry, WBM_ENTRY)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: no space to return a "
                      "buffer\n");
    }
}

static void tx_work(WcnState *s, unsigned ring)
{
    g_autofree uint8_t *packet = NULL;
    uint32_t desc[TCL_ENTRY];

    while (wcn7850_ring_get(s, SW2TCL(ring), SW2TCL_PTR(ring), desc,
                            TCL_ENTRY)) {
        unsigned vdev = extract32(desc[5], 24, 8);
        bool up = vdev < WCN7850_VDEVS && s->vdev[vdev].up;
        size_t len;

        if (!packet) {
            packet = g_malloc(MAX_PACKET);
        }
        len = tx_gather(s, desc, packet);
        trace_wcn7850_tx(ring, vdev, len, up);
        if (up) {
            s->vdev[vdev].tx_packets++;
            s->vdev[vdev].tx_bytes += len;
        }
        if (up && len >= ETH_HLEN) {
            int csum = (desc[4] & BIT(16) ? CSUM_IP : 0) |
                       (desc[4] & (BIT(17) | BIT(18)) ? CSUM_UDP : 0) |
                       (desc[4] & (BIT(19) | BIT(20)) ? CSUM_TCP : 0);

            if (csum) {
                net_checksum_calculate(packet, len, csum);
            }
            qemu_send_packet(qemu_get_queue(s->nic), packet, len);
        }
        tx_complete(s, desc, up);
        wcn7850_ring_got(s, SW2TCL(ring), SW2TCL_PTR(ring));
    }
}

/*
 * Reception
 */
static bool vdev_wants(WcnState *s, unsigned vdev, const uint8_t *packet)
{
    return s->vdev[vdev].up &&
           (is_multicast_ether_addr(packet) ||
            !memcmp(packet, s->vdev[vdev].mac, ETH_ALEN));
}

/* Write what is known about a packet; the host chose which parts it gets */
static void put_tlv(uint8_t *buf, size_t size, unsigned offset, unsigned tag,
                    const uint32_t *words, unsigned count, uint32_t mask)
{
    uint64_t header = tag << 1 | (count * 4) << 10;

    if (!offset && tag != TLV_RX_MSDU_END) {
        return;
    }
    if (offset + 8 + count * 4 > size) {
        return;
    }
    stq_le_p(buf + offset, header);
    offset += 8;
    for (unsigned i = 0; i < count; i += 2) {
        if (mask & BIT(i / 2)) {
            stl_le_p(buf + offset, words[i]);
            stl_le_p(buf + offset + 4, words[i + 1]);
            offset += 8;
        }
    }
}

static void describe_packet(WcnState *s, unsigned vdev, uint32_t metadata,
                            const uint8_t *packet, size_t len, uint8_t *buf)
{
    uint32_t msdu[RX_MSDU_END_WORDS] = {}, mpdu[RX_MPDU_START_WORDS] = {};
    bool multicast = is_multicast_ether_addr(packet);
    size_t l3 = eth_get_l2_hdr_length(packet), l4 = 0;
    const uint8_t *ip = packet + l3;
    uint8_t proto = 0;

    if (len >= l3 + sizeof(struct ip_header) &&
        eth_get_l3_proto(&(struct iovec) { (void *)packet, len }, 1, l3) ==
        ETH_P_IP) {
        l4 = l3 + (ip[0] & 0xf) * 4;
        proto = ip[offsetof(struct ip_header, ip_p)];
        msdu[19] |= BIT(10) | BIT(19);
        if (lduw_be_p(ip + offsetof(struct ip_header, ip_off)) & 0x3fff) {
            msdu[19] |= BIT(14);
        }
    } else if (len >= l3 + sizeof(struct ip6_header) &&
               eth_get_l3_proto(&(struct iovec) { (void *)packet, len }, 1,
                                l3) == ETH_P_IPV6) {
        l4 = l3 + sizeof(struct ip6_header);
        proto = ip[offsetof(struct ip6_header, ip6_nxt)];
        msdu[19] |= BIT(11) | BIT(19);
    }
    if (l4 && !(msdu[19] & BIT(14))) {
        if (proto == IP_PROTO_TCP && len >= l4 + sizeof(tcp_header)) {
            const uint8_t *tcp = packet + l4;
            uint16_t flags = lduw_be_p(tcp +
                                       offsetof(tcp_header,
                                                th_offset_flags));

            msdu[7] = ldl_be_p(tcp + offsetof(tcp_header, th_seq));
            msdu[8] = ldl_be_p(tcp + offsetof(tcp_header, th_ack));
            msdu[9] = (flags & 0x1ff) |
                      lduw_be_p(tcp + offsetof(tcp_header, th_win)) << 16;
            msdu[14] = lduw_be_p(tcp + offsetof(tcp_header, th_sum)) << 16;
            msdu[19] |= BIT(12) | BIT(21);
        } else if (proto == IP_PROTO_UDP) {
            msdu[19] |= BIT(13) | BIT(21);
        }
    }
    msdu[5] = BIT(13) | BIT(12) | ETH_ALEN << 6 |
              lduw_be_p(packet + l3 - 2) << 16;
    msdu[10] = WCN7850_AP_PEER_ID | BIT(23) | BIT(24) |
               (multicast ? BIT(25) : 0) | WCN7850_RX_PADDING << 26 |
               BIT(28) | BIT(29) | BIT(30);
    msdu[12] = 1 << 1;                  /* for the first ring */
    msdu[15] = BIT(13);                 /* not of a known flow */
    msdu[18] = len | l3 << 16 | l4 << 24;
    msdu[19] |= ETH_DECAP_DIX << 8 | (multicast ? BIT(16) : 0) |
                (uint32_t)proto << 24;
    msdu[21] = metadata;
    msdu[22] = 56 |                     /* signal to noise ratio */
               BIT(24) | BIT(31);
    msdu[28] = (uint32_t)lduw_le_p(packet + ETH_ALEN) << 16;
    msdu[29] = ldl_le_p(packet + ETH_ALEN + 2);
    msdu[30] = BIT(0) | (multicast ? BIT(2) : 0) | BIT(6);
    msdu[31] = BIT(31);                 /* done */

    mpdu[0] = 1;
    mpdu[8] = metadata;
    mpdu[9] = 0x80 << 2;                /* group: unicast data */
    mpdu[10] = WCN7850_AP_PEER_ID | WCN7850_AP_PEER_ID << 16;
    mpdu[11] = BIT(0) | BIT(2) | BIT(3) | BIT(4) | BIT(6) | BIT(16) |
               (uint32_t)(s->ap_sequence & 0xfff) << 20;
    mpdu[12] = ETH_DECAP_DIX << 10;
    mpdu[13] = (len + 32) | BIT(14) | (multicast ? BIT(15) : 0) | BIT(19);
    mpdu[14] = 0x0208;                  /* data, from the access point */
    mpdu[15] = ldl_le_p(packet);
    mpdu[16] = lduw_le_p(packet + 4) |
               (uint32_t)lduw_le_p(wcn7850_ap_bssid) << 16;
    mpdu[17] = ldl_le_p(wcn7850_ap_bssid + 2);
    mpdu[18] = ldl_le_p(packet + ETH_ALEN);
    mpdu[19] = lduw_le_p(packet + ETH_ALEN + 4) |
               (uint32_t)(s->ap_sequence << 4) << 16;
    mpdu[23] = vdev;
    s->ap_sequence++;

    put_tlv(buf, s->rx.packet_offset, s->rx.msdu_end_offset, TLV_RX_MSDU_END,
            msdu, ARRAY_SIZE(msdu), s->rx.msdu_end_mask);
    put_tlv(buf, s->rx.packet_offset, s->rx.mpdu_start_offset,
            TLV_RX_MPDU_START, mpdu, ARRAY_SIZE(mpdu),
            s->rx.mpdu_start_mask);
}

/* Take an empty buffer of the host. The firmware has no registers for that. */
static bool get_rx_buffer(WcnState *s, uint32_t *buf)
{
    PCIDevice *pci = PCI_DEVICE(s);
    uint32_t hp;

    if (ldl_le_pci_dma(pci, s->rx.head_addr, &hp, MEMTXATTRS_UNSPECIFIED) ||
        hp >= s->rx.size || s->rx.tail >= s->rx.size || hp == s->rx.tail ||
        pci_dma_read(pci, s->rx.base + s->rx.tail * 4, buf, BUF_ENTRY * 4)) {
        return false;
    }
    le32_to_cpus(&buf[0]);
    le32_to_cpus(&buf[1]);
    s->rx.tail = (s->rx.tail + s->rx.entry) % s->rx.size;
    stl_le_pci_dma(pci, s->rx.tail_addr, s->rx.tail, MEMTXATTRS_UNSPECIFIED);
    return true;
}

static void receive(WcnState *s, unsigned vdev, const uint8_t *packet,
                    size_t len)
{
    uint32_t metadata = WCN7850_AP_PEER_ID | vdev << 16;
    bool multicast = is_multicast_ether_addr(packet);
    size_t offset = s->rx.packet_offset + WCN7850_RX_PADDING;
    g_autofree uint8_t *buf = NULL;
    uint32_t addr[BUF_ENTRY], cfg;
    uint32_t entry[REO_ENTRY] = {
        [2] = 1,                        /* a frame with one packet */
        [3] = metadata,
        [4] = BIT(0) | BIT(1) | len << 3 | BIT(18) | BIT(19) |
              (multicast ? BIT(20) : 0) | BIT(24) | ETH_DECAP_DIX << 29,
        [7] = 1 << 1,                   /* routed, without an error */
    };

    if (offset + len > s->rx.buffer_size ||
        !wcn7850_ring_has_space(s, REO2SW1, REO2SW1_PTR, REO_ENTRY) ||
        !get_rx_buffer(s, addr)) {
        trace_wcn7850_rx_drop(vdev, len);
        return;
    }
    trace_wcn7850_rx(vdev, len);
    s->vdev[vdev].rx_packets++;
    s->vdev[vdev].rx_bytes += len;
    buf = g_malloc0(offset + len);
    describe_packet(s, vdev, metadata, packet, len, buf);
    memcpy(buf + offset, packet, len);
    pci_dma_write(PCI_DEVICE(s), deposit64(addr[0], 32, 8, addr[1]), buf,
                  offset + len);

    entry[0] = addr[0];
    entry[1] = addr[1];
    wcn7850_reg_read(s, REO_COOKIE_CFG1, &cfg);
    if ((cfg & REO_CONVERT_ENABLE) == REO_CONVERT_ENABLE) {
        convert_cookie(s, REO_COOKIE_CFG0, extract32(addr[1], 12, 20),
                       &entry[5]);
    }
    put_entry(s, LOOP_REO2SW1, REO2SW1, REO2SW1_PTR, entry, REO_ENTRY);
}

void wcn7850_dp_receive(WcnState *s, const uint8_t *packet, size_t len)
{
    if (len < ETH_HLEN || s->suspended) {
        return;
    }
    for (unsigned i = 0; i < WCN7850_VDEVS; i++) {
        if (vdev_wants(s, i, packet)) {
            receive(s, i, packet, len);
        }
    }
}

/* Commands about the queues, which have no state here */
static void reo_command(WcnState *s, const uint32_t *cmd)
{
    static const struct {
        uint16_t command, status;
    } tags[] = {
        { 281, 285 },   /* statistics */
        { 282, 286 },   /* flush a queue */
        { 283, 287 },   /* flush the cache */
        { 284, 288 },   /* unblock the cache */
        { 305, 306 },   /* flush the timeout list */
        { 339, 172 },   /* change a queue */
    };
    unsigned tag = extract32(cmd[0], 1, 9);
    uint32_t status[REO_STATUS_ENTRY] = {};

    trace_wcn7850_reo_command(tag, cmd[2]);
    if (!(cmd[2] & BIT(16))) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(tags); i++) {
        if (tags[i].command == tag) {
            status[0] = tags[i].status << 1 |
                        (REO_STATUS_ENTRY - 2) * 4 << 10;
            status[2] = extract32(cmd[2], 0, 16) | 1 << 16;
            status[3] = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
            put_entry(s, LOOP_REO_STATUS, REO_STATUS, REO_STATUS_PTR, status,
                      REO_STATUS_ENTRY);
            return;
        }
    }
    qemu_log_mask(LOG_UNIMP, "wcn7850: REO command %u\n", tag);
}

void wcn7850_dp_work(WcnState *s)
{
    uint32_t cmd[REO_CMD_ENTRY];
    bool any = false;

    for (unsigned i = 0; i < SW2TCL_RINGS; i++) {
        tx_work(s, i);
    }
    while (wcn7850_ring_get(s, REO_CMD, REO_CMD_PTR, cmd, REO_CMD_ENTRY)) {
        reo_command(s, cmd);
        any = true;
    }
    if (any) {
        wcn7850_ring_got(s, REO_CMD, REO_CMD_PTR);
    }
}

void wcn7850_dp_reset(WcnState *s)
{
    memset(s->vdev, 0, sizeof(s->vdev));
    memset(&s->rx, 0, sizeof(s->rx));
    memset(s->dp_loop, 0, sizeof(s->dp_loop));
}
