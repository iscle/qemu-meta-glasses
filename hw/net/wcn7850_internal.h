/*
 * Qualcomm WCN7850 wireless chip: definitions shared by its parts
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_WCN7850_INTERNAL_H
#define HW_NET_WCN7850_INTERNAL_H

#include "hw/net/wcn7850.h"
#include "hw/pci/msi.h"
#include "hw/pci/pci_device.h"
#include "net/eth.h"
#include "net/net.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"

/* Interrupt vectors */
#define WCN7850_VECTORS         32
#define WCN7850_MSI_BHI         0

/* Registers which the host can also write while the chip is asleep */
#define WCN7850_SHADOW_BASE     0x8fc
#define WCN7850_SHADOW_REGS     40

/* The modem host interface (MHI), which is at the start of the BAR */
/* and the shadow registers behind it */
#define MHI_SIZE                (WCN7850_SHADOW_BASE + WCN7850_SHADOW_REGS * 4)
#define MHI_CHANNELS            128
#define MHI_IPCR_TX             20
#define MHI_IPCR_RX             21
#define MHI_MAX_TRANSFER        (64 * KiB)
#define IPCR_QUEUE_SIZE         (16 * KiB)

/* Registers of the chip: the rings for data, and the copy engines */
#define WCN7850_UMAC_BASE       0xa30000
#define WCN7850_UMAC_SIZE       0x20000
/* Address and size of the memory for tables of the host are assumed */
#define WCN7850_CMEM_BASE       0x100000
#define WCN7850_CMEM_SIZE       0x40000
#define WCN7850_CE_BASE         0x1b80000
#define WCN7850_CES             12
#define WCN7850_CE_SIZE         (WCN7850_CES * 0x2000)
#define WCN7850_CE_QUEUE        (64 * KiB)
#define WCN7850_MAX_DESC        32

/* Services of the firmware */
#define WCN7850_SERVICE(group, index)   ((group) << 8 | (index))
#define WCN7850_SERVICE_WMI     WCN7850_SERVICE(1, 0)
#define WCN7850_SERVICE_HTT     WCN7850_SERVICE(3, 0)
#define WCN7850_SERVICES        24
#define WCN7850_ENDPOINTS       9

#define WCN7850_SCAN_CHANNELS   128
#define WCN7850_MAX_MGMT_FRAME  2048

/* The access point: its channel and address */
#define WCN7850_AP_CHANNEL      6
#define WCN7850_AP_FREQ         2437
extern const uint8_t wcn7850_ap_bssid[ETH_ALEN];

/* Virtual interfaces; more than one station is rare */
#define WCN7850_VDEVS           4
/* How the firmware calls the access point */
#define WCN7850_AP_PEER_ID      1
/* Between the description of a packet and the packet, to align the latter */
#define WCN7850_RX_PADDING      2
/* "Decapsulation" of packets: Ethernet with a type, not a length */
#define ETH_DECAP_DIX           2
/* Rings for the host with a count of rounds */
#define WCN7850_DP_LOOPS        9

typedef struct WcnVdev {
    bool up;
    bool associated;                /* has the access point as a peer */
    uint8_t mac[ETH_ALEN];
    uint64_t tx_packets, tx_bytes;
    uint64_t rx_packets, rx_bytes;
} WcnVdev;

typedef struct WcnService {
    uint32_t service;   /* number of the service */
    uint32_t ce;        /* copy engine for its messages to the host */
} WcnService;

typedef struct MhiChannel {
    bool running;
    uint32_t event_ring;
    uint64_t base, size, rp, wp;
} MhiChannel;

struct WcnState {
    PCIDevice parent_obj;

    MemoryRegion bar, mhi_mr, regs_mr;

    /* Which part of the address space of the chip is in the window */
    uint32_t window;

    /* MHI */
    uint32_t mhi[MHI_SIZE / 4];
    uint32_t ee;
    bool ee_event_pending;
    uint64_t cmd_rp;
    MhiChannel chan[MHI_CHANNELS];
    QEMUTimer boot_timer;
    uint8_t fw_version[128];

    /* Control service */
    Fifo8 ipcr_queue;
    uint32_t host_node;
    uint32_t wlfw_client;
    uint32_t mode;
    uint8_t mac[ETH_ALEN];

    /* Rings */
    uint32_t umac[WCN7850_UMAC_SIZE / 4];
    uint32_t ce[WCN7850_CE_SIZE / 4];
    uint32_t shadow[WCN7850_SHADOW_REGS];
    uint32_t ce_out;                /* those with new messages of the host */
    uint32_t ce_loop[WCN7850_CES];
    Fifo8 ce_queue[WCN7850_CES];
    QEMUBH *ring_bh;
    uint32_t cmem[WCN7850_CMEM_SIZE / 4];

    /* Data path */
    WcnVdev vdev[WCN7850_VDEVS];
    uint32_t dp_loop[WCN7850_DP_LOOPS];
    bool enabled;                   /* has power */
    bool suspended;
    bool force_wake;
    /* Ring with empty buffers, and what to write into them */
    struct {
        uint64_t base, head_addr, tail_addr;
        uint32_t size, entry, tail;
        uint32_t buffer_size, packet_offset;
        uint32_t msdu_end_offset, msdu_end_mask;
        uint32_t mpdu_start_offset, mpdu_start_mask;
    } rx;

    /* Messages to the firmware */
    WcnService service[WCN7850_SERVICES];
    uint32_t num_services;
    WcnService ep[WCN7850_ENDPOINTS];
    uint32_t credits_used;

    /* The scan in progress; "channel" is one more than its index */
    struct {
        QEMUTimer timer;
        bool active;
        uint32_t id, requestor, vdev, dwell;
        uint32_t channel, channels;
        uint16_t freq[WCN7850_SCAN_CHANNELS];
    } scan;

    /* The access point */
    char *ssid;
    uint16_t ap_sequence;

    NICState *nic;
    NICConf conf;
};

void wcn7850_mhi_init(WcnState *s);
void wcn7850_mhi_reset(WcnState *s);
/* Whether the host told the chip to wait without the link */
bool wcn7850_mhi_in_m3(WcnState *s);
/* Whether the host gave a buffer for a channel. Put a message into a buffer. */
bool wcn7850_mhi_can_send(WcnState *s, unsigned ch);
bool wcn7850_mhi_send(WcnState *s, unsigned ch, const void *data, size_t len);

void wcn7850_wlfw_reset(WcnState *s);
/* A message from the host arrived on the channel for the IPC router */
void wcn7850_ipcr_receive(WcnState *s, const uint8_t *data, size_t len);
/* The host provided buffers for the IPC router */
void wcn7850_ipcr_ready(WcnState *s);

/* The host starts or stops the actual function of the firmware */
enum { WCN7850_MODE_MISSION = 0, WCN7850_MODE_OFF = 4 };
void wcn7850_set_mode(WcnState *s, unsigned mode);

/* Registers; they return false if there is none at the address */
bool wcn7850_reg_read(WcnState *s, uint32_t addr, uint32_t *value);
bool wcn7850_reg_write(WcnState *s, uint32_t addr, uint32_t value);
void wcn7850_shadow_config(WcnState *s, const uint8_t *addrs, unsigned count);
void wcn7850_shadow_write(WcnState *s, unsigned index, uint32_t value);

/*
 * Rings: @ring and @ptr are the addresses of their registers, @entry is the
 * size of an entry in units of 4 bytes.
 */
bool wcn7850_ring_get(WcnState *s, uint32_t ring, uint32_t ptr, uint32_t *desc,
                      unsigned entry);
/* Tell the host that entries of a ring were used */
void wcn7850_ring_got(WcnState *s, uint32_t ring, uint32_t ptr);
bool wcn7850_ring_has_space(WcnState *s, uint32_t ring, uint32_t ptr,
                            unsigned entry);
bool wcn7850_ring_put(WcnState *s, uint32_t ring, uint32_t ptr,
                      const uint32_t *desc, unsigned entry);

/* Copy engines */
void wcn7850_ce_init(WcnState *s);
void wcn7850_ce_exit(WcnState *s);
void wcn7850_ce_reset(WcnState *s);
void wcn7850_ce_send(WcnState *s, unsigned ce, const void *data, uint32_t len);

/* Messages to and from the services */
void wcn7850_htc_start(WcnState *s);
void wcn7850_htc_receive(WcnState *s, unsigned ce, const uint8_t *data,
                         size_t len);
void wcn7850_htc_send(WcnState *s, unsigned ep, const void *data, size_t len);
/* The firmware has stopped to use the memory of the host */
void wcn7850_htc_suspended(WcnState *s);
int wcn7850_htc_endpoint(WcnState *s, unsigned service);

/* Control of the wireless functions */
void wcn7850_wmi_init(WcnState *s);
void wcn7850_wmi_reset(WcnState *s);
void wcn7850_wmi_start(WcnState *s);
/* A management frame arrived */
void wcn7850_wmi_rx_frame(WcnState *s, unsigned freq, const uint8_t *frame,
                          size_t len);
void wcn7850_wmi_receive(WcnState *s, const uint8_t *data, size_t len);

/* The access point: let it send a beacon, or give it a management frame */
void wcn7850_ap_beacon(WcnState *s);
void wcn7850_ap_receive(WcnState *s, const uint8_t *frame, size_t len);

/* Data path */
void wcn7850_htt_receive(WcnState *s, const uint8_t *data, size_t len);
/* Tell the host which number a station got, or that it is gone */
void wcn7850_htt_peer(WcnState *s, unsigned vdev, unsigned id,
                      const uint8_t *mac, bool present);
void wcn7850_dp_work(WcnState *s);
void wcn7850_dp_reset(WcnState *s);
void wcn7850_dp_receive(WcnState *s, const uint8_t *packet, size_t len);

#endif
