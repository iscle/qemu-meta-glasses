/*
 * Qualcomm Hexagon DSP subsystem (QDSP6SS): services of the firmware
 *
 * Linux talks to the firmware of a DSP over G-Link channels:
 *  - the IPC router, with small services to watch and stop the firmware
 *  - remote procedure calls (FastRPC) from programs
 *  - on the audio DSP, the audio framework, and the hand-over of the PCIe link
 *    for times when the application processors sleep
 *
 * The formats are from Linux (drivers/soc/qcom/pdr_interface.c,
 * drivers/remoteproc/qcom_sysmon.c, and from the vendor's kernel
 * drivers/char/adsprpc.c and drivers/pci/controller/pci-msm.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "hw/misc/qcom_qdsp6ss.h"
#include "hw/misc/qcom_qmi.h"
#include "trace.h"

/* Numbers of the channels in the list */
enum { CH_ROUTER, CH_FASTRPC, CH_AUDIO, CH_PCIE };

/* Services behind the IPC router. The numbers of the ports are assumed. */
#define SERVREG_NOTIF_SERVICE   66
#define SERVREG_NOTIF_VERSION   1
#define SERVREG_NOTIF_PORT      0x4001
#define SSCTL_SERVICE           43
#define SSCTL_VERSION           2
#define SSCTL_PORT              0x4002

static const struct {
    uint16_t host;
    uint8_t servreg_instance;
    uint8_t ssctl_instance;
} instances[] = {
    { 2, 74, 0x14 },
    { 5, 76, 0x17 },
};

enum {
    SERVREG_REGISTER_LISTENER = 0x20,
    SERVREG_STATE_UPDATED_ACK = 0x23,
    SERVREG_RESTART_PD = 0x24,
};
#define SERVREG_STATE_UP        0x1fffffff

enum {
    SSCTL_SHUTDOWN = 0x21,
    SSCTL_SHUTDOWN_READY = 0x21,        /* this is an indication */
    SSCTL_SUBSYS_EVENT = 0x23,
    SSCTL_SUBSYS_EVENT_WITH_TID = 0x25,
};

#define QMI_FAILURE             1
#define QMI_ERR_NOT_SUPPORTED   94

static void send_control(QcomQdsp6ssState *s, unsigned type, uint32_t src_port,
                         uint32_t dst_port, uint32_t a, uint32_t b, uint32_t c,
                         uint32_t d)
{
    QcomQrtrHeader header = {
        .type = type,
        .src_node = s->node,
        .src_port = src_port,
        .dst_node = s->apss_node,
        .dst_port = dst_port,
    };
    g_autoptr(GByteArray) packet = qcom_qrtr_control(&header, a, b, c, d);

    qcom_glink_send(&s->glink, CH_ROUTER, packet->data, packet->len);
}

static void send_qmi(QcomQdsp6ssState *s, const QcomQrtrHeader *request,
                     unsigned type, uint16_t txn, uint16_t id,
                     const GByteArray *tlvs)
{
    g_autoptr(GByteArray) message = qcom_qmi_message(type, txn, id, tlvs);
    QcomQrtrHeader header = {
        .type = QRTR_DATA,
        .src_node = s->node,
        .src_port = request->dst_port,
        .dst_node = request->src_node,
        .dst_port = request->src_port,
    };
    g_autoptr(GByteArray) packet = qcom_qrtr_packet(&header, message->data,
                                                    message->len);

    qcom_glink_send(&s->glink, CH_ROUTER, packet->data, packet->len);
}

static void put_result(GByteArray *a, uint16_t error)
{
    uint8_t result[4];

    stw_le_p(result, error ? QMI_FAILURE : 0);
    stw_le_p(result + 2, error);
    qcom_qmi_put_tlv(a, QMI_TLV_RESULT, result, sizeof(result));
}

static void qmi_request(QcomQdsp6ssState *s, const QcomQrtrHeader *header,
                        const uint8_t *data)
{
    g_autoptr(GByteArray) a = g_byte_array_new();
    uint16_t txn, id;
    uint8_t type;

    data = qcom_qmi_parse(data, header->size, &type, &txn, &id);
    if (!data || type != QMI_REQUEST) {
        return;
    }

    if (header->dst_port == SERVREG_NOTIF_PORT) {
        trace_qcom_qdsp6ss_qmi(s->smem.host, SERVREG_NOTIF_SERVICE, id);
        switch (id) {
        case SERVREG_REGISTER_LISTENER:
            /* All parts of the firmware are up, and stay so */
            put_result(a, 0);
            qcom_qmi_put_tlv_le32(a, 0x10, SERVREG_STATE_UP);
            break;
        case SERVREG_STATE_UPDATED_ACK:
            put_result(a, 0);
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "qdsp6ss: service registry message 0x%x\n",
                          id);
            put_result(a, QMI_ERR_NOT_SUPPORTED);
            break;
        }
        send_qmi(s, header, QMI_RESPONSE, txn, id, a);
    } else if (header->dst_port == SSCTL_PORT) {
        trace_qcom_qdsp6ss_qmi(s->smem.host, SSCTL_SERVICE, id);
        switch (id) {
        case SSCTL_SHUTDOWN:
        case SSCTL_SUBSYS_EVENT:
        case SSCTL_SUBSYS_EVENT_WITH_TID:
            put_result(a, 0);
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "qdsp6ss: subsystem control message 0x%x"
                          "\n", id);
            put_result(a, QMI_ERR_NOT_SUPPORTED);
            break;
        }
        send_qmi(s, header, QMI_RESPONSE, txn, id, a);
        if (id == SSCTL_SHUTDOWN) {
            send_qmi(s, header, QMI_INDICATION, 0, SSCTL_SHUTDOWN_READY, NULL);
        }
    }
}

static void send_services(QcomQdsp6ssState *s)
{
    for (size_t i = 0; i < ARRAY_SIZE(instances); i++) {
        if (instances[i].host != s->smem.host) {
            continue;
        }
        send_control(s, QRTR_NEW_SERVER, QRTR_PORT_CTRL, QRTR_PORT_CTRL,
                     SERVREG_NOTIF_SERVICE,
                     SERVREG_NOTIF_VERSION | instances[i].servreg_instance << 8,
                     s->node, SERVREG_NOTIF_PORT);
        send_control(s, QRTR_NEW_SERVER, QRTR_PORT_CTRL, QRTR_PORT_CTRL,
                     SSCTL_SERVICE,
                     SSCTL_VERSION | instances[i].ssctl_instance << 8,
                     s->node, SSCTL_PORT);
    }
}

static void router_receive(void *opaque, const uint8_t *data, size_t len)
{
    QcomQdsp6ssState *s = opaque;
    QcomQrtrHeader header;

    data = qcom_qrtr_parse(data, len, &header);
    if (!data) {
        qemu_log_mask(LOG_GUEST_ERROR, "qdsp6ss: bad router packet\n");
        return;
    }
    trace_qcom_qdsp6ss_qrtr(s->smem.host, header.type, header.src_port,
                            header.dst_port, header.size);
    switch (header.type) {
    case QRTR_HELLO:
        s->apss_node = header.src_node;
        send_control(s, QRTR_HELLO, QRTR_PORT_CTRL, QRTR_PORT_CTRL, 0, 0, 0, 0);
        send_services(s);
        break;
    case QRTR_DATA:
        if (header.confirm_rx) {
            send_control(s, QRTR_RESUME_TX, header.dst_port, header.src_port,
                         s->node, header.dst_port, 0, 0);
        }
        if (header.dst_node == s->node) {
            qmi_request(s, &header, data);
        }
        break;
    default:
        /* The firmware uses no services of Linux here */
        break;
    }
}

typedef struct QEMU_PACKED FastrpcMessage {
    uint32_t pid;
    uint32_t tid;
    uint64_t ctx;
    uint32_t handle;
    uint32_t scalars;
    uint64_t addr;
    uint64_t size;
} FastrpcMessage;

typedef struct QEMU_PACKED FastrpcResponse {
    uint64_t ctx;
    uint32_t result;
    uint32_t reserved;
} FastrpcResponse;

enum {
    FASTRPC_PROCESS_GROUP = 1,
    FASTRPC_UTILITIES = 2,
    FASTRPC_LISTENER = 3,
};
#define AEE_EUNSUPPORTED        20

/*
 * Programs can attach to the firmware and get told that it has no optional
 * features. They can't run code.
 */
static void fastrpc_receive(void *opaque, const uint8_t *data, size_t len)
{
    QcomQdsp6ssState *s = opaque;
    FastrpcMessage message;
    FastrpcResponse response = { };
    uint32_t handle;

    if (len < sizeof(message)) {
        qemu_log_mask(LOG_GUEST_ERROR, "qdsp6ss: short remote call\n");
        return;
    }
    memcpy(&message, data, sizeof(message));
    handle = le32_to_cpu(message.handle);
    trace_qcom_qdsp6ss_fastrpc(s->smem.host, le32_to_cpu(message.pid), handle,
                               le32_to_cpu(message.scalars));
    switch (handle) {
    case FASTRPC_PROCESS_GROUP:
    case FASTRPC_UTILITIES:
        break;
    case FASTRPC_LISTENER:
        /* This returns when the firmware wants something from the program */
        return;
    default:
        response.result = cpu_to_le32(AEE_EUNSUPPORTED);
        break;
    }
    response.ctx = message.ctx;
    qcom_glink_send(&s->glink, CH_FASTRPC, &response, sizeof(response));
}

static void audio_receive(void *opaque, const uint8_t *data, size_t len)
{
    QcomQdsp6ssState *s = opaque;

    qcom_spf_receive(s->audio, data, len);
}

static void audio_send(void *opaque, const void *data, size_t len)
{
    QcomQdsp6ssState *s = opaque;

    qcom_glink_send(&s->glink, CH_AUDIO, data, len);
}

typedef struct QEMU_PACKED PcieHeader {
    uint16_t major;
    uint16_t minor;
    uint16_t id;
    uint16_t sequence;
    uint16_t reply_sequence;
    uint16_t size;
    uint32_t port;
    uint8_t reserved[8];
} PcieHeader;

enum { PCIE_ACK = 0xa, PCIE_COMMAND = 0xc };

/* There is nothing to do for the link while the other processors sleep */
static void pcie_receive(void *opaque, const uint8_t *data, size_t len)
{
    QcomQdsp6ssState *s = opaque;
    struct QEMU_PACKED {
        PcieHeader header;
        uint32_t status;
    } reply = { };

    if (len < sizeof(PcieHeader) + 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "qdsp6ss: short PCIe message\n");
        return;
    }
    memcpy(&reply.header, data, sizeof(reply.header));
    if (le16_to_cpu(reply.header.id) != PCIE_COMMAND) {
        return;
    }
    trace_qcom_qdsp6ss_pcie(le32_to_cpu(reply.header.port),
                            ldl_le_p(data + sizeof(PcieHeader)));
    reply.header.id = cpu_to_le16(PCIE_ACK);
    reply.header.reply_sequence = reply.header.sequence;
    reply.header.size = cpu_to_le16(sizeof(reply.status));
    qcom_glink_send(&s->glink, CH_PCIE, &reply, sizeof(reply));
}

/* The sizes and numbers of buffers are assumed */
static const QcomGlinkService services[] = {
    [CH_ROUTER] = { "IPCRTR", 2048, 16, router_receive },
    [CH_FASTRPC] = { "fastrpcglink-apps-dsp", 64, 64, fastrpc_receive },
    /* Only on the audio DSP: */
    [CH_AUDIO] = { "adsp_apps", 8192, 20, audio_receive },
    [CH_PCIE] = { "pcie_drv", 64, 4, pcie_receive },
};
QEMU_BUILD_BUG_ON(ARRAY_SIZE(services) > QCOM_GLINK_CHANNELS);

void qcom_qdsp6ss_init_services(QcomQdsp6ssState *s)
{
    s->glink.services = services;
    s->glink.num_services = s->audio ? ARRAY_SIZE(services) : CH_AUDIO;
    if (s->audio) {
        s->audio->send = audio_send;
        s->audio->send_opaque = s;
    }
}
