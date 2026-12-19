/*
 * Qualcomm WCN7850 wireless chip: control service of the firmware
 *
 * The messages are in the QMI format, and travel with the IPC router protocol
 * over one of the MHI channels. With them the host provides the board data, and
 * says how it uses the interface for the actual traffic.
 *
 * The formats are from Linux (ath12k/qmi.c), and from the vendor's driver.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/misc/qcom_qmi.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* Numbers of this chip and of its service. These are assumed. */
#define NODE_ID                 0x20
#define WLFW_PORT               0x4001

/* Service 0x45, version 1, instance 1 */
#define WLFW_SERVICE            0x45
#define WLFW_INSTANCE           (1 | 1 << 8)

enum {
    WLFW_IND_REGISTER = 0x20,
    WLFW_WLAN_MODE = 0x22,
    WLFW_WLAN_CFG = 0x23,
    WLFW_CAP = 0x24,
    WLFW_BDF_DOWNLOAD = 0x25,
    WLFW_MAC_ADDR = 0x33,
    WLFW_HOST_CAP = 0x34,
    WLFW_REQUEST_MEM_IND = 0x35,
    WLFW_RESPOND_MEM = 0x36,
    WLFW_FW_MEM_READY_IND = 0x37,
    WLFW_FW_INIT_DONE_IND = 0x38,
    WLFW_M3_INFO = 0x3c,
    WLFW_QDSS_CONFIG_DOWNLOAD = 0x44,
    WLFW_PCIE_GEN_SWITCH = 0x53,
    WLFW_INI_FILE_DOWNLOAD = 0x56,
};

#define CHIP_ID                 2
#define CHIP_FAMILY             4
/* Not programmed. The host takes the default file then. */
#define BOARD_ID                0xff
#define SOC_ID                  0x40170200

/* Memory of the host for the firmware. The size is assumed. */
#define MEM_TYPE_DDR            1
#define MEM_SIZE                (1 * MiB)

#define PIPE_TO_HOST            1

/*
 * Messages wait for the host to provide buffers. In the queue each has its
 * length, 16 bits, in front.
 */
static void flush_queue(WcnState *s)
{
    while (!fifo8_is_empty(&s->ipcr_queue)) {
        g_autofree uint8_t *message = NULL;
        uint8_t header[2];
        uint32_t len;

        if (!wcn7850_mhi_can_send(s, MHI_IPCR_RX)) {
            return;
        }
        fifo8_pop_buf(&s->ipcr_queue, header, sizeof(header));
        len = lduw_le_p(header);
        message = g_malloc(len);
        fifo8_pop_buf(&s->ipcr_queue, message, len);
        wcn7850_mhi_send(s, MHI_IPCR_RX, message, len);
    }
}

static void send_packet(WcnState *s, const GByteArray *packet)
{
    uint8_t prefix[2];

    if (fifo8_num_free(&s->ipcr_queue) < sizeof(prefix) + packet->len) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: the host doesn't take messages\n",
                      __func__);
        return;
    }
    stw_le_p(prefix, packet->len);
    fifo8_push_all(&s->ipcr_queue, prefix, sizeof(prefix));
    fifo8_push_all(&s->ipcr_queue, packet->data, packet->len);
    flush_queue(s);
}

static void send_control(WcnState *s, unsigned type, uint32_t src_port,
                         uint32_t dst_port, uint32_t a, uint32_t b, uint32_t c,
                         uint32_t d)
{
    QcomQrtrHeader header = {
        .type = type,
        .src_node = NODE_ID,
        .src_port = src_port,
        .dst_node = s->host_node,
        .dst_port = dst_port,
    };
    g_autoptr(GByteArray) packet = qcom_qrtr_control(&header, a, b, c, d);

    send_packet(s, packet);
}

static void send_qmi(WcnState *s, unsigned type, uint16_t txn, uint16_t id,
                     const GByteArray *tlvs)
{
    g_autoptr(GByteArray) message = qcom_qmi_message(type, txn, id, tlvs);
    QcomQrtrHeader header = {
        .type = QRTR_DATA,
        .src_node = NODE_ID,
        .src_port = WLFW_PORT,
        .dst_node = s->host_node,
        .dst_port = s->wlfw_client,
    };
    g_autoptr(GByteArray) packet = qcom_qrtr_packet(&header, message->data,
                                                    message->len);

    trace_wcn7850_qmi(type == QMI_RESPONSE ? "response" : "indication", id,
                      tlvs ? tlvs->len : 0);
    send_packet(s, packet);
}

static void request_memory(WcnState *s)
{
    g_autoptr(GByteArray) a = g_byte_array_new();
    g_autoptr(GByteArray) list = g_byte_array_new();

    g_byte_array_append(list, &(uint8_t) { 1 }, 1);
    qcom_qmi_put_le32(list, MEM_SIZE);
    qcom_qmi_put_le32(list, MEM_TYPE_DDR);
    g_byte_array_append(list, &(uint8_t) { 0 }, 1);
    qcom_qmi_put_tlv(a, 0x01, list->data, list->len);
    send_qmi(s, QMI_INDICATION, 0, WLFW_REQUEST_MEM_IND, a);
}

static void put_capabilities(WcnState *s, GByteArray *a)
{
    const uint32_t chip[] = { cpu_to_le32(CHIP_ID), cpu_to_le32(CHIP_FAMILY) };
    const uint64_t memory[4][2] = {
        { cpu_to_le64(WCN7850_CMEM_BASE), cpu_to_le64(WCN7850_CMEM_SIZE) },
    };

    qcom_qmi_put_tlv(a, 0x10, chip, sizeof(chip));
    qcom_qmi_put_tlv_le32(a, 0x11, BOARD_ID);
    qcom_qmi_put_tlv_le32(a, 0x12, SOC_ID);
    qcom_qmi_put_tlv(a, 0x14, s->fw_version, strlen((char *)s->fw_version));
    qcom_qmi_put_tlv(a, 0x15, &(uint8_t) { 2 }, 1);
    /* Memory which the host can use for tables */
    qcom_qmi_put_tlv(a, 0x1c, memory, sizeof(memory));
}

/* Which copy engines and shadow registers the host uses for what */
static void configure(WcnState *s, const uint8_t *data, size_t len)
{
    size_t size;
    const uint8_t *tlv = qcom_qmi_find_tlv(data, len, 0x12, &size);

    s->num_services = 0;
    for (unsigned i = 0; tlv && i < tlv[0] && 1 + (i + 1) * 12 <= size; i++) {
        const uint8_t *entry = tlv + 1 + i * 12;
        WcnService *service = &s->service[s->num_services];

        if (ldl_le_p(entry + 4) == PIPE_TO_HOST &&
            s->num_services < WCN7850_SERVICES) {
            service->service = ldl_le_p(entry);
            service->ce = ldl_le_p(entry + 8);
            s->num_services++;
        }
    }
    tlv = qcom_qmi_find_tlv(data, len, 0x17, &size);
    if (tlv && size >= 1) {
        wcn7850_shadow_config(s, tlv + 1, MIN(tlv[0], (size - 1) / 4));
    }
}

static void wlfw_request(WcnState *s, const uint8_t *data, size_t len)
{
    g_autoptr(GByteArray) a = g_byte_array_new();
    const uint32_t success = 0;
    const uint8_t *tlv;
    uint16_t txn, id;
    uint8_t type;
    size_t size;

    data = qcom_qmi_parse(data, len, &type, &txn, &id);
    if (!data || type != QMI_REQUEST) {
        return;
    }
    len -= QMI_HEADER_SIZE;
    trace_wcn7850_qmi("request", id, len);

    qcom_qmi_put_tlv(a, QMI_TLV_RESULT, &success, sizeof(success));
    switch (id) {
    case WLFW_CAP:
        put_capabilities(s, a);
        break;
    case WLFW_MAC_ADDR:
        tlv = qcom_qmi_find_tlv(data, len, 0x10, &size);
        if (tlv && size == sizeof(s->mac)) {
            memcpy(s->mac, tlv, sizeof(s->mac));
        }
        break;
    case WLFW_WLAN_MODE:
        tlv = qcom_qmi_find_tlv(data, len, 0x01, &size);
        if (tlv && size == 4) {
            wcn7850_set_mode(s, ldl_le_p(tlv));
        }
        break;
    case WLFW_WLAN_CFG:
        configure(s, data, len);
        break;
    case WLFW_IND_REGISTER:
    case WLFW_HOST_CAP:
    case WLFW_RESPOND_MEM:
    case WLFW_BDF_DOWNLOAD:
    case WLFW_M3_INFO:
    case WLFW_QDSS_CONFIG_DOWNLOAD:
    case WLFW_PCIE_GEN_SWITCH:
    case WLFW_INI_FILE_DOWNLOAD:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn7850: control message 0x%x\n", id);
        break;
    }
    send_qmi(s, QMI_RESPONSE, txn, id, a);

    /* What the firmware wants next */
    switch (id) {
    case WLFW_HOST_CAP:
        request_memory(s);
        break;
    case WLFW_RESPOND_MEM:
        send_qmi(s, QMI_INDICATION, 0, WLFW_FW_MEM_READY_IND, NULL);
        break;
    case WLFW_M3_INFO:
        send_qmi(s, QMI_INDICATION, 0, WLFW_FW_INIT_DONE_IND, NULL);
        break;
    }
}

void wcn7850_ipcr_receive(WcnState *s, const uint8_t *data, size_t len)
{
    QcomQrtrHeader header;

    data = qcom_qrtr_parse(data, len, &header);
    if (!data) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad message\n", __func__);
        return;
    }
    trace_wcn7850_ipcr_receive(header.type, header.src_port, header.dst_port,
                               header.size);

    switch (header.type) {
    case QRTR_HELLO:
        s->host_node = header.src_node;
        send_control(s, QRTR_HELLO, QRTR_PORT_CTRL, QRTR_PORT_CTRL, 0, 0, 0, 0);
        send_control(s, QRTR_NEW_SERVER, QRTR_PORT_CTRL, QRTR_PORT_CTRL,
                     WLFW_SERVICE, WLFW_INSTANCE, NODE_ID, WLFW_PORT);
        break;
    case QRTR_DATA:
        if (header.confirm_rx) {
            send_control(s, QRTR_RESUME_TX, header.dst_port, header.src_port,
                         NODE_ID, header.dst_port, 0, 0);
        }
        if (header.dst_port == WLFW_PORT) {
            s->wlfw_client = header.src_port;
            wlfw_request(s, data, header.size);
        }
        break;
    default:
        /* Services of the host, and clients of them, don't matter here */
        break;
    }
}

void wcn7850_ipcr_ready(WcnState *s)
{
    flush_queue(s);
}

void wcn7850_wlfw_reset(WcnState *s)
{
    fifo8_reset(&s->ipcr_queue);
    s->host_node = 0;
    s->wlfw_client = 0;
}
