/*
 * Qualcomm control messages (QMI) and their transport, the IPC router (QRTR),
 * for models of processors which offer services
 *
 * The formats are from Linux (net/qrtr, drivers/soc/qcom/qmi_encdec.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/misc/qcom_qmi.h"

const uint8_t *qcom_qrtr_parse(const uint8_t *packet, size_t len,
                               QcomQrtrHeader *header)
{
    QcomQrtrHeader h;

    if (len < sizeof(h)) {
        return NULL;
    }
    memcpy(&h, packet, sizeof(h));
    header->version = le32_to_cpu(h.version);
    header->type = le32_to_cpu(h.type);
    header->src_node = le32_to_cpu(h.src_node);
    header->src_port = le32_to_cpu(h.src_port);
    header->confirm_rx = le32_to_cpu(h.confirm_rx);
    header->size = le32_to_cpu(h.size);
    header->dst_node = le32_to_cpu(h.dst_node);
    header->dst_port = le32_to_cpu(h.dst_port);
    if (header->version != 1 || header->size > len - sizeof(h)) {
        return NULL;
    }
    return packet + sizeof(h);
}

GByteArray *qcom_qrtr_packet(const QcomQrtrHeader *header, const void *data,
                             size_t len)
{
    GByteArray *a = g_byte_array_new();
    const uint8_t zeros[4] = { };
    QcomQrtrHeader h = {
        .version = cpu_to_le32(1),
        .type = cpu_to_le32(header->type),
        .src_node = cpu_to_le32(header->src_node),
        .src_port = cpu_to_le32(header->src_port),
        .confirm_rx = cpu_to_le32(header->confirm_rx),
        .size = cpu_to_le32(len),
        .dst_node = cpu_to_le32(header->dst_node),
        .dst_port = cpu_to_le32(header->dst_port),
    };

    g_byte_array_append(a, (const uint8_t *)&h, sizeof(h));
    g_byte_array_append(a, data, len);
    g_byte_array_append(a, zeros, ROUND_UP(len, 4) - len);
    return a;
}

GByteArray *qcom_qrtr_control(const QcomQrtrHeader *header, uint32_t a,
                              uint32_t b, uint32_t c, uint32_t d)
{
    uint32_t data[] = {
        cpu_to_le32(header->type), cpu_to_le32(a), cpu_to_le32(b),
        cpu_to_le32(c), cpu_to_le32(d),
    };

    return qcom_qrtr_packet(header, data, sizeof(data));
}

const uint8_t *qcom_qmi_parse(const uint8_t *message, size_t len, uint8_t *type,
                              uint16_t *txn, uint16_t *id)
{
    if (len < QMI_HEADER_SIZE) {
        return NULL;
    }
    *type = message[0];
    *txn = lduw_le_p(message + 1);
    *id = lduw_le_p(message + 3);
    return message + QMI_HEADER_SIZE;
}

const uint8_t *qcom_qmi_find_tlv(const uint8_t *tlvs, size_t len, uint8_t type,
                                 size_t *tlv_len)
{
    while (len >= 3) {
        size_t size = lduw_le_p(tlvs + 1);

        if (size > len - 3) {
            return NULL;
        }
        if (tlvs[0] == type) {
            *tlv_len = size;
            return tlvs + 3;
        }
        tlvs += 3 + size;
        len -= 3 + size;
    }
    return NULL;
}

GByteArray *qcom_qmi_message(uint8_t type, uint16_t txn, uint16_t id,
                             const GByteArray *tlvs)
{
    GByteArray *a = g_byte_array_new();

    g_byte_array_append(a, &type, 1);
    qcom_qmi_put_le16(a, txn);
    qcom_qmi_put_le16(a, id);
    qcom_qmi_put_le16(a, tlvs ? tlvs->len : 0);
    if (tlvs) {
        g_byte_array_append(a, tlvs->data, tlvs->len);
    }
    return a;
}

void qcom_qmi_put_le16(GByteArray *a, uint16_t value)
{
    value = cpu_to_le16(value);
    g_byte_array_append(a, (const uint8_t *)&value, sizeof(value));
}

void qcom_qmi_put_le32(GByteArray *a, uint32_t value)
{
    value = cpu_to_le32(value);
    g_byte_array_append(a, (const uint8_t *)&value, sizeof(value));
}

void qcom_qmi_put_tlv(GByteArray *a, uint8_t type, const void *data,
                      uint16_t len)
{
    g_byte_array_append(a, &type, 1);
    qcom_qmi_put_le16(a, len);
    g_byte_array_append(a, data, len);
}

void qcom_qmi_put_tlv_le32(GByteArray *a, uint8_t type, uint32_t value)
{
    value = cpu_to_le32(value);
    qcom_qmi_put_tlv(a, type, &value, sizeof(value));
}
