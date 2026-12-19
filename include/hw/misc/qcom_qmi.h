/*
 * Qualcomm control messages (QMI) and their transport, the IPC router (QRTR),
 * for models of processors which offer services
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_QMI_H
#define HW_MISC_QCOM_QMI_H

enum {
    QRTR_DATA = 1,
    QRTR_HELLO = 2,
    QRTR_NEW_SERVER = 4,
    QRTR_RESUME_TX = 7,
};
#define QRTR_PORT_CTRL          0xfffffffe

typedef struct QEMU_PACKED QcomQrtrHeader {
    uint32_t version;
    uint32_t type;
    uint32_t src_node;
    uint32_t src_port;
    uint32_t confirm_rx;
    uint32_t size;
    uint32_t dst_node;
    uint32_t dst_port;
} QcomQrtrHeader;

/* Returns the data of a packet or NULL, and the header in host order */
const uint8_t *qcom_qrtr_parse(const uint8_t *packet, size_t len,
                               QcomQrtrHeader *header);
/* Version and size of @header need not be set */
GByteArray *qcom_qrtr_packet(const QcomQrtrHeader *header, const void *data,
                             size_t len);
/* A packet of the router itself, with up to four arguments */
GByteArray *qcom_qrtr_control(const QcomQrtrHeader *header, uint32_t a,
                              uint32_t b, uint32_t c, uint32_t d);

enum { QMI_REQUEST = 0, QMI_RESPONSE = 2, QMI_INDICATION = 4 };
#define QMI_HEADER_SIZE         7
#define QMI_TLV_RESULT          0x02

/* Returns the TLVs of a message or NULL */
const uint8_t *qcom_qmi_parse(const uint8_t *message, size_t len, uint8_t *type,
                              uint16_t *txn, uint16_t *id);
const uint8_t *qcom_qmi_find_tlv(const uint8_t *tlvs, size_t len, uint8_t type,
                                 size_t *tlv_len);
GByteArray *qcom_qmi_message(uint8_t type, uint16_t txn, uint16_t id,
                             const GByteArray *tlvs);
void qcom_qmi_put_le16(GByteArray *a, uint16_t value);
void qcom_qmi_put_le32(GByteArray *a, uint32_t value);
void qcom_qmi_put_tlv(GByteArray *a, uint8_t type, const void *data,
                      uint16_t len);
void qcom_qmi_put_tlv_le32(GByteArray *a, uint8_t type, uint32_t value);

#endif
