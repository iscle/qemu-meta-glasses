/*
 * Qualcomm QUPv3 GENI (generic interface) serial engine
 *
 * A serial engine runs whatever protocol its microcode implements. The
 * protocols modelled are UART, connected to the "chardev" property, I2C,
 * connected to the bus named "i2c", and SPI, connected to the bus named "spi".
 * SPI is available to the GPI DMA controller only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_CHAR_QCOM_GENI_SE_H
#define HW_CHAR_QCOM_GENI_SE_H

#include "chardev/char-fe.h"
#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_QCOM_GENI_SE "qcom-geni-se"
OBJECT_DECLARE_SIMPLE_TYPE(QcomGeniSeState, QCOM_GENI_SE)

#define QCOM_GENI_SE_SIZE       0x4000
#define QCOM_GENI_FIFO_WORDS    16

struct QcomGeniSeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion *dma;
    AddressSpace dma_as;
    qemu_irq irq;
    CharFrontend chr;
    I2CBus *i2c;
    SSIBus *spi;

    uint32_t regs[QCOM_GENI_SE_SIZE / 4];

    uint32_t tx_fifo[QCOM_GENI_FIFO_WORDS];
    uint32_t tx_words;
    uint32_t tx_left;           /* symbols left to send in this command */

    uint8_t rx_fifo[QCOM_GENI_FIFO_WORDS * 4];
    uint32_t rx_len;
    uint32_t rx_left;           /* bytes left to receive (I2C) */

    bool m_active;
    bool s_active;
    bool i2c_nack;
};

/*
 * Transfers on behalf of the GPI DMA controller, which is connected directly
 * to the sequencer. The I2C one writes @tx_len bytes, if @tx isn't NULL, or
 * else reads @rx_len bytes. With @stretch there is no stop condition after it.
 *
 * Returns: 0, or the bits of the interrupt status register for an error. Then
 * @count is the number of bytes which were acknowledged.
 */
uint32_t qcom_geni_se_gsi_i2c(QcomGeniSeState *s, uint8_t addr,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_len, bool stretch,
                              uint32_t *count);
uint32_t qcom_geni_se_gsi_spi(QcomGeniSeState *s,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_len);

#endif
