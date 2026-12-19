/*
 * Emulation of the boards of Meta's smart glasses (Qualcomm SAR2130P)
 *
 * "greatwhite" has a display. "florian" is the firmware's name for a family
 * of boards without one. This is the one which it calls "zebra"; the software
 * learns that from the "cdt" partition.
 *
 * Boots the vendor firmware from the first mutable boot stage: pass the raw
 * "xbl" partition image with -bios and an eMMC image, which holds the other
 * partitions, with -drive if=sd,format=raw,file=...
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/qcom_sar2130p.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/split-irq.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/aw2026.h"
#include "hw/misc/meta_glasses_mcu.h"
#include "hw/misc/qcom_tme.h"
#include "hw/net/wcn7850.h"
#include "hw/net/wcn7850_bt.h"
#include "hw/pci-host/qcom_pcie.h"
#include "hw/sd/sd.h"
#include "hw/usb/gadget-host.h"
#include "net/net.h"
#include "system/blockdev.h"
#include "ui/input.h"
#include "standard-headers/linux/input.h"
#include "system/reset.h"
#include "system/address-spaces.h"

/* GPIOs, from the device tree and Meta's boot loader */
#define GPIO_CHARGER_N          6       /* low if there is a charger */
#define GPIO_DEBUG_CABLE_N      11      /* low with a debug cable */
#define GPIO_MCU_REQUEST_N      18
#define GPIO_MCU_HAS_DATA_N     19
#define GPIO_BT_UART_RX         27
#define GPIO_CAPTURE            40      /* the capture button */
#define GPIO_WLAN_EN            45
#define GPIO_BT_EN              46
#define GPIO_PCIE_PERST_N       55
#define GPIO_MCU_INT_N          58
#define GPIO_MCU_CRASH_N        60
#define GPIO_MCU_ISP            94
#define GPIO_BATTERY_OK         117
#define GPIO_VOLUME_UP_N        122

/* GPIO 8 of the power management chip */
#define PMIC_GPIO_MCU_RESET     7

/* A battery which is neither full nor empty */
#define BATTERY_MV              3900

/* Attach one slave address of a PMIC to the first SPMI bus */
static QcomPmicState *meta_glasses_add_pmic(QcomSar2130pState *soc,
                                            const char *type, unsigned sid)
{
    DeviceState *pmic = qdev_new(type);

    object_property_add_child(OBJECT(soc), type, OBJECT(pmic));
    qdev_realize_and_unref(pmic, NULL, &error_fatal);
    qcom_spmi_arb_attach(&soc->spmi, 0, sid, QCOM_PMIC(pmic));
    return QCOM_PMIC(pmic);
}

typedef struct MetaGlassesI2CChip {
    uint8_t se;
    uint8_t addr;
    const char *type;
} MetaGlassesI2CChip;

/* What the boards differ in */
typedef struct MetaGlassesBoard {
    const char *mcu_platform;
    uint32_t jtag_id;
    bool has_panel;
    bool has_volume_up;
    const MetaGlassesI2CChip *i2c_chips;
    unsigned num_i2c_chips;
} MetaGlassesBoard;

typedef struct MetaGlassesMachineClass {
    MachineClass parent_class;

    const MetaGlassesBoard *board;
} MetaGlassesMachineClass;

#define TYPE_META_GLASSES_FAMILY MACHINE_TYPE_NAME("meta-glasses-family")
DECLARE_CLASS_CHECKERS(MetaGlassesMachineClass, META_GLASSES_FAMILY,
                       TYPE_META_GLASSES_FAMILY)

static const MetaGlassesI2CChip greatwhite_i2c_chips[] = {
    { 4, 0x29, "raa491901" },
    { 4, 0x40, "da9172" },
    { 4, 0x64, "op03010" },
    { 5, 0x60, "ktb8399" },
    { 8, 0x4f, "ptn3222" },
    { 8, 0x64, TYPE_AW2026 },
    { 8, 0x75, "rt6160" },
};

static const MetaGlassesBoard greatwhite_board = {
    .mcu_platform = "greatwhite-rt700",
    .jtag_id = SAR2130P_JTAG_ID_579,
    .has_panel = true,
    .has_volume_up = true,
    .i2c_chips = greatwhite_i2c_chips,
    .num_i2c_chips = ARRAY_SIZE(greatwhite_i2c_chips),
};

static const MetaGlassesI2CChip florian_i2c_chips[] = {
    { 5, 0x60, "ktb8399" },
    { 8, 0x4f, "ptn3222" },
    { 8, 0x75, "rt6160" },
    { 10, 0x18, "max77813" },
    { 10, 0x64, TYPE_AW2026 },
};

static const MetaGlassesBoard florian_board = {
    .mcu_platform = "florian-rt700",
    .jtag_id = SAR2130P_JTAG_ID_554,
    .i2c_chips = florian_i2c_chips,
    .num_i2c_chips = ARRAY_SIZE(florian_i2c_chips),
};

/* A bus of a serial engine */
static BusState *meta_glasses_bus(QcomSar2130pState *soc, unsigned se,
                                  const char *bus)
{
    g_autofree char *name = g_strdup_printf("se[%u]", se);
    Object *obj = object_resolve_path_component(OBJECT(soc), name);

    return qdev_get_child_bus(DEVICE(obj), bus);
}

/* The microcontroller, which has a supply of its own */
static DeviceState *meta_glasses_add_mcu(MachineState *machine,
                                         QcomSar2130pState *soc,
                                         DeviceState *pmic)
{
    DeviceState *mcu = qdev_new(TYPE_META_GLASSES_MCU);

    object_property_add_child(OBJECT(machine), "mcu", OBJECT(mcu));
    qdev_prop_set_string(mcu, "platform",
                         META_GLASSES_FAMILY_GET_CLASS(machine)->board->
                         mcu_platform);
    qdev_connect_gpio_out(mcu, 0,
                          qdev_get_gpio_in(soc->tlmm, GPIO_MCU_REQUEST_N));
    qdev_connect_gpio_out_named(mcu, "charger", 0, qemu_irq_invert(
                                qdev_get_gpio_in(soc->tlmm, GPIO_CHARGER_N)));
    ssi_realize_and_unref(mcu, (SSIBus *)meta_glasses_bus(soc, 0, "spi"),
                          &error_fatal);
    qdev_connect_gpio_out(soc->tlmm, GPIO_MCU_HAS_DATA_N,
                          qdev_get_gpio_in(mcu, 0));
    qdev_connect_gpio_out_named(pmic, PM8150_GPIOS, PMIC_GPIO_MCU_RESET,
                                qdev_get_gpio_in_named(mcu, "reset", 0));
    qdev_connect_gpio_out_named(mcu, "int", 0,
                                qdev_get_gpio_in(soc->tlmm, GPIO_MCU_INT_N));
    qdev_connect_gpio_out(soc->tlmm, GPIO_MCU_INT_N,
                          qdev_get_gpio_in_named(mcu, "int-level", 0));
    qdev_connect_gpio_out(soc->tlmm, GPIO_MCU_ISP,
                          qdev_get_gpio_in_named(mcu, "isp", 0));
    qemu_irq_raise(qdev_get_gpio_in(soc->tlmm, GPIO_MCU_CRASH_N));
    return mcu;
}

/*
 * The buttons, as keys of a keyboard. Android ignores the first one, and the
 * capture button is what wakes it from sleep. The arrows and the return key
 * are gestures on the touch pad.
 */
static const struct {
    unsigned key;
    MetaGlassesGesture gesture;
} meta_glasses_gestures[] = {
    { KEY_LEFT, GESTURE_SWIPE_REAR },
    { KEY_RIGHT, GESTURE_SWIPE_FRONT },
    { KEY_UP, GESTURE_SWIPE_UP },
    { KEY_DOWN, GESTURE_SWIPE_DOWN },
    { KEY_ENTER, GESTURE_TAP },
};

static void meta_glasses_key_event(DeviceState *dev, QemuConsole *src,
                                   QemuInputEvent *evt)
{
    QcomSar2130pState *soc = QCOM_SAR2130P(dev);
    DeviceState *pmic = DEVICE(object_resolve_path_component(OBJECT(soc),
                                                             TYPE_PM8150_MAIN));
    Object *machine = qdev_get_machine();
    MetaGlassesMcuState *mcu =
        META_GLASSES_MCU(object_resolve_path_component(machine, "mcu"));
    bool down = evt->key.down;

    switch (evt->key.key) {
    case KEY_POWER:
        qemu_set_irq(qdev_get_gpio_in_named(pmic, PM8150_KEYS,
                                            PM8150_KEY_KPDPWR), down);
        break;
    case KEY_VOLUMEDOWN:
        qemu_set_irq(qdev_get_gpio_in_named(pmic, PM8150_KEYS,
                                            PM8150_KEY_RESIN), down);
        break;
    case KEY_VOLUMEUP:
        if (META_GLASSES_FAMILY_GET_CLASS(machine)->board->has_volume_up) {
            qemu_set_irq(qdev_get_gpio_in(soc->tlmm, GPIO_VOLUME_UP_N), !down);
        }
        break;
    case KEY_WAKEUP:
        qemu_set_irq(qdev_get_gpio_in(soc->tlmm, GPIO_CAPTURE), down);
        qemu_set_irq(qdev_get_gpio_in_named(DEVICE(mcu), "capture", 0), down);
        break;
    default:
        for (int i = 0; down && i < ARRAY_SIZE(meta_glasses_gestures); i++) {
            if (meta_glasses_gestures[i].key == evt->key.key) {
                meta_glasses_mcu_gesture(mcu, meta_glasses_gestures[i].gesture);
            }
        }
        break;
    }
}

static const QemuInputHandler meta_glasses_keys = {
    .name = "glasses' buttons",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = meta_glasses_key_event,
};

static void meta_glasses_init(MachineState *machine)
{
    const MetaGlassesBoard *board =
        META_GLASSES_FAMILY_GET_CLASS(machine)->board;
    QcomSar2130pState *soc = QCOM_SAR2130P(qdev_new(TYPE_QCOM_SAR2130P));
    Pm8150MainState *pmic;
    DriveInfo *emmc;
    PCIDevice *wlan;
    DeviceState *bt, *power, *cable;

    object_property_add_child(OBJECT(machine), "soc", OBJECT(soc));
    pmic = PM8150_MAIN(meta_glasses_add_pmic(soc, TYPE_PM8150_MAIN, 0));
    pm8150_set_adc_input(pmic, PM8150_ADC_VPH_PWR, BATTERY_MV / 3);
    pm8150_set_adc_input(pmic, PM8150_ADC_VBAT_SNS, BATTERY_MV / 3);
    meta_glasses_add_pmic(soc, TYPE_PM8150_REGULATORS, 1);
    object_property_set_link(OBJECT(soc), "dram", OBJECT(machine->ram),
                             &error_fatal);
    qdev_prop_set_uint32(DEVICE(soc), "jtag-id", board->jtag_id);
    qdev_prop_set_bit(DEVICE(soc), "panel", board->has_panel);
    /* The panel is on its side in the glasses. Show what the wearer sees. */
    qdev_prop_set_uint32(DEVICE(soc), "panel-rotation", 270);
    bt = wcn7850_bt_create(OBJECT(machine), &soc->bt_uart);
    /*
     * USB is on the pins for the charger, with a debug cable to a computer.
     * The cable's detection line goes low.
     */
    cable = qdev_new(TYPE_GADGET_HOST);
    object_property_add_child(OBJECT(machine), "usb-cable", OBJECT(cable));
    qdev_realize_and_unref(cable, NULL, &error_fatal);
    soc->usb_host = OBJECT(cable);
    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(soc), "audiodev", machine->audiodev);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(soc), &error_fatal);

    memory_region_add_subregion(get_system_memory(), SAR2130P_DDR_BASE,
                                machine->ram);

    meta_glasses_add_mcu(machine, soc, DEVICE(pmic));
    qdev_connect_gpio_out(cable, 0, qemu_irq_invert(
                              qdev_get_gpio_in(soc->tlmm, GPIO_DEBUG_CABLE_N)));
    qemu_irq_raise(qdev_get_gpio_in(soc->tlmm, GPIO_BATTERY_OK));

    if (board->has_volume_up) {
        qemu_irq_raise(qdev_get_gpio_in(soc->tlmm, GPIO_VOLUME_UP_N));
    }
    qemu_input_handler_activate(
        qemu_input_handler_register(DEVICE(soc), &meta_glasses_keys));

    /* The wireless chip is soldered on */
    wlan = pci_new(PCI_DEVFN(0, 0), TYPE_WCN7850);
    qemu_configure_nic_device(DEVICE(wlan), true, NULL);
    pci_realize_and_unref(wlan, pci_bridge_get_sec_bus(
                              PCI_BRIDGE(&QCOM_PCIE(soc->pcie)->root)),
                          &error_fatal);
    qdev_connect_gpio_out(soc->tlmm, GPIO_PCIE_PERST_N,
                          qdev_get_gpio_in(soc->pcie, 0));
    power = qdev_new(TYPE_SPLIT_IRQ);
    qdev_prop_set_uint32(power, "num-lines", 2);
    qdev_realize_and_unref(power, NULL, &error_fatal);
    qdev_connect_gpio_out(power, 0,
                          qdev_get_gpio_in_named(DEVICE(wlan), "enable", 0));
    qdev_connect_gpio_out(power, 1, qdev_get_gpio_in(soc->pcie, 1));
    qdev_connect_gpio_out(soc->tlmm, GPIO_WLAN_EN, qdev_get_gpio_in(power, 0));
    qdev_connect_gpio_out_named(bt, "tx", 0,
                                qdev_get_gpio_in(soc->tlmm, GPIO_BT_UART_RX));
    qdev_realize_and_unref(bt, NULL, &error_fatal);
    qdev_connect_gpio_out(soc->tlmm, GPIO_BT_EN,
                          qdev_get_gpio_in_named(bt, "enable", 0));

    for (int i = 0; i < board->num_i2c_chips; i++) {
        const MetaGlassesI2CChip *chip = &board->i2c_chips[i];

        i2c_slave_create_simple(I2C_BUS(meta_glasses_bus(soc, chip->se, "i2c")),
                                chip->type, chip->addr);
    }

    emmc = drive_get(IF_SD, 0, 0);
    if (emmc) {
        BusState *bus = qdev_get_child_bus(DEVICE(&soc->sdhc1.sdhci), "sd-bus");
        DeviceState *card = qdev_new(TYPE_EMMC);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(emmc),
                                &error_fatal);
        /* The sizes are assumed. The software uses the last one only. */
        qdev_prop_set_uint64(card, "boot-partition-size", 4 * MiB);
        qdev_prop_set_uint64(card, "rpmb-partition-size", 4 * MiB);
        qdev_prop_set_bit(card, "cmdq", true);
        qdev_realize_and_unref(card, bus, &error_fatal);
    }

    if (machine->firmware) {
        sar2130p_pbl_init(soc, machine->firmware, &error_fatal);
    }
}

static void meta_glasses_reset(MachineState *machine, ResetType type)
{
    qemu_devices_reset(type);
    if (machine->firmware) {
        sar2130p_pbl_run(QCOM_SAR2130P(object_resolve_path_component(
                             OBJECT(machine), "soc")));
    }
}

/*
 * A device for sale. Its fuses enable secure boot with Meta's four root
 * certificates. The key of the eMMC's RPMB partition is programmed, and so is
 * the fuse which says so: TrustZone then keeps the device's state there, such
 * as whether it is locked. The key is the one which TrustZone derives from the
 * TME's made-up secrets.
 */
static GlobalProperty meta_glasses_family_factory[] = {
    { TYPE_QCOM_TME, "secure-boot", "on" },
    { TYPE_QCOM_TME, "oem-root-certs", "4" },
    { TYPE_QCOM_TME, "oem-id", "0x137" },
    { TYPE_QCOM_TME, "rpmb-provisioned", "on" },
    { TYPE_EMMC, "auth-key",
      "fa9cb803840854ffc57862a686871274efab393a32d958b1cb7e34eef46c2b96" },
};

/*
 * The root certificates (the SHA-384 of the four, one after the other), and
 * the identifier of the product which the metadata of the images name
 */
static GlobalProperty greatwhite_factory[] = {
    { TYPE_QCOM_TME, "oem-pk-hash",
      "8144aaef22529e64c2097336d8fa42644a02750fb64e7ad8"
      "6c6f8db7bf78fec43e53f16f0c8bebb0230c74402bdf7364" },
    { TYPE_QCOM_TME, "oem-product-id", "0x8089" },
};

static GlobalProperty florian_factory[] = {
    { TYPE_QCOM_TME, "oem-pk-hash",
      "bed6b5b5cf45396b11ffc18df4c5277d094cbe4a7ec4f2a6"
      "f324b68e2c446f7812e2e390ec9858ef8a694b1154b03650" },
    { TYPE_QCOM_TME, "oem-product-id", "0x8090" },
};

static void meta_glasses_family_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = meta_glasses_init;
    mc->reset = meta_glasses_reset;
    /* The application cores, the always-on processor and the GMU */
    mc->min_cpus = mc->max_cpus = mc->default_cpus = SAR2130P_NUM_CPUS + 2;
    mc->default_ram_size = 2 * GiB;
    mc->default_ram_id = "meta-glasses.ddr";
    machine_add_audiodev_property(mc);
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
}

/* Machine classes do not inherit these properties */
static void meta_glasses_add_props(MachineClass *mc, GlobalProperty *props,
                                   size_t num_props)
{
    compat_props_add(mc->compat_props, meta_glasses_family_factory,
                     G_N_ELEMENTS(meta_glasses_family_factory));
    compat_props_add(mc->compat_props, props, num_props);
}

static void greatwhite_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Meta greatwhite (Qualcomm SAR2130P, 4x Cortex-A55)";
    meta_glasses_add_props(mc, greatwhite_factory,
                           G_N_ELEMENTS(greatwhite_factory));
    META_GLASSES_FAMILY_CLASS(oc)->board = &greatwhite_board;
}

static void florian_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Meta florian (Qualcomm SAR2130P, 4x Cortex-A55)";
    meta_glasses_add_props(mc, florian_factory, G_N_ELEMENTS(florian_factory));
    META_GLASSES_FAMILY_CLASS(oc)->board = &florian_board;
}

static const TypeInfo meta_glasses_types[] = {
    {
        .name = TYPE_META_GLASSES_FAMILY,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .class_size = sizeof(MetaGlassesMachineClass),
        .class_init = meta_glasses_family_class_init,
    }, {
        .name = MACHINE_TYPE_NAME("greatwhite"),
        .parent = TYPE_META_GLASSES_FAMILY,
        .class_init = greatwhite_class_init,
    }, {
        .name = MACHINE_TYPE_NAME("florian"),
        .parent = TYPE_META_GLASSES_FAMILY,
        .class_init = florian_class_init,
    },
};
DEFINE_TYPES(meta_glasses_types)
