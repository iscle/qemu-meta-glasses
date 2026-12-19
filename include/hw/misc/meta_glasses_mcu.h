/*
 * Companion microcontroller of Meta's "greatwhite" and "florian" glasses
 *
 * QEMU interface, on top of the one in meta_stp.h:
 *  + named GPIO input "capture": the capture button, active high
 *  + named GPIO input "isp": starts the loader in the ROM if it is high at
 *    the end of a reset
 *  + named GPIO input "int-level": level of the line which follows. The SoC
 *    holds it low during a reset, and lets go of it then, to get the boot
 *    loader.
 *  + named GPIO output "int": low if the microcontroller is ready
 *  + named GPIO output "charger": high if there is a charger
 *  + qdev property "platform": which firmware the second loader takes, such as
 *    "greatwhite-rt700"
 *  + QOM property "battery-level": charge of the battery in percent
 *  + QOM property "charger": whether there is a charger
 *  + QOM property "temperature": in degrees Celsius
 *  + QOM property "illuminance": ambient light in lux
 *  + QOM properties "heading", "pitch" and "roll": orientation of the head in
 *    degrees; looking to the north, ahead and upright if they are zero
 *  + QOM property "hinge-open": whether the glasses are unfolded
 *  + QOM property "worn": whether somebody wears the glasses
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_META_GLASSES_MCU_H
#define HW_MISC_META_GLASSES_MCU_H

#include "hw/misc/meta_glasses_rom.h"
#include "hw/misc/meta_glasses_spl.h"
#include "hw/misc/led.h"
#include "hw/misc/meta_stp.h"
#include "qom/object.h"

#define TYPE_META_GLASSES_MCU "meta-glasses-mcu"
OBJECT_DECLARE_TYPE(MetaGlassesMcuState, MetaGlassesMcuClass, META_GLASSES_MCU)

struct MetaGlassesMcuClass {
    MetaStpClass parent_class;

    /* Of the parent, for the time after the boot loader */
    uint32_t (*stp_transfer)(SSIPeripheral *dev, uint32_t val);
};

#define META_GLASSES_MCU_SENSORS  17

/* What the touch pad recognizes, by the numbers of its messages */
typedef enum MetaGlassesGesture {
    GESTURE_SWIPE_REAR = 0,
    GESTURE_SWIPE_FRONT = 1,
    GESTURE_SWIPE_UP = 2,
    GESTURE_SWIPE_DOWN = 3,
    GESTURE_TAP = 4,
    GESTURE_2TAP = 5,
    GESTURE_MOVE_START = 6,
    GESTURE_MOVE_UPDATE = 7,
    GESTURE_MOVE_RELEASE = 8,
    GESTURE_2FINGER_TAP = 9,
    GESTURE_3TAP = 10,
    GESTURE_2FINGER_2TAP = 11,
    GESTURE_2FINGER_MOVE_START = 15,
    GESTURE_2FINGER_MOVE_UPDATE = 16,
    GESTURE_2FINGER_MOVE_RELEASE = 17,
    GESTURE_LONG_PRESS_RELEASE = 18,
    GESTURE_2FINGER_LONG_PRESS_RELEASE = 19,
    GESTURE_2FINGER_SWIPE_REAR = 20,
    GESTURE_2FINGER_3TAP = 24,
    GESTURE_PALM_TAP = 25,
    GESTURE_PALM_HOLD_RELEASE = 26,
    GESTURE_TOUCH_DOWN = 27,
    GESTURE_TOUCH_UP = 28,
    GESTURE_LONG_PRESS = 30,
    GESTURE_2FINGER_LONG_PRESS = 31,
    GESTURE_PALM_HOLD = 32,
} MetaGlassesGesture;

/* One direction of a connection carries frames back to back */
typedef struct MetaGlassesMcuStream {
    uint8_t buf[512];
    uint32_t len;
    /* Rest of a frame which is too long */
    uint32_t skip;
    /* Stays the same until a frame sets another one */
    uint16_t type;
} MetaGlassesMcuStream;

typedef struct MetaGlassesMcuSensor {
    bool enabled;
    uint32_t period_us;
    uint32_t latency_us;
    int64_t next;
} MetaGlassesMcuSensor;

/* What the microcontroller executes */
typedef enum MetaGlassesMcuMode {
    MCU_MODE_RESET,
    MCU_MODE_ROM,
    MCU_MODE_SPL,           /* the boot loader, looking at the lines */
    MCU_MODE_SPL_COMMANDS,
    MCU_MODE_FIRMWARE,
} MetaGlassesMcuMode;

struct MetaGlassesMcuState {
    MetaStpState parent_obj;

    qemu_irq int_out;
    QEMUTimer *boot_timer;
    uint32_t mode;
    bool isp;
    bool int_level;
    MetaGlassesRom rom;
    MetaGlassesSpl spl;

    qemu_irq charger_out;
    QEMUTimer *retry_timer;
    QEMUTimer *sensor_timer;
    QEMUTimer *touch_timer;
    QEMUTimer *capture_timer;
    QEMUTimer *led_timer;
    LEDState *led;

    MetaGlassesMcuStream stream[META_STP_CHANNELS];
    /* Whether the connections to the SoC's services are open */
    bool system_open;
    bool gestures_open;
    uint16_t sensor_channel;
    bool sensor_open;

    /* Battery */
    int64_t charge_uah;
    int64_t charge_time;
    bool charger;

    /* Surroundings */
    double temperature;
    double illuminance;
    bool hinge_open;
    bool worn;
    /* Heading, pitch and roll: where the head should be, and is now */
    double target[3];
    double angle[3];
    int64_t motion_time;
    /* What the gyroscope has seen last */
    double gyro_quat[4];
    int64_t gyro_time;
    MetaGlassesMcuSensor sensor[META_GLASSES_MCU_SENSORS];

    /* Touch pad: where the host's pointer is, and what the fingers do */
    uint32_t pointer[2];
    uint32_t buttons;
    uint32_t fingers;
    uint32_t start[2];
    uint32_t last[2];
    int64_t touch_time;
    int64_t move_time;
    bool moving;
    bool held;
    uint32_t taps;
    uint32_t tap_fingers;

    bool capture;
    uint32_t capture_stage;
};

/* Tell the SoC about a gesture without a position */
void meta_glasses_mcu_gesture(MetaGlassesMcuState *s,
                              MetaGlassesGesture gesture);

#endif
