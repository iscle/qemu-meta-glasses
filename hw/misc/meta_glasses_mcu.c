/*
 * Companion microcontroller of Meta's "greatwhite" and "florian" glasses
 *
 * An i.MX RT700 looks after the touch pad, the buttons, the sensors, the
 * notification light and the battery, even while the SoC sleeps. This is a
 * model of what the SoC sees of it, the messages over the SPI link; the
 * firmware of the microcontroller does not run. The messages are known from
 * the drivers in the kernel which Meta publishes, from the services and
 * libraries in the firmware of the SoC, and from the microcontroller's own
 * firmware, which the SoC's update carries. The link itself is in
 * hw/misc/meta_stp.c.
 *
 * Two of the channels of the link have formats of their own: registers of the
 * battery gauge, and time stamps. The other ones carry "DataX": frames with
 * the number of a connection, a type and data. Either side opens connections
 * to numbered services of the other one.
 *
 * Audio, the camera's synchronization, the wake word and the messages about
 * the charging case are missing. Their channels don't connect.
 *
 * The boot ROM's serial download is in hw/misc/meta_glasses_rom.c, and the
 * second loader in hw/misc/meta_glasses_spl.c. Property "spl" says whether the
 * flash holds that loader. Without it, the ROM waits for the SoC to install
 * it, as it does when "boot0" is high.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/meta_glasses_mcu.h"
#include "migration/qemu-file-types.h"
#include "migration/vmstate.h"
#include "ui/input.h"
#include "trace.h"

enum {
    CHANNEL_REGISTERS = 15,
    CHANNEL_TIME = 24,
    CHANNEL_GESTURES = 26,
    CHANNEL_SENSORS = 27,
    CHANNEL_SYSTEM = 28,
    CHANNEL_LIGHT = 29,
};

/*
 * DataX. The header of a frame has the length of the rest and the number of
 * the connection, both big endian. Bit 15 of the number says that the sender
 * opened the connection, so that the numbers of both sides don't collide.
 */
#define DATAX_HEADER            4
#define DATAX_LEN_EXTENDED      0x8000  /* there are extension headers */
#define DATAX_LEN_MASK          0x3fff
#define DATAX_OPENER            0x8000
/* An extension header is a byte as follows, an unused one, and a value */
#define DATAX_EXT_MORE          0x80
#define DATAX_EXT_SERVICE       1       /* opens a connection, 0 closes it */
#define DATAX_EXT_TYPE          2
#define DATAX_EXT_ERROR         3
#define DATAX_EXT_TYPE_ONCE     4
#define DATAX_NO_SERVICE        0xc003

#define SERVICE_SYSTEM          500     /* of the SoC */
#define SERVICE_LIGHT           501     /* of the microcontroller */
#define SERVICE_SENSORS         502     /* of the microcontroller */
#define SERVICE_GESTURES        1025    /* of the SoC */

/* The number of the connection to a service of the SoC is arbitrary */
#define SOC_CONNECTION          1
#define RETRY_NS                NANOSECONDS_PER_SECOND

/* The message to the gesture service */
#define GESTURE                 0x00

/* Messages to the system service */
#define SYSTEM_CAPTURE          0x01
#define SYSTEM_HINGE            0x03
#define SYSTEM_CHARGER_ON       0x05
#define SYSTEM_CHARGER_OFF      0x06
#define SYSTEM_DON              0x07
#define SYSTEM_DOFF             0x08
#define SYSTEM_INIT             0x0a
#define SYSTEM_DEVICES          0x16
#define SYSTEM_ALS_LOCATION     0x20
#define SYSTEM_GESTURE          0x53    /* florian */

/* Messages of the light service: an animation, and how long it takes */
#define LIGHT_PLAY              0x0a

/* Messages of the sensor service */
#define SENSOR_IMU_ENABLE       0x0e
#define SENSOR_IMU_DISABLE      0x0f
#define SENSOR_ENABLE           0x18
#define SENSOR_DISABLE          0x19
#define SENSOR_FLUSH            0x1a
#define SENSOR_BATCH            0x1b
#define SENSOR_FLUSHED          0x1c
#define SENSOR_SAMPLE           0x1d
#define SENSOR_IMU_SAMPLES      0x3e

enum {
    SENSOR_IMU = 0,
    SENSOR_ACCEL = 1,
    SENSOR_MAG_UNCAL = 2,
    SENSOR_GYRO = 3,
    SENSOR_LIGHT = 4,
    SENSOR_MAG = 6,
    SENSOR_HEADING = 7,
    SENSOR_LIGHT_FILTERED = 9,
    SENSOR_ORIENTATION = 10,
    SENSOR_ROTATION = 15,
    SENSOR_ROTATION_6DOF = 16,
};
#define SENSOR_PERIOD_US        20000
#define SENSOR_MIN_PERIOD_US    1000

/* The boot loader waits for the SoC, and the firmware takes a while to start */
#define SPL_WAIT_NS             (200 * SCALE_MS)
#define FIRMWARE_START_NS       (100 * SCALE_MS)
/* How long the loader is busy after a packet. Assumed, like the one above. */
#define SPL_BUSY_NS             (50 * SCALE_US)

static uint32_t mcu_millis(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

/*
 * Send a frame. @connection includes DATAX_OPENER if the microcontroller
 * opened it. If @service is not 0, the frame opens the connection.
 */
static bool datax_send(MetaGlassesMcuState *s, unsigned channel,
                       uint16_t connection, uint16_t service, uint8_t ext,
                       uint16_t value, const void *data, size_t len,
                       int64_t delay_ns)
{
    g_autofree uint8_t *frame = g_malloc(DATAX_HEADER + 8 + len);
    uint8_t *p = frame + DATAX_HEADER;
    bool sent;

    if (service) {
        p[0] = DATAX_EXT_SERVICE | DATAX_EXT_MORE;
        p[1] = 0;
        stw_be_p(p + 2, service);
        p += 4;
    }
    p[0] = ext;
    p[1] = 0;
    stw_be_p(p + 2, value);
    p += 4;
    if (len) {
        memcpy(p, data, len);
        p += len;
    }
    stw_be_p(frame, DATAX_LEN_EXTENDED | (p - frame - DATAX_HEADER));
    stw_be_p(frame + 2, connection);
    sent = meta_stp_send(META_STP(s), channel, frame, p - frame, delay_ns);
    trace_meta_glasses_mcu_send(channel, connection, service, ext, value, len,
                                sent);
    return sent;
}

/*
 * Battery. The capacity is that of the glasses; the currents and the voltage
 * of the open circuit are plausible but made up. Runs in virtual time.
 */
#define BATTERY_REGISTERS       0xba77
#define BATTERY_CAPACITY_UAH    248000
#define BATTERY_DISCHARGE_UA    (-80000)
#define BATTERY_CHARGE_UA       250000
#define BATTERY_RESISTANCE_MOHM 250
#define BATTERY_HEALTH_GOOD     7
#define THERMISTOR_REGISTERS    0x7e57

static int battery_current_ua(MetaGlassesMcuState *s)
{
    if (!s->charger) {
        return s->charge_uah > 0 ? BATTERY_DISCHARGE_UA : 0;
    }
    return s->charge_uah < BATTERY_CAPACITY_UAH ? BATTERY_CHARGE_UA : 0;
}

/* Account for the time since the last call */
static void battery_update(MetaGlassesMcuState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    int64_t uah = battery_current_ua(s) * (now - s->charge_time) / 3600000;

    if (uah) {
        s->charge_uah = MIN(MAX(s->charge_uah + uah, 0), BATTERY_CAPACITY_UAH);
        s->charge_time = now;
    }
}

static unsigned battery_level(MetaGlassesMcuState *s)
{
    battery_update(s);
    return (s->charge_uah * 100 + BATTERY_CAPACITY_UAH / 2) /
           BATTERY_CAPACITY_UAH;
}

static int battery_ocv_uv(MetaGlassesMcuState *s)
{
    static const uint16_t mv[] = {
        3300, 3690, 3740, 3770, 3800, 3840, 3890, 3970, 4080, 4180, 4350
    };
    int64_t pos = s->charge_uah * 1000 * (ARRAY_SIZE(mv) - 1) /
                  BATTERY_CAPACITY_UAH;
    unsigned i = MIN(pos / 1000, ARRAY_SIZE(mv) - 2);

    return mv[i] * 1000 + (mv[i + 1] - mv[i]) * (int)(pos - i * 1000);
}

static int battery_voltage_uv(MetaGlassesMcuState *s)
{
    return battery_ocv_uv(s) +
           battery_current_ua(s) / 1000 * BATTERY_RESISTANCE_MOHM;
}

static int battery_power_uw(MetaGlassesMcuState *s)
{
    return battery_voltage_uv(s) / 1000 * (battery_current_ua(s) / 1000);
}

/* Registers of the gauge, by the names in Meta's "metabattery" driver */
#define BATTERY_MIX_SOC         29
#define BATTERY_REP_SOC         58
#define BATTERY_IS_FULL         72
#define BATTERY_BATCH           136
#define BATTERY_CAPACITY        200
#define BATTERY_CHARGE_COUNTER  201
#define BATTERY_CHARGE_FULL     202
#define BATTERY_VOLTAGE_NOW     203
#define BATTERY_VOLTAGE_REP     204
#define BATTERY_VOLTAGE_AVG     205
#define BATTERY_VOLTAGE_OCV     206
#define BATTERY_CURRENT_NOW     207
#define BATTERY_CURRENT_REP     208
#define BATTERY_TEMP            212
#define BATTERY_HEALTH          220
#define BATTERY_PRESENT         223

#define BATTERY_BATCH_SIZE      37

static size_t battery_read(MetaGlassesMcuState *s, unsigned reg, uint8_t *data)
{
    unsigned level = battery_level(s);
    bool full = s->charge_uah >= BATTERY_CAPACITY_UAH;
    int temperature = lrint(s->temperature * 10);
    uint32_t val = 0;

    switch (reg) {
    case BATTERY_BATCH:
        data[0] = level;
        stw_le_p(data + 1, temperature);
        data[3] = level;
        data[4] = level;
        data[5] = BATTERY_HEALTH_GOOD;
        stl_le_p(data + 6, battery_voltage_uv(s));
        stl_le_p(data + 10, battery_ocv_uv(s));
        stl_le_p(data + 14, BATTERY_CAPACITY_UAH);
        stl_le_p(data + 18, battery_current_ua(s));
        stl_le_p(data + 22, battery_current_ua(s));
        stl_le_p(data + 26, battery_power_uw(s));
        stl_le_p(data + 30, s->charge_uah);
        stw_le_p(data + 34, 0);                 /* cycles */
        data[36] = full;
        return BATTERY_BATCH_SIZE;
    case BATTERY_CAPACITY:
    case BATTERY_MIX_SOC:
    case BATTERY_REP_SOC:
        val = level;
        break;
    case BATTERY_IS_FULL:
        val = full;
        break;
    case BATTERY_CHARGE_COUNTER:
        val = s->charge_uah;
        break;
    case BATTERY_CHARGE_FULL:
        val = BATTERY_CAPACITY_UAH;
        break;
    case BATTERY_VOLTAGE_NOW:
    case BATTERY_VOLTAGE_REP:
    case BATTERY_VOLTAGE_AVG:
        val = battery_voltage_uv(s);
        break;
    case BATTERY_VOLTAGE_OCV:
        val = battery_ocv_uv(s);
        break;
    case BATTERY_CURRENT_NOW:
    case BATTERY_CURRENT_REP:
        val = battery_current_ua(s);
        break;
    case BATTERY_TEMP:
        val = temperature;
        break;
    case BATTERY_HEALTH:
        val = BATTERY_HEALTH_GOOD;
        break;
    case BATTERY_PRESENT:
        val = 1;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: battery register %u\n", __func__, reg);
        break;
    }
    stl_le_p(data, val);
    return 4;
}

/*
 * A request for registers, and the reply, little endian:
 *
 *  0  checksum, not used       8  flags
 *  1  space of registers      10  device
 *  3  sequence number         12  register
 *  4  length from offset 8    14  whether this is a read
 *  6  reserved                15  length of the data
 *                             19  data
 */
#define REG_HEADER              8
#define REG_PAYLOAD             11
#define REG_FLAG_LENGTH         0x20

static size_t mcu_register_request(MetaGlassesMcuState *s,
                                   const uint8_t *buf, size_t len)
{
    uint8_t reply[REG_HEADER + REG_PAYLOAD + BATTERY_BATCH_SIZE] = { 0 };
    size_t size, n = 4;
    uint16_t space, reg;
    bool read;

    if (len < REG_HEADER) {
        return 0;
    }
    size = REG_HEADER + lduw_le_p(buf + 4);
    if (size < REG_HEADER + REG_PAYLOAD ||
        size > sizeof(((MetaGlassesMcuStream *)0)->buf)) {
        return len;
    }
    if (len < size) {
        return 0;
    }
    space = lduw_le_p(buf + 1);
    reg = lduw_le_p(buf + 12);
    read = buf[14];
    memcpy(reply, buf, REG_HEADER + REG_PAYLOAD);
    if (!read) {
        /* Nothing that software sets has an effect */
        n = MIN(size - REG_HEADER - REG_PAYLOAD, 4);
        memcpy(reply + REG_HEADER + REG_PAYLOAD,
               buf + REG_HEADER + REG_PAYLOAD, n);
    } else if (space == BATTERY_REGISTERS) {
        n = battery_read(s, reg, reply + REG_HEADER + REG_PAYLOAD);
    } else if (space == THERMISTOR_REGISTERS) {
        stl_le_p(reply + REG_HEADER + REG_PAYLOAD,
                 lrint(s->temperature * 1000));
    }
    trace_meta_glasses_mcu_register(space, reg, read,
                                    ldl_le_p(reply + REG_HEADER + REG_PAYLOAD));
    stw_le_p(reply + 4, REG_PAYLOAD + n);
    stw_le_p(reply + 8, REG_FLAG_LENGTH);
    stl_le_p(reply + 15, n);
    meta_stp_send(META_STP(s), CHANNEL_REGISTERS, reply,
                  REG_HEADER + REG_PAYLOAD + n, 0);
    return size;
}

/* The system service of the SoC, which the microcontroller reports to */
static void mcu_system_send(MetaGlassesMcuState *s, uint16_t type,
                            const void *data, size_t len)
{
    if (s->system_open) {
        datax_send(s, CHANNEL_SYSTEM, SOC_CONNECTION | DATAX_OPENER, 0,
                   DATAX_EXT_TYPE, type, data, len, 0);
    }
}

/* An event with a time stamp. The unit of the time is assumed. */
static void mcu_system_event(MetaGlassesMcuState *s, uint16_t type,
                             uint8_t event)
{
    uint8_t msg[5] = { event };

    stl_le_p(msg + 1, mcu_millis());
    mcu_system_send(s, type, msg, sizeof(msg));
}

static bool mcu_outdoors(MetaGlassesMcuState *s)
{
    return s->illuminance >= 2000;
}

#define HINGE_CLOSED            0
#define HINGE_OPEN              6

static void mcu_system_connect(MetaGlassesMcuState *s)
{
    /* The charging case is not there, and all devices are fine */
    uint8_t init[31] = { 0 }, devices[6] = { 0 };

    init[0] = 0;                                /* the power switch is on */
    init[2] = s->hinge_open ? HINGE_OPEN : HINGE_CLOSED;
    init[3] = s->worn ? SYSTEM_DON : SYSTEM_DOFF;
    init[4] = mcu_outdoors(s);
    s->system_open = datax_send(s, CHANNEL_SYSTEM,
                                SOC_CONNECTION | DATAX_OPENER,
                                SERVICE_SYSTEM, DATAX_EXT_TYPE, SYSTEM_INIT,
                                init, sizeof(init), 0);
    mcu_system_send(s, SYSTEM_DEVICES, devices, sizeof(devices));
    if (s->charger) {
        mcu_system_send(s, SYSTEM_CHARGER_ON, NULL, 0);
    }
}

static void mcu_retry(void *opaque)
{
    MetaGlassesMcuState *s = opaque;

    if (!s->system_open &&
        meta_stp_connected(META_STP(s), CHANNEL_SYSTEM)) {
        mcu_system_connect(s);
    }
}

/* The notification light. The animations are not modelled. */
#define LIGHT_NS                NANOSECONDS_PER_SECOND

static void mcu_light_off(void *opaque)
{
    MetaGlassesMcuState *s = opaque;

    led_set_intensity(s->led, 0);
}

static void mcu_light_play(MetaGlassesMcuState *s, uint16_t connection,
                           uint8_t animation, uint8_t brightness)
{
    uint8_t reply[5] = { animation };

    trace_meta_glasses_mcu_light(animation, brightness);
    led_set_intensity(s->led, 100);
    timer_mod(s->led_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + LIGHT_NS);
    stl_le_p(reply + 1, LIGHT_NS / SCALE_MS);
    datax_send(s, CHANNEL_LIGHT, connection, 0, DATAX_EXT_TYPE, LIGHT_PLAY,
               reply, sizeof(reply), 0);
}

/*
 * Motion. The device's axes are Android's: x to the right, y up and z to the
 * wearer. Those of the world are east, north and up. Quaternions are x, y, z
 * and w, and take the device to the world.
 */
#define SLEW_DEG_PER_S          180.0

static void quat_mul(double r[4], const double a[4], const double b[4])
{
    double t[4] = {
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    };

    memcpy(r, t, sizeof(t));
}

static void quat_axis(double q[4], int axis, double degrees)
{
    double half = degrees * M_PI / 360;

    memset(q, 0, 4 * sizeof(q[0]));
    q[axis] = sin(half);
    q[3] = cos(half);
}

static void motion_quat(MetaGlassesMcuState *s, double q[4])
{
    double pitch[4], roll[4];

    quat_axis(q, 2, -s->angle[0]);
    quat_axis(pitch, 0, 90 + s->angle[1]);
    quat_axis(roll, 2, -s->angle[2]);
    quat_mul(q, q, pitch);
    quat_mul(q, q, roll);
}

/* A vector of the world as the device sees it */
static void motion_vector(MetaGlassesMcuState *s, double east, double north,
                          double up, float out[3])
{
    double q[4], inv[4], v[4] = { east, north, up, 0 };

    motion_quat(s, q);
    for (int i = 0; i < 3; i++) {
        inv[i] = -q[i];
    }
    inv[3] = q[3];
    quat_mul(v, inv, v);
    quat_mul(v, v, q);
    for (int i = 0; i < 3; i++) {
        out[i] = v[i];
    }
}

/* Turn the head to where it should be, at a speed which a head can do */
static void motion_update(MetaGlassesMcuState *s, int64_t now)
{
    double max = SLEW_DEG_PER_S * (now - s->motion_time) /
                 NANOSECONDS_PER_SECOND;

    for (int i = 0; i < 3; i++) {
        double diff = remainder(s->target[i] - s->angle[i], 360);

        s->angle[i] += fmin(fmax(diff, -max), max);
        if (s->angle[i] != s->target[i] && fabs(diff) <= max) {
            s->angle[i] = s->target[i];
        }
    }
    s->motion_time = now;
}

static void motion_gyro(MetaGlassesMcuState *s, int64_t now, float out[3])
{
    double q[4], diff[4], angle, scale = 0;
    double dt = (double)(now - s->gyro_time) / NANOSECONDS_PER_SECOND;

    motion_quat(s, q);
    for (int i = 0; i < 3; i++) {
        diff[i] = -s->gyro_quat[i];
    }
    diff[3] = s->gyro_quat[3];
    quat_mul(diff, diff, q);
    angle = 2 * acos(fmin(fabs(diff[3]), 1));
    if (angle > 1e-9 && dt > 0) {
        scale = angle / sin(angle / 2) / dt * (diff[3] < 0 ? -1 : 1);
    }
    for (int i = 0; i < 3; i++) {
        out[i] = diff[i] * scale;
    }
    memcpy(s->gyro_quat, q, sizeof(q));
    s->gyro_time = now;
}

static void put_float(uint8_t *p, float v)
{
    uint32_t bits;

    memcpy(&bits, &v, sizeof(bits));
    stl_le_p(p, bits);
}

static void mcu_sensor_sample(MetaGlassesMcuState *s, unsigned id, int64_t now)
{
    MetaGlassesMcuSensor *sensor = &s->sensor[id];
    uint8_t msg[2 + 44] = { 0 };
    size_t len = 12;
    unsigned type = SENSOR_SAMPLE, num = 3;
    float v[7] = { 0 };
    double q[4];

    motion_update(s, now);
    switch (id) {
    case SENSOR_IMU:
        motion_vector(s, 0, 0, 9.80665, &v[0]);
        motion_gyro(s, now, &v[3]);
        v[6] = s->temperature;
        break;
    case SENSOR_ACCEL:
        motion_vector(s, 0, 0, 9.80665, v);
        break;
    case SENSOR_GYRO:
        motion_gyro(s, now, v);
        break;
    case SENSOR_MAG:
    case SENSOR_MAG_UNCAL:
        /* The field of the earth at middle latitudes in microtesla */
        motion_vector(s, 0, 22, -42, v);
        break;
    case SENSOR_LIGHT:
    case SENSOR_LIGHT_FILTERED:
        /* The meaning of the other values is not known */
        v[0] = v[1] = v[2] = s->illuminance;
        break;
    case SENSOR_HEADING:
        v[0] = fmod(s->angle[0] + 360, 360);
        v[1] = 5;                               /* accuracy */
        num = 2;
        break;
    case SENSOR_ORIENTATION:
        v[0] = fmod(s->angle[0] + 360, 360);
        v[1] = s->angle[1];
        v[2] = s->angle[2];
        break;
    case SENSOR_ROTATION:
    case SENSOR_ROTATION_6DOF:
        motion_quat(s, q);
        for (int i = 0; i < 4; i++) {
            v[i] = q[i];
        }
        num = 4;
        break;
    default:
        /* Never has samples */
        return;
    }

    if (id == SENSOR_IMU) {
        type = SENSOR_IMU_SAMPLES;
        stw_le_p(msg, 1);                       /* samples */
        for (int i = 0; i < 7; i++) {
            put_float(msg + 10 + i * 4, v[i]);
        }
        stq_le_p(msg + 38, now);
        len = 46;
    } else {
        stl_le_p(msg, id);
        stq_le_p(msg + 4, now);
        for (int i = 0; i < num; i++) {
            put_float(msg + len, v[i]);
            len += 4;
        }
    }
    datax_send(s, CHANNEL_SENSORS, s->sensor_channel, 0, DATAX_EXT_TYPE, type,
               msg, len, sensor->latency_us * 1000LL);
}

static void mcu_sensors_schedule(MetaGlassesMcuState *s)
{
    int64_t next = INT64_MAX;

    for (int i = 0; i < META_GLASSES_MCU_SENSORS; i++) {
        if (s->sensor[i].enabled) {
            next = MIN(next, s->sensor[i].next);
        }
    }
    if (s->sensor_open && next != INT64_MAX) {
        timer_mod(s->sensor_timer, next);
    } else {
        timer_del(s->sensor_timer);
    }
}

static void mcu_sensors_timer(void *opaque)
{
    MetaGlassesMcuState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int i = 0; i < META_GLASSES_MCU_SENSORS; i++) {
        MetaGlassesMcuSensor *sensor = &s->sensor[i];

        if (sensor->enabled && sensor->next <= now) {
            mcu_sensor_sample(s, i, now);
            sensor->next += sensor->period_us * 1000LL;
            if (sensor->next <= now) {
                sensor->next = now + sensor->period_us * 1000LL;
            }
        }
    }
    mcu_sensors_schedule(s);
}

static void mcu_sensor_enable(MetaGlassesMcuState *s, unsigned id, bool enable)
{
    MetaGlassesMcuSensor *sensor = &s->sensor[id];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (enable && !sensor->enabled) {
        sensor->next = now + sensor->period_us * 1000LL;
        if (id == SENSOR_GYRO || id == SENSOR_IMU) {
            motion_update(s, now);
            motion_quat(s, s->gyro_quat);
            s->gyro_time = now;
        }
    }
    sensor->enabled = enable;
    mcu_sensors_schedule(s);
}

static void mcu_sensors_reset(MetaGlassesMcuState *s)
{
    s->sensor_open = false;
    for (int i = 0; i < META_GLASSES_MCU_SENSORS; i++) {
        s->sensor[i].enabled = false;
        s->sensor[i].period_us = SENSOR_PERIOD_US;
        s->sensor[i].latency_us = 0;
    }
    timer_del(s->sensor_timer);
}

static void mcu_sensor_message(MetaGlassesMcuState *s, uint16_t type,
                               const uint8_t *data, size_t len)
{
    uint32_t id = SENSOR_IMU;
    uint8_t reply[8];

    if (type != SENSOR_IMU_ENABLE && type != SENSOR_IMU_DISABLE) {
        if (len < 12 || ldl_le_p(data) >= META_GLASSES_MCU_SENSORS) {
            return;
        }
        id = ldl_le_p(data);
    }
    trace_meta_glasses_mcu_sensor(type, id, len < 12 ? 0 : ldl_le_p(data + 4),
                                  len < 12 ? 0 : ldl_le_p(data + 8));
    switch (type) {
    case SENSOR_IMU_ENABLE:
        /* The settings are not known in full. Always at the default rate. */
    case SENSOR_ENABLE:
        mcu_sensor_enable(s, id, true);
        break;
    case SENSOR_IMU_DISABLE:
    case SENSOR_DISABLE:
        mcu_sensor_enable(s, id, false);
        break;
    case SENSOR_BATCH:
        s->sensor[id].period_us = MAX(ldl_le_p(data + 4),
                                      SENSOR_MIN_PERIOD_US);
        s->sensor[id].latency_us = ldl_le_p(data + 8);
        s->sensor[id].next = MIN(s->sensor[id].next,
                                 qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 s->sensor[id].period_us * 1000LL);
        mcu_sensors_schedule(s);
        break;
    case SENSOR_FLUSH:
        stl_le_p(reply, id);
        stl_le_p(reply + 4, SENSOR_FLUSH);
        datax_send(s, CHANNEL_SENSORS, s->sensor_channel, 0, DATAX_EXT_TYPE,
                   SENSOR_FLUSHED, reply, sizeof(reply), 0);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: message %u\n", __func__, type);
        break;
    }
}

/*
 * The touch pad on the temple. Its surface is the one of the display for an
 * absolute pointer of the host: left is the rear and right is the front. The
 * left button puts one finger on it, the right one two, the middle one the
 * palm of the hand. The wheel swipes.
 *
 * The thresholds are the defaults in the microcontroller's firmware, but the
 * pressure and the time between the two taps of a double one are assumed.
 */
#define TOUCH_MAX_X             255
#define TOUCH_MAX_Y             70      /* at the top */
#define TOUCH_PRESSURE          500
#define TOUCH_PALM              5       /* instead of a number of fingers */
#define TOUCH_MOVE              20
#define TOUCH_2FINGER_MOVE      15
#define TOUCH_SWIPE             20
#define TOUCH_SWIPE_NS          (800 * SCALE_MS)
#define TOUCH_HOLD_NS           (700 * SCALE_MS)
#define TOUCH_PALM_HOLD_NS      (50 * SCALE_MS)
#define TOUCH_TAP_NS            (250 * SCALE_MS)
#define TOUCH_UPDATE_NS         (33 * SCALE_MS)
#define TOUCH_MAX_TAPS          2

void meta_glasses_mcu_gesture(MetaGlassesMcuState *s,
                              MetaGlassesGesture gesture)
{
    uint8_t msg[13] = { gesture };
    size_t len = 5;
    /* The second finger is a bit further back */
    unsigned x = s->last[0], y = s->last[1], x2 = x > 60 ? x - 50 : x + 50;

    stl_le_p(msg + 1, mcu_millis());
    switch (gesture) {
    case GESTURE_MOVE_START:
    case GESTURE_MOVE_UPDATE:
    case GESTURE_MOVE_RELEASE:
        msg[5] = x;
        msg[6] = y;
        stw_le_p(msg + 7, TOUCH_PRESSURE);
        len = 9;
        break;
    case GESTURE_2FINGER_MOVE_START:
    case GESTURE_2FINGER_MOVE_UPDATE:
    case GESTURE_2FINGER_MOVE_RELEASE:
        msg[5] = x;
        msg[6] = y;
        msg[7] = x2;
        msg[8] = y;
        stw_le_p(msg + 9, TOUCH_PRESSURE);
        stw_le_p(msg + 11, TOUCH_PRESSURE);
        len = 13;
        break;
    case GESTURE_TOUCH_DOWN:
    case GESTURE_TOUCH_UP:
        msg[5] = MIN(s->fingers, 2);
        msg[6] = x;
        msg[7] = y;
        if (s->fingers > 1) {
            msg[8] = x2;
            msg[9] = y;
        }
        len = 10;
        break;
    default:
        break;
    }
    trace_meta_glasses_mcu_gesture(gesture, x, y);
    /*
     * Gone if nobody listens. The first one opens the connection. The software
     * of florian has no gesture service; its system service takes them.
     */
    if (!meta_stp_connected(META_STP(s), CHANNEL_GESTURES)) {
        mcu_system_send(s, SYSTEM_GESTURE, msg, len);
    } else {
        datax_send(s, CHANNEL_GESTURES, SOC_CONNECTION | DATAX_OPENER,
                   s->gestures_open ? 0 : SERVICE_GESTURES, DATAX_EXT_TYPE,
                   GESTURE, msg, len, 0);
        s->gestures_open = true;
    }
}

static void touch_taps_done(MetaGlassesMcuState *s)
{
    static const uint8_t taps[2][TOUCH_MAX_TAPS] = {
        { GESTURE_TAP, GESTURE_2TAP },
        { GESTURE_2FINGER_TAP, GESTURE_2FINGER_2TAP },
    };

    if (s->taps) {
        meta_glasses_mcu_gesture(s, s->tap_fingers == TOUCH_PALM ?
                                 GESTURE_PALM_TAP :
                                 taps[s->tap_fingers - 1][s->taps - 1]);
        s->taps = 0;
    }
}

static void touch_timer(void *opaque)
{
    MetaGlassesMcuState *s = opaque;

    if (!s->fingers) {
        touch_taps_done(s);
    } else if (!s->moving) {
        touch_taps_done(s);
        s->held = true;
        meta_glasses_mcu_gesture(s, s->fingers == 1 ? GESTURE_LONG_PRESS :
                                 s->fingers == 2 ? GESTURE_2FINGER_LONG_PRESS :
                                 GESTURE_PALM_HOLD);
    }
}

static void touch_down(MetaGlassesMcuState *s, unsigned fingers)
{
    s->touch_time = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (s->taps && s->tap_fingers != fingers) {
        touch_taps_done(s);
    }
    s->fingers = fingers;
    s->moving = false;
    s->held = false;
    memcpy(s->start, s->pointer, sizeof(s->start));
    memcpy(s->last, s->pointer, sizeof(s->last));
    meta_glasses_mcu_gesture(s, GESTURE_TOUCH_DOWN);
    timer_mod(s->touch_timer, s->touch_time +
              (fingers == TOUCH_PALM ? TOUCH_PALM_HOLD_NS : TOUCH_HOLD_NS));
}

static void touch_move(MetaGlassesMcuState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool two = s->fingers == 2;

    if (s->held || s->fingers == TOUCH_PALM) {
        return;
    }
    if (!s->moving) {
        int distance = two ? TOUCH_2FINGER_MOVE : TOUCH_MOVE;

        if (abs((int)s->pointer[0] - (int)s->start[0]) < distance &&
            abs((int)s->pointer[1] - (int)s->start[1]) < distance) {
            return;
        }
        touch_taps_done(s);
        timer_del(s->touch_timer);
        s->moving = true;
        meta_glasses_mcu_gesture(s, two ? GESTURE_2FINGER_MOVE_START :
                                 GESTURE_MOVE_START);
    } else if (now < s->move_time + TOUCH_UPDATE_NS) {
        return;
    }
    memcpy(s->last, s->pointer, sizeof(s->last));
    s->move_time = now;
    meta_glasses_mcu_gesture(s, two ? GESTURE_2FINGER_MOVE_UPDATE :
                             GESTURE_MOVE_UPDATE);
}

static void touch_up(MetaGlassesMcuState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int dx = (int)s->pointer[0] - (int)s->start[0];
    int dy = (int)s->pointer[1] - (int)s->start[1];
    bool two = s->fingers == 2;
    unsigned fingers = s->fingers;

    memcpy(s->last, s->pointer, sizeof(s->last));
    timer_del(s->touch_timer);
    if (s->moving) {
        meta_glasses_mcu_gesture(s, two ? GESTURE_2FINGER_MOVE_RELEASE :
                                 GESTURE_MOVE_RELEASE);
        if (now < s->touch_time + TOUCH_SWIPE_NS &&
            (abs(dx) >= TOUCH_SWIPE || abs(dy) >= TOUCH_SWIPE)) {
            unsigned swipe = two ? GESTURE_2FINGER_SWIPE_REAR :
                             GESTURE_SWIPE_REAR;

            if (abs(dx) >= abs(dy)) {
                swipe += dx > 0 ? GESTURE_SWIPE_FRONT : GESTURE_SWIPE_REAR;
            } else {
                swipe += dy > 0 ? GESTURE_SWIPE_UP : GESTURE_SWIPE_DOWN;
            }
            meta_glasses_mcu_gesture(s, swipe);
        }
    } else if (s->held) {
        meta_glasses_mcu_gesture(s, two ? GESTURE_2FINGER_LONG_PRESS_RELEASE :
                                 fingers == 1 ? GESTURE_LONG_PRESS_RELEASE :
                                 GESTURE_PALM_HOLD_RELEASE);
    } else {
        s->taps++;
        s->tap_fingers = fingers;
    }
    meta_glasses_mcu_gesture(s, GESTURE_TOUCH_UP);
    s->fingers = 0;
    if (s->taps == TOUCH_MAX_TAPS || (s->taps && fingers == TOUCH_PALM)) {
        touch_taps_done(s);
    } else if (s->taps) {
        /* There may be more */
        timer_mod(s->touch_timer, now + TOUCH_TAP_NS);
    }
}

static void touch_event(DeviceState *dev, QemuConsole *src,
                        QemuInputEvent *evt)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(dev);

    if (evt->type == INPUT_EVENT_KIND_ABS) {
        unsigned pos = evt->abs.value;

        if (evt->abs.axis == INPUT_AXIS_X) {
            s->pointer[0] = pos * TOUCH_MAX_X / INPUT_EVENT_ABS_MAX;
        } else {
            s->pointer[1] = TOUCH_MAX_Y -
                            pos * TOUCH_MAX_Y / INPUT_EVENT_ABS_MAX;
        }
    } else if (evt->type == INPUT_EVENT_KIND_BTN) {
        if (evt->btn.down && evt->btn.button == INPUT_BUTTON_WHEEL_UP) {
            meta_glasses_mcu_gesture(s, GESTURE_SWIPE_UP);
        } else if (evt->btn.down &&
                   evt->btn.button == INPUT_BUTTON_WHEEL_DOWN) {
            meta_glasses_mcu_gesture(s, GESTURE_SWIPE_DOWN);
        }
        s->buttons = deposit32(s->buttons, evt->btn.button, 1, evt->btn.down);
    }
}

static void touch_sync(DeviceState *dev)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(dev);
    unsigned fingers = s->buttons & BIT(INPUT_BUTTON_LEFT) ? 1 :
                       s->buttons & BIT(INPUT_BUTTON_RIGHT) ? 2 :
                       s->buttons & BIT(INPUT_BUTTON_MIDDLE) ? TOUCH_PALM : 0;

    if (s->fingers && fingers != s->fingers) {
        touch_up(s);
    }
    if (fingers && !s->fingers) {
        touch_down(s, fingers);
    } else if (fingers) {
        touch_move(s);
    }
}

static const QemuInputHandler touch_handler = {
    .name = "glasses' touch pad",
    .mask = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = touch_event,
    .sync = touch_sync,
};

/* The capture button, and for how long it is down. The times are assumed. */
#define CAPTURE_DOWN            1
#define CAPTURE_UP              5

static const struct {
    uint32_t ms;
    uint8_t event;
} capture_stages[] = {
    { 500, 2 }, { 3000, 3 }, { 6000, 4 }, { 10000, 7 },
};

static void capture_schedule(MetaGlassesMcuState *s, uint32_t since)
{
    if (s->capture_stage < ARRAY_SIZE(capture_stages)) {
        timer_mod(s->capture_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (capture_stages[s->capture_stage].ms - since) *
                  (int64_t)SCALE_MS);
    }
}

static void capture_timer(void *opaque)
{
    MetaGlassesMcuState *s = opaque;
    uint32_t since = capture_stages[s->capture_stage].ms;

    mcu_system_event(s, SYSTEM_CAPTURE,
                     capture_stages[s->capture_stage].event);
    s->capture_stage++;
    capture_schedule(s, since);
}

static void mcu_set_capture(void *opaque, int n, int level)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(opaque);

    if (s->capture != !!level) {
        s->capture = level;
        mcu_system_event(s, SYSTEM_CAPTURE,
                         level ? CAPTURE_DOWN : CAPTURE_UP);
        s->capture_stage = 0;
        if (level) {
            capture_schedule(s, 0);
        } else {
            timer_del(s->capture_timer);
        }
    }
}

/* A frame with data or which opens or closes a connection */
static void datax_receive(MetaGlassesMcuState *s, unsigned channel,
                          const uint8_t *frame, size_t size)
{
    uint16_t len = lduw_be_p(frame), connection = lduw_be_p(frame + 2);
    uint16_t type = s->stream[channel].type, error = 0;
    int service = -1;
    const uint8_t *p = frame + DATAX_HEADER, *end = frame + size;
    bool more = len & DATAX_LEN_EXTENDED;

    while (more) {
        uint16_t val;

        if (end - p < 4) {
            return;
        }
        val = lduw_be_p(p + 2);
        switch (p[0] & ~DATAX_EXT_MORE) {
        case DATAX_EXT_SERVICE:
            service = val;
            /* The type belongs to the connection */
            type = s->stream[channel].type = 0;
            break;
        case DATAX_EXT_TYPE:
            s->stream[channel].type = val;
            /* fall through */
        case DATAX_EXT_TYPE_ONCE:
            type = val;
            break;
        case DATAX_EXT_ERROR:
            error = val;
            break;
        }
        more = p[0] & DATAX_EXT_MORE;
        p += 4;
    }
    trace_meta_glasses_mcu_receive(channel, connection, service, error, type,
                                   end - p);

    if (!(connection & DATAX_OPENER)) {
        /* From the service of the SoC. Only the end matters. */
        if (channel == CHANNEL_SYSTEM && (error || service == 0)) {
            s->system_open = false;
            timer_mod(s->retry_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RETRY_NS);
        } else if (channel == CHANNEL_GESTURES && (error || service == 0)) {
            s->gestures_open = false;
        }
        return;
    }

    connection &= ~DATAX_OPENER;
    if (service == 0 || error) {
        if (channel == CHANNEL_SENSORS && s->sensor_open &&
            connection == s->sensor_channel) {
            mcu_sensors_reset(s);
        }
        return;
    }
    if (service > 0) {
        if (channel == CHANNEL_SENSORS && service == SERVICE_SENSORS) {
            mcu_sensors_reset(s);
            s->sensor_open = true;
            s->sensor_channel = connection;
        } else if (channel != CHANNEL_LIGHT || service != SERVICE_LIGHT) {
            datax_send(s, channel, connection, 0, DATAX_EXT_ERROR,
                       DATAX_NO_SERVICE, NULL, 0, 0);
            return;
        }
    }
    if (channel == CHANNEL_SENSORS && s->sensor_open &&
        connection == s->sensor_channel) {
        mcu_sensor_message(s, type, p, end - p);
    } else if (channel == CHANNEL_LIGHT && type == LIGHT_PLAY && end - p == 2) {
        mcu_light_play(s, connection, p[0], p[1]);
    }
}

/* Returns the size of the first message, or 0 if it is not complete */
static size_t datax_parse(MetaGlassesMcuState *s, unsigned channel,
                          const uint8_t *buf, size_t len)
{
    size_t size;

    if (len < DATAX_HEADER) {
        return 0;
    }
    size = DATAX_HEADER + (lduw_be_p(buf) & DATAX_LEN_MASK);
    if (size > sizeof(((MetaGlassesMcuStream *)0)->buf)) {
        qemu_log_mask(LOG_UNIMP, "%s: frame of %zu bytes\n", __func__, size);
        return size;
    }
    if (len < size) {
        return 0;
    }
    if (size > DATAX_HEADER) {
        datax_receive(s, channel, buf, size);
    }
    return size;
}

static void mcu_receive(MetaStpState *stp, unsigned channel,
                        const uint8_t *data, size_t len)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(stp);
    MetaGlassesMcuStream *stream = &s->stream[channel];

    if (channel == CHANNEL_TIME) {
        /*
         * The SoC's clock, so that samples get its time. It is the same one
         * here already.
         */
        return;
    }
    while (len) {
        size_t n, size;

        if (stream->skip) {
            n = MIN(len, stream->skip);
            stream->skip -= n;
            data += n;
            len -= n;
            continue;
        }
        n = MIN(len, sizeof(stream->buf) - stream->len);
        memcpy(stream->buf + stream->len, data, n);
        stream->len += n;
        data += n;
        len -= n;
        while (stream->len) {
            size = channel == CHANNEL_REGISTERS ?
                   mcu_register_request(s, stream->buf, stream->len) :
                   datax_parse(s, channel, stream->buf, stream->len);
            if (!size) {
                break;
            }
            if (size > stream->len) {
                stream->skip = size - stream->len;
                size = stream->len;
            }
            stream->len -= size;
            memmove(stream->buf, stream->buf + size, stream->len);
        }
    }
}

static void mcu_connect(MetaStpState *stp, unsigned channel, bool connected)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(stp);

    memset(&s->stream[channel], 0, sizeof(s->stream[channel]));
    if (channel == CHANNEL_SYSTEM) {
        s->system_open = false;
        timer_del(s->retry_timer);
        if (connected) {
            mcu_system_connect(s);
        }
    } else if (channel == CHANNEL_SENSORS) {
        mcu_sensors_reset(s);
    } else if (channel == CHANNEL_GESTURES) {
        s->gestures_open = false;
    }
}

static void mcu_set_mode(MetaGlassesMcuState *s, MetaGlassesMcuMode mode)
{
    trace_meta_glasses_mcu_mode(mode);
    s->mode = mode;
}

static bool mcu_boot(MetaStpState *stp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(stp);

    if (s->isp || !s->rom.loader) {
        mcu_set_mode(s, MCU_MODE_ROM);
        meta_glasses_rom_start(&s->rom);
        return false;
    }
    mcu_set_mode(s, MCU_MODE_SPL);
    timer_mod(s->boot_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (s->int_level ? 0 : SPL_WAIT_NS) + FIRMWARE_START_NS);
    return false;
}

static void mcu_boot_timer(void *opaque)
{
    MetaGlassesMcuState *s = opaque;

    if (s->mode == MCU_MODE_SPL) {
        mcu_set_mode(s, MCU_MODE_FIRMWARE);
        meta_stp_start(META_STP(s));
    }
    qemu_irq_lower(s->int_out);
}

static void mcu_set_int(void *opaque, int n, int level)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(opaque);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (level && !s->int_level && s->mode == MCU_MODE_SPL &&
        timer_expire_time_ns(s->boot_timer) > now + FIRMWARE_START_NS) {
        mcu_set_mode(s, MCU_MODE_SPL_COMMANDS);
        meta_glasses_spl_start(&s->spl);
        timer_mod(s->boot_timer, now + SPL_BUSY_NS);
    }
    s->int_level = level;
}

static void mcu_set_isp(void *opaque, int n, int level)
{
    META_GLASSES_MCU(opaque)->isp = level;
}

static uint32_t mcu_transfer(SSIPeripheral *dev, uint32_t val)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(dev);
    bool done;
    uint8_t ret;

    if (s->mode == MCU_MODE_ROM) {
        return meta_glasses_rom_transfer(&s->rom, val);
    }
    if (s->mode != MCU_MODE_SPL_COMMANDS) {
        return META_GLASSES_MCU_GET_CLASS(s)->stp_transfer(dev, val);
    }
    ret = meta_glasses_spl_transfer(&s->spl, val, &done);
    if (done) {
        qemu_irq_raise(s->int_out);
        timer_mod(s->boot_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SPL_BUSY_NS);
    }
    return ret;
}

static void mcu_reset(MetaStpState *stp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(stp);

    mcu_set_mode(s, MCU_MODE_RESET);
    timer_del(s->boot_timer);
    meta_glasses_rom_stop(&s->rom);
    qemu_irq_raise(s->int_out);

    s->fingers = 0;
    s->taps = 0;
    s->capture_stage = 0;
    timer_del(s->retry_timer);
    timer_del(s->touch_timer);
    timer_del(s->capture_timer);
    timer_del(s->led_timer);
    led_set_intensity(s->led, 0);
    /* Not the microcontroller's, but it keeps the state */
    qemu_set_irq(s->charger_out, s->charger);
}

static void mcu_set_charger(Object *obj, bool value, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);

    if (s->charger != value) {
        battery_update(s);
        s->charge_time = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
        s->charger = value;
        qemu_set_irq(s->charger_out, value);
        mcu_system_send(s, value ? SYSTEM_CHARGER_ON : SYSTEM_CHARGER_OFF,
                        NULL, 0);
    }
}

static bool mcu_get_spl(Object *obj, Error **errp)
{
    return META_GLASSES_MCU(obj)->rom.loader;
}

/* Takes effect with the next reset of the microcontroller */
static void mcu_set_spl(Object *obj, bool value, Error **errp)
{
    META_GLASSES_MCU(obj)->rom.loader = value;
}

static bool mcu_get_charger(Object *obj, Error **errp)
{
    return META_GLASSES_MCU(obj)->charger;
}

static void mcu_set_hinge(Object *obj, bool value, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);

    if (s->hinge_open != value) {
        s->hinge_open = value;
        mcu_system_event(s, SYSTEM_HINGE, value ? HINGE_OPEN : HINGE_CLOSED);
    }
}

static bool mcu_get_hinge(Object *obj, Error **errp)
{
    return META_GLASSES_MCU(obj)->hinge_open;
}

static void mcu_set_worn(Object *obj, bool value, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);

    if (s->worn != value) {
        s->worn = value;
        mcu_system_send(s, value ? SYSTEM_DON : SYSTEM_DOFF, NULL, 0);
    }
}

static bool mcu_get_worn(Object *obj, Error **errp)
{
    return META_GLASSES_MCU(obj)->worn;
}

static void mcu_get_level(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    uint8_t level = battery_level(META_GLASSES_MCU(obj));

    visit_type_uint8(v, name, &level, errp);
}

static void mcu_set_level(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);
    uint8_t level;

    if (!visit_type_uint8(v, name, &level, errp)) {
        return;
    }
    if (level > 100) {
        error_setg(errp, "the charge of the battery is in percent");
        return;
    }
    s->charge_uah = BATTERY_CAPACITY_UAH / 100 * level;
    s->charge_time = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

typedef struct McuNumber {
    const char *name;
    size_t offset;
    double min, max;
} McuNumber;

static const McuNumber mcu_numbers[] = {
    { "temperature", offsetof(MetaGlassesMcuState, temperature), -40, 100 },
    { "illuminance", offsetof(MetaGlassesMcuState, illuminance), 0, 200000 },
    { "heading", offsetof(MetaGlassesMcuState, target[0]), -360, 360 },
    { "pitch", offsetof(MetaGlassesMcuState, target[1]), -180, 180 },
    { "roll", offsetof(MetaGlassesMcuState, target[2]), -180, 180 },
};

static void mcu_get_number(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    const McuNumber *number = opaque;

    visit_type_number(v, name, (void *)META_GLASSES_MCU(obj) + number->offset,
                      errp);
}

static void mcu_set_number(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);
    const McuNumber *number = opaque;
    bool outdoors = mcu_outdoors(s);
    double value;
    uint8_t location;

    if (!visit_type_number(v, name, &value, errp)) {
        return;
    }
    if (!(value >= number->min && value <= number->max)) {
        error_setg(errp, "%s must be from %g to %g", name, number->min,
                   number->max);
        return;
    }
    /* The head starts to turn now */
    motion_update(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    *(double *)((void *)s + number->offset) = value;
    location = mcu_outdoors(s);
    if (location != outdoors) {
        mcu_system_send(s, SYSTEM_ALS_LOCATION, &location, 1);
    }
}

static void mcu_realize(SSIPeripheral *dev, Error **errp)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(dev);

    if (!s->spl.platform || strlen(s->spl.platform) >= 32) {
        error_setg(errp, "the microcontroller needs a platform of up to 31 "
                   "characters");
        return;
    }
    meta_glasses_spl_realize(&s->spl, OBJECT(s));
    meta_glasses_rom_realize(&s->rom, OBJECT(s), &s->spl.flash);
    s->led = led_create_simple(OBJECT(s), GPIO_POLARITY_ACTIVE_HIGH,
                               LED_COLOR_WHITE, "notification");
    qemu_input_handler_activate(
        qemu_input_handler_register(DEVICE(s), &touch_handler));
}

static void mcu_init(Object *obj)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);
    DeviceState *dev = DEVICE(obj);

    s->boot_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mcu_boot_timer, s);
    meta_glasses_rom_init(&s->rom, &s->int_out);
    s->retry_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mcu_retry, s);
    s->sensor_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mcu_sensors_timer, s);
    s->touch_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, touch_timer, s);
    s->capture_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, capture_timer, s);
    s->led_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mcu_light_off, s);
    qdev_init_gpio_in_named(dev, mcu_set_capture, "capture", 1);
    qdev_init_gpio_in_named(dev, mcu_set_isp, "isp", 1);
    qdev_init_gpio_in_named(dev, mcu_set_int, "int-level", 1);
    qdev_init_gpio_out_named(dev, &s->int_out, "int", 1);
    qdev_init_gpio_out_named(dev, &s->charger_out, "charger", 1);

    s->rom.loader = true;
    s->charge_uah = BATTERY_CAPACITY_UAH / 100 * 90;
    s->temperature = 25;
    s->illuminance = 300;
    s->hinge_open = true;
    s->worn = true;
}

static void mcu_finalize(Object *obj)
{
    MetaGlassesMcuState *s = META_GLASSES_MCU(obj);

    timer_free(s->boot_timer);
    meta_glasses_rom_finalize(&s->rom);
    timer_free(s->retry_timer);
    timer_free(s->sensor_timer);
    timer_free(s->touch_timer);
    timer_free(s->capture_timer);
    timer_free(s->led_timer);
}

static int get_double(QEMUFile *f, void *pv, size_t size,
                      const VMStateField *field)
{
    uint64_t bits = qemu_get_be64(f);

    memcpy(pv, &bits, sizeof(bits));
    return 0;
}

static int put_double(QEMUFile *f, void *pv, size_t size,
                      const VMStateField *field, JSONWriter *vmdesc)
{
    uint64_t bits;

    memcpy(&bits, pv, sizeof(bits));
    qemu_put_be64(f, bits);
    return 0;
}

static const VMStateInfo vmstate_info_double = {
    .name = "double",
    .get = get_double,
    .put = put_double,
};

#define VMSTATE_DOUBLE(_f, _s) \
    VMSTATE_SINGLE(_f, _s, 0, vmstate_info_double, double)
#define VMSTATE_DOUBLE_ARRAY(_f, _s, _n) \
    VMSTATE_ARRAY(_f, _s, _n, 0, vmstate_info_double, double)

static const VMStateDescription vmstate_mcu_stream = {
    .name = "meta-glasses-mcu/stream",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(buf, MetaGlassesMcuStream),
        VMSTATE_UINT32(len, MetaGlassesMcuStream),
        VMSTATE_UINT32(skip, MetaGlassesMcuStream),
        VMSTATE_UINT16(type, MetaGlassesMcuStream),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_mcu_sensor = {
    .name = "meta-glasses-mcu/sensor",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(enabled, MetaGlassesMcuSensor),
        VMSTATE_UINT32(period_us, MetaGlassesMcuSensor),
        VMSTATE_UINT32(latency_us, MetaGlassesMcuSensor),
        VMSTATE_INT64(next, MetaGlassesMcuSensor),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_mcu = {
    .name = TYPE_META_GLASSES_MCU,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_META_STP(parent_obj, MetaGlassesMcuState),
        VMSTATE_TIMER_PTR(boot_timer, MetaGlassesMcuState),
        VMSTATE_UINT32(mode, MetaGlassesMcuState),
        VMSTATE_BOOL(isp, MetaGlassesMcuState),
        VMSTATE_BOOL(int_level, MetaGlassesMcuState),
        VMSTATE_STRUCT(rom, MetaGlassesMcuState, 1, vmstate_meta_glasses_rom,
                       MetaGlassesRom),
        VMSTATE_STRUCT(spl, MetaGlassesMcuState, 1, vmstate_meta_glasses_spl,
                       MetaGlassesSpl),
        VMSTATE_TIMER_PTR(retry_timer, MetaGlassesMcuState),
        VMSTATE_TIMER_PTR(sensor_timer, MetaGlassesMcuState),
        VMSTATE_TIMER_PTR(touch_timer, MetaGlassesMcuState),
        VMSTATE_TIMER_PTR(capture_timer, MetaGlassesMcuState),
        VMSTATE_TIMER_PTR(led_timer, MetaGlassesMcuState),
        VMSTATE_STRUCT_ARRAY(stream, MetaGlassesMcuState, META_STP_CHANNELS, 1,
                             vmstate_mcu_stream, MetaGlassesMcuStream),
        VMSTATE_BOOL(system_open, MetaGlassesMcuState),
        VMSTATE_BOOL(gestures_open, MetaGlassesMcuState),
        VMSTATE_UINT16(sensor_channel, MetaGlassesMcuState),
        VMSTATE_BOOL(sensor_open, MetaGlassesMcuState),
        VMSTATE_INT64(charge_uah, MetaGlassesMcuState),
        VMSTATE_INT64(charge_time, MetaGlassesMcuState),
        VMSTATE_BOOL(charger, MetaGlassesMcuState),
        VMSTATE_DOUBLE(temperature, MetaGlassesMcuState),
        VMSTATE_DOUBLE(illuminance, MetaGlassesMcuState),
        VMSTATE_BOOL(hinge_open, MetaGlassesMcuState),
        VMSTATE_BOOL(worn, MetaGlassesMcuState),
        VMSTATE_DOUBLE_ARRAY(target, MetaGlassesMcuState, 3),
        VMSTATE_DOUBLE_ARRAY(angle, MetaGlassesMcuState, 3),
        VMSTATE_INT64(motion_time, MetaGlassesMcuState),
        VMSTATE_DOUBLE_ARRAY(gyro_quat, MetaGlassesMcuState, 4),
        VMSTATE_INT64(gyro_time, MetaGlassesMcuState),
        VMSTATE_STRUCT_ARRAY(sensor, MetaGlassesMcuState,
                             META_GLASSES_MCU_SENSORS, 1,
                             vmstate_mcu_sensor, MetaGlassesMcuSensor),
        VMSTATE_UINT32_ARRAY(pointer, MetaGlassesMcuState, 2),
        VMSTATE_UINT32(buttons, MetaGlassesMcuState),
        VMSTATE_UINT32(fingers, MetaGlassesMcuState),
        VMSTATE_UINT32_ARRAY(start, MetaGlassesMcuState, 2),
        VMSTATE_UINT32_ARRAY(last, MetaGlassesMcuState, 2),
        VMSTATE_INT64(touch_time, MetaGlassesMcuState),
        VMSTATE_INT64(move_time, MetaGlassesMcuState),
        VMSTATE_BOOL(moving, MetaGlassesMcuState),
        VMSTATE_BOOL(held, MetaGlassesMcuState),
        VMSTATE_UINT32(taps, MetaGlassesMcuState),
        VMSTATE_UINT32(tap_fingers, MetaGlassesMcuState),
        VMSTATE_BOOL(capture, MetaGlassesMcuState),
        VMSTATE_UINT32(capture_stage, MetaGlassesMcuState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property mcu_properties[] = {
    DEFINE_PROP_STRING("platform", MetaGlassesMcuState, spl.platform),
};

static void mcu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    MetaStpClass *c = META_STP_CLASS(klass);
    SSIPeripheralClass *ssc = SSI_PERIPHERAL_CLASS(klass);

    ssc->realize = mcu_realize;
    META_GLASSES_MCU_CLASS(klass)->stp_transfer = ssc->transfer;
    ssc->transfer = mcu_transfer;
    c->channels = BIT(CHANNEL_REGISTERS) | BIT(CHANNEL_TIME) |
                  BIT(CHANNEL_GESTURES) | BIT(CHANNEL_SENSORS) |
                  BIT(CHANNEL_SYSTEM) | BIT(CHANNEL_LIGHT);
    c->reset = mcu_reset;
    c->boot = mcu_boot;
    c->connect = mcu_connect;
    c->receive = mcu_receive;

    object_class_property_add(klass, "battery-level", "uint8",
                              &uint8_type_info,
                              mcu_get_level, mcu_set_level, NULL, NULL);
    for (int i = 0; i < ARRAY_SIZE(mcu_numbers); i++) {
        object_class_property_add(klass, mcu_numbers[i].name, "number",
                                  &number_type_info,
                                  mcu_get_number, mcu_set_number, NULL,
                                  (void *)&mcu_numbers[i]);
    }
    object_class_property_add_bool(klass, "charger",
                                   mcu_get_charger, mcu_set_charger);
    object_class_property_add_bool(klass, "hinge-open",
                                   mcu_get_hinge, mcu_set_hinge);
    object_class_property_add_bool(klass, "worn", mcu_get_worn, mcu_set_worn);
    object_class_property_add_bool(klass, "spl", mcu_get_spl, mcu_set_spl);

    device_class_set_props(dc, mcu_properties);
    dc->desc = "Companion microcontroller of greatwhite and florian";
    dc->vmsd = &vmstate_mcu;
    /* Needs the GPIOs of the SoC */
    dc->user_creatable = false;
}

static const TypeInfo mcu_types[] = {
    {
        .name = TYPE_META_GLASSES_MCU,
        .parent = TYPE_META_STP,
        .instance_size = sizeof(MetaGlassesMcuState),
        .instance_init = mcu_init,
        .instance_finalize = mcu_finalize,
        .class_size = sizeof(MetaGlassesMcuClass),
        .class_init = mcu_class_init,
    },
};
DEFINE_TYPES(mcu_types)
