#include "car_can.h"

#include <math.h>
#include <string.h>

/*
 * How one signal maps between its physical value and its raw integer:
 * physical = raw * step, valid for min_raw <= raw <= max_raw. `invalid` is
 * the reserved marker; it lies outside [min_raw, max_raw].
 */
struct signal {
    float step;
    int32_t min_raw;
    int32_t max_raw;
    int32_t invalid;
};

/* One description per kind of signal; the frames below reuse them. */
static const struct signal ANGLE  = {0.0001f, -32767, 32767, INT16_MIN}; /* rad, int16  */
static const struct signal PEDAL  = {0.005f, 0, 200, 0xFF};              /* 0..1, uint8 */
static const struct signal SPEED  = {0.01f, 0, 65534, 0xFFFF};           /* m/s, uint16 */
static const struct signal OFFSET = {0.001f, -32767, 32767, INT16_MIN};  /* m, int16    */
static const struct signal DIST   = {0.1f, 0, 65534, 0xFFFF};            /* m, uint16   */
static const struct signal CURVE  = {0.00001f, -32767, 32767, INT16_MIN}; /* 1/m, int16 */

/* --- Scaling ----------------------------------------------------------------- */

/*
 * Physical -> raw, rounded to the nearest step (halves away from zero).
 * Returns 1 and writes the marker if the value is NaN, infinite, or rounds
 * to a raw value outside the range; 0 otherwise.
 *
 * The range check happens on the floating-point value, before converting:
 * converting a float that doesn't fit into an integer is undefined
 * behaviour in C, and lround(1e30) has an unspecified result. Every
 * comparison with NaN is false, so "!(in range)" also catches NaN.
 * r in (min - 0.5, max + 0.5) is exactly "rounds to min..max".
 */
static int to_raw(const struct signal* s, float value, int32_t* raw)
{
    const double r = (double)value / (double)s->step;
    if (!(r > (double)s->min_raw - 0.5 && r < (double)s->max_raw + 0.5)) {
        *raw = s->invalid;
        return 1;
    }
    *raw = (int32_t)lround(r); /* safe: |r| < 65535 here */
    return 0;
}

/* Raw -> physical. The marker, and any other raw value outside the range
 * (e.g. 201..254 for a pedal), gives NAN. */
static float from_raw(const struct signal* s, int32_t raw)
{
    if (raw < s->min_raw || raw > s->max_raw) {
        return NAN;
    }
    return (float)((double)raw * (double)s->step);
}

static int is_invalid(float value)
{
    return isnan(value) ? 1 : 0; /* isnan() only promises "non-zero" */
}

/* --- Byte order: little-endian, explicit shifts ------------------------------ */

static void put_u8(uint8_t* p, int32_t raw)
{
    p[0] = (uint8_t)raw;
}

/* int16 and uint16 alike: converting to uint16_t is defined as modulo 2^16,
 * which is exactly the two's-complement bit pattern for negative values. */
static void put_16(uint8_t* p, int32_t raw)
{
    const uint16_t u = (uint16_t)raw;
    p[0]             = (uint8_t)(u & 0xFFu); /* low byte first */
    p[1]             = (uint8_t)(u >> 8);
}

static int32_t get_u16(const uint8_t* p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

/* Reinterpret 0x8000..0xFFFF as negative without an implementation-defined
 * cast to int16_t. */
static int32_t get_s16(const uint8_t* p)
{
    const int32_t u = get_u16(p);
    return u >= 0x8000 ? u - 0x10000 : u;
}

/* --- STEER_CMD 0x100 ---------------------------------------------------------- */

int car_can_steer_cmd_pack(uint8_t data[8], const struct car_can_steer_cmd* msg)
{
    int32_t angle;
    const int invalid = to_raw(&ANGLE, msg->steer_angle, &angle);
    memset(data, 0, 8);
    put_16(&data[0], angle);
    return invalid;
}

int car_can_steer_cmd_unpack(struct car_can_steer_cmd* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_STEER_CMD) {
        return -1;
    }
    msg->steer_angle = from_raw(&ANGLE, get_s16(&data[0]));
    return is_invalid(msg->steer_angle);
}

/* --- DRIVE_CMD 0x101 ---------------------------------------------------------- */

int car_can_drive_cmd_pack(uint8_t data[8], const struct car_can_drive_cmd* msg)
{
    int32_t throttle, brake;
    const int invalid =
        to_raw(&PEDAL, msg->throttle, &throttle) + to_raw(&PEDAL, msg->brake, &brake);
    memset(data, 0, 8);
    put_u8(&data[0], throttle);
    put_u8(&data[1], brake);
    return invalid;
}

int car_can_drive_cmd_unpack(struct car_can_drive_cmd* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_DRIVE_CMD) {
        return -1;
    }
    msg->throttle = from_raw(&PEDAL, data[0]);
    msg->brake    = from_raw(&PEDAL, data[1]);
    return is_invalid(msg->throttle) + is_invalid(msg->brake);
}

/* --- CHASSIS 0x200 ------------------------------------------------------------ */

int car_can_chassis_pack(uint8_t data[8], const struct car_can_chassis* msg)
{
    int32_t speed, angle;
    const int invalid =
        to_raw(&SPEED, msg->wheel_speed, &speed) + to_raw(&ANGLE, msg->steer_angle, &angle);
    memset(data, 0, 8);
    put_16(&data[0], speed);
    put_16(&data[2], angle);
    return invalid;
}

int car_can_chassis_unpack(struct car_can_chassis* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_CHASSIS) {
        return -1;
    }
    msg->wheel_speed = from_raw(&SPEED, get_u16(&data[0]));
    msg->steer_angle = from_raw(&ANGLE, get_s16(&data[2]));
    return is_invalid(msg->wheel_speed) + is_invalid(msg->steer_angle);
}

/* --- LANE 0x210 --------------------------------------------------------------- */

int car_can_lane_pack(uint8_t data[8], const struct car_can_lane* msg)
{
    int32_t offset, heading, curvature;
    const int invalid = to_raw(&OFFSET, msg->lateral_offset, &offset) +
                        to_raw(&ANGLE, msg->heading_error, &heading) +
                        to_raw(&CURVE, msg->curvature, &curvature);
    memset(data, 0, 8);
    put_16(&data[0], offset);
    put_16(&data[2], heading);
    put_16(&data[4], curvature);
    return invalid;
}

int car_can_lane_unpack(struct car_can_lane* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_LANE) {
        return -1;
    }
    msg->lateral_offset = from_raw(&OFFSET, get_s16(&data[0]));
    msg->heading_error  = from_raw(&ANGLE, get_s16(&data[2]));
    msg->curvature      = from_raw(&CURVE, get_s16(&data[4]));
    return is_invalid(msg->lateral_offset) + is_invalid(msg->heading_error) +
           is_invalid(msg->curvature);
}

/* --- LAP 0x220 ---------------------------------------------------------------- */

int car_can_lap_pack(uint8_t data[8], const struct car_can_lap* msg)
{
    int32_t distance;
    const int invalid = to_raw(&DIST, msg->distance, &distance);
    memset(data, 0, 8);
    put_16(&data[0], distance);
    return invalid;
}

int car_can_lap_unpack(struct car_can_lap* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_LAP) {
        return -1;
    }
    msg->distance = from_raw(&DIST, get_u16(&data[0]));
    return is_invalid(msg->distance);
}

/* --- CRUISE_SET 0x300 --------------------------------------------------------- */

int car_can_cruise_set_pack(uint8_t data[8], const struct car_can_cruise_set* msg)
{
    int32_t speed;
    const int invalid = to_raw(&SPEED, msg->set_speed, &speed);
    memset(data, 0, 8);
    put_16(&data[0], speed);
    return invalid;
}

int car_can_cruise_set_unpack(struct car_can_cruise_set* msg, const uint8_t* data, uint8_t len)
{
    if (len < CAR_CAN_DLC_CRUISE_SET) {
        return -1;
    }
    msg->set_speed = from_raw(&SPEED, get_u16(&data[0]));
    return is_invalid(msg->set_speed);
}
