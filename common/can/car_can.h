/*
 * The car's CAN message set: frame IDs, payload layout, scaling, and
 * pack/unpack functions. The single source of truth for the bus protocol,
 * compiled into the simulator and into every ECU. car.dbc describes the same
 * frames for tools (candump decoders, SavvyCAN); README.md has the table.
 *
 * Conventions:
 *   - Classic CAN, 11-bit IDs. Lower ID = higher priority: actuator
 *     commands (0x1xx) first, then sensors (0x2xx), then driver inputs
 *     (0x3xx), which can wait a frame. Each ID has exactly one sender.
 *   - Multi-byte signals are little-endian (low byte first), signed ones in
 *     two's complement. Offsets are 0; unused bytes are sent as 0.
 *   - Physical values are float, in SI units (m, m/s, rad) or fractions 0..1.
 *   - Every signal reserves one raw value as an "invalid" marker. NaN, +-inf
 *     or a value outside the signal's range is sent as that marker, and
 *     unpacking a marker (or any out-of-range raw value) gives NAN. So a
 *     broken sensor shows up as "invalid" at the receiver instead of as a
 *     plausible-looking clamped number.
 *
 * Plain C11, no allocation, no OS calls: usable from Zephyr and from C++.
 */
#ifndef CAR_CAN_H
#define CAR_CAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Frame IDs ------------------------------------------------------------ */
#define CAR_CAN_ID_STEER_CMD 0x100u /* ECU -> sim: requested steering        */
#define CAR_CAN_ID_DRIVE_CMD 0x101u /* ECU -> sim: throttle and brake        */
#define CAR_CAN_ID_CHASSIS 0x200u /* sim -> bus: wheel speed, steer angle  */
#define CAR_CAN_ID_LANE 0x210u /* sim -> bus: offset, heading, curvature */
#define CAR_CAN_ID_LAP 0x220u /* sim -> bus: distance along the lap    */
#define CAR_CAN_ID_CRUISE_SET 0x300u /* HMI -> ECU: cruise set speed     */

/* --- Payload lengths [bytes] ----------------------------------------------- */
#define CAR_CAN_DLC_STEER_CMD 2u
#define CAR_CAN_DLC_DRIVE_CMD 2u
#define CAR_CAN_DLC_CHASSIS 4u
#define CAR_CAN_DLC_LANE 6u
#define CAR_CAN_DLC_LAP 2u
#define CAR_CAN_DLC_CRUISE_SET 2u

/* --- Send periods [ms] ------------------------------------------------------ */
#define CAR_CAN_PERIOD_MS_STEER_CMD 20u  /*  50 Hz */
#define CAR_CAN_PERIOD_MS_DRIVE_CMD 20u  /*  50 Hz */
#define CAR_CAN_PERIOD_MS_CHASSIS 10u  /* 100 Hz */
#define CAR_CAN_PERIOD_MS_LANE 20u  /*  50 Hz */
#define CAR_CAN_PERIOD_MS_LAP 100u /*  10 Hz */
#define CAR_CAN_PERIOD_MS_CRUISE_SET 100u /*  10 Hz */

/* --- Messages: physical values, NAN = invalid ------------------------------- */

/* 0x100. bytes 0-1: int16, 0.0001 rad, +-3.2767, invalid 0x8000 */
struct car_can_steer_cmd {
    float steer_angle; /* [rad] requested front-wheel angle, +left */
};

/* 0x101. byte 0 and byte 1: uint8, 0.005 (0.5 %), 0..1, invalid 0xFF */
struct car_can_drive_cmd {
    float throttle; /* [0..1] */
    float brake;    /* [0..1] */
};

/* 0x200. bytes 0-1: uint16, 0.01 m/s, 0..655.34, invalid 0xFFFF
 *        bytes 2-3: int16, 0.0001 rad, +-3.2767, invalid 0x8000 */
struct car_can_chassis {
    float wheel_speed; /* [m/s] */
    float steer_angle; /* [rad] actual front-wheel angle, +left */
};

/* 0x210. bytes 0-1: int16, 0.001 m, +-32.767, invalid 0x8000
 *        bytes 2-3: int16, 0.0001 rad, +-3.2767, invalid 0x8000
 *        bytes 4-5: int16, 0.00001 1/m, +-0.32767 (radius >= 3.05 m), invalid 0x8000
 * Where the car is relative to the centre line, which way it points relative
 * to the road, and how the road bends there: the same quantities as a lane
 * camera's C0, C1 and C2, but ideal. They are exact values from the sim's map,
 * taken at the point of the centre line nearest the car's rear-axle centre:
 * no look-ahead, no noise, no delay. (A real camera estimates a polynomial
 * for the road ahead, filtered and late.) */
struct car_can_lane {
    float lateral_offset; /* [m] from the centre line, +left */
    float heading_error;  /* [rad] car heading - road heading, +left */
    float curvature;      /* [1/m] of the centre line, 1/radius, + = bends left */
};

/* 0x220. bytes 0-1: uint16, 0.1 m, 0..6553.4, invalid 0xFFFF */
struct car_can_lap {
    float distance; /* [m] along the centre line from the start line */
};

/* 0x300. bytes 0-1: uint16, 0.01 m/s, 0..655.34, invalid 0xFFFF
 * The driver's HMI (the sim, or the step test) sends it periodically even
 * when it doesn't change, so a receiver can tell "unchanged" from "lost". */
struct car_can_cruise_set {
    float set_speed; /* [m/s] the speed the driver asks for */
};

/*
 * pack:   writes all 8 bytes of `data` (bytes past the DLC are 0). Returns how
 *         many signals were sent as the invalid marker: 0 = all valid.
 * unpack: reads the first DLC bytes of `data`; anything after them is
 *         ignored. Returns -1 (and leaves *msg untouched) if len < DLC,
 *         otherwise how many signals were invalid (those are set to NAN).
 */
int car_can_steer_cmd_pack(uint8_t data[8], const struct car_can_steer_cmd* msg);
int car_can_steer_cmd_unpack(struct car_can_steer_cmd* msg, const uint8_t* data, uint8_t len);

int car_can_drive_cmd_pack(uint8_t data[8], const struct car_can_drive_cmd* msg);
int car_can_drive_cmd_unpack(struct car_can_drive_cmd* msg, const uint8_t* data, uint8_t len);

int car_can_chassis_pack(uint8_t data[8], const struct car_can_chassis* msg);
int car_can_chassis_unpack(struct car_can_chassis* msg, const uint8_t* data, uint8_t len);

int car_can_lane_pack(uint8_t data[8], const struct car_can_lane* msg);
int car_can_lane_unpack(struct car_can_lane* msg, const uint8_t* data, uint8_t len);

int car_can_lap_pack(uint8_t data[8], const struct car_can_lap* msg);
int car_can_lap_unpack(struct car_can_lap* msg, const uint8_t* data, uint8_t len);

int car_can_cruise_set_pack(uint8_t data[8], const struct car_can_cruise_set* msg);
int car_can_cruise_set_unpack(struct car_can_cruise_set* msg, const uint8_t* data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* CAR_CAN_H */
