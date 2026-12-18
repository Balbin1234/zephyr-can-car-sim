/*
 * Steering ECU: lane keeping.
 *
 * Receives the lane sensor (LANE 0x210: offset, heading error, curvature) and
 * the car's chassis frame (CHASSIS 0x200: speed, actual wheel angle). A
 * control thread runs at 50 Hz: curvature feedforward plus PD on the lane
 * error (pd.c) keeps the car in the centre of the right-hand lane, and every
 * period sends STEER_CMD (0x100).
 *
 * Fail-safe, when LANE becomes unusable (stale, or its offset or heading
 * invalid):
 *   engaged --LANE lost--> bridging: the last request is held, for at most
 *   BRIDGE_MS --still lost--> disengaged: STEER_CMD carries the invalid
 *   marker, "no command". The car then holds its wheel angle, and the
 *   powertrain ECU, seeing steering give up, stops the car.
 *   bridging --LANE back--> engaged again at once.
 *   disengaged --LANE usable for REENGAGE_MS--> engaged, starting from the
 *   wheels' actual angle. It also starts disengaged at boot.
 * STEER_CMD goes out every period in every state: a silent bus means the ECU
 * itself is gone, "no command" means it is alive but not steering.
 * A missing curvature alone only drops the feedforward.
 *
 * Frames and scaling: common/can/car_can.h; receiving, timing, sending:
 * common/ecu/car_ecu.h.
 */
#include "car_can.h"
#include "car_ecu.h"

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pd.h"

/* How old an input may be before it's not trusted. At 15 m/s, 100 ms is
 * 1.5 m driven on an old picture of the lane. */
#define LANE_TIMEOUT_MS 100   /* 5 missed LANE (20 ms) */
#define CHASSIS_TIMEOUT_MS 50 /* 5 missed CHASSIS (10 ms) */

/* Fail-safe timing. Bridging covers a short dropout (a frame or two, a
 * glare) without the wheels moving; at 15 m/s 300 ms is 4.5 m on a fixed
 * wheel angle. From the last good frame that is 300 ms for invalid content,
 * 400 ms for silence (the timeout first). Re-engaging needs LANE usable for
 * a while without a break, so a flickering sensor can't toggle steering. */
#define BRIDGE_MS 300   /* [ms] hold the last request this long, then disengage */
#define REENGAGE_MS 500 /* [ms] of usable LANE before steering again */

/* The car (sim/src/core/vehicle.hpp: VehicleParams) and the lane to follow. */
#define WHEELBASE 2.6f    /* [m] */
#define MAX_ANGLE 0.55f   /* [rad] the car's full lock */
#define LANE_CENTRE -1.75f /* [m] the right lane's centre, from the road's centre line */

/* PD gains (derivation in pd.h), tuned with scripts/lap-check.sh:
 *   zeta = KD / (2 * sqrt(KP * L)) = 1.0: critically damped, at any speed,
 *          as long as the delays don't matter
 *   wn   = v * sqrt(KP / L)        = 0.39 * v: a lane error decays over
 *          about 2.5 m of road (1/0.39), whatever the speed
 * 1 m of lane error asks for 23 deg of wheel angle.
 *
 * Without feedforward, the PD lags to the outside of a bend by about
 * L * kappa / KP, so a larger KP rejects a poor curvature estimate better.
 * The limit is bandwidth: the 20 ms period, the LANE frame's age and the
 * rate limit cost damping as wn grows, and the loop went unstable at wn of
 * about 14 rad/s (KP 0.8 at 90 km/h, KP 1.6 at 72 km/h). KP 0.4 stays stable
 * up to 115 km/h (wn 12.5 rad/s): at the 90 km/h this track is run at, wn
 * is 9.8 rad/s. The measurements are in the README.
 *
 * Overridable at build time for tuning runs, e.g.
 *   scripts/ecu-build.sh steering -- -DEXTRA_CFLAGS="-DPD_KP=0.2f -DPD_KD=1.44f"
 * (and -DEXTRA_CFLAGS= afterwards: CMake remembers it). The boot log
 * prints the gains in use. */
#ifndef PD_KP
#define PD_KP 0.4f /* [rad/m] */
#endif
#ifndef PD_KD
#define PD_KD 2.04f /* [rad/rad] */
#endif
/* 0: no feedforward, the PD alone, to measure how it rejects a curvature it
 * isn't told about (a stand-in for a poor curvature estimate). */
#ifndef PD_FEEDFORWARD
#define PD_FEEDFORWARD 1
#endif

/* Below the actuator's 1.2 rad/s, so the wheels can always follow the
 * request: requested and actual stay together. */
#define MAX_RATE 1.0f /* [rad/s] */

#define RAD_TO_DEG (180.0f / 3.14159265f)

LOG_MODULE_REGISTER(steering, LOG_LEVEL_INF);

/* The controller the devicetree chose as "the" CAN bus. On native_sim,
 * boards/native_sim.overlay points it at the host's vcan0. */
static const struct device* const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/* --- Inputs: written by the CAN callbacks, read by the control thread --- */

/* Offset, heading error and curvature: always from the same frame. */
CAR_INPUT_DEFINE(lane, struct car_can_lane);
/* Speed (to schedule gains, or not to steer at standstill) and the actual
 * wheel angle. The car's own frame: powertrain filters on it too. */
CAR_INPUT_DEFINE(chassis, struct car_can_chassis);

/* --- CAN receive callbacks: run in the driver's RX thread, keep them short --- */

/* A frame too short to unpack (< 0) is dropped: the input keeps its old frame
 * and ages. Invalid signals are stored as NAN; whether one invalid signal
 * spoils the others is the fail-safe's call. */

static void lane_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);

    struct car_can_lane msg;
    if (car_can_lane_unpack(&msg, frame->data, frame->dlc) >= 0) {
        car_input_put(user_data, &msg, sizeof msg);
    }
}

static void chassis_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);

    struct car_can_chassis msg;
    if (car_can_chassis_unpack(&msg, frame->data, frame->dlc) >= 0) {
        car_input_put(user_data, &msg, sizeof msg);
    }
}

static const struct car_rx rx_frames[] = {
    {CAR_CAN_ID_LANE, lane_rx, &lane, "LANE"},
    {CAR_CAN_ID_CHASSIS, chassis_rx, &chassis, "CHASSIS"},
};

/* --- The control loop: one STEER_CMD every 20 ms --- */

enum steer_state {
    DISENGAGED, /* "no command" */
    ENGAGED,    /* the PD steers */
    BRIDGING,   /* LANE lost: the last request, for at most BRIDGE_MS */
};

/* What the control thread did last period, for the status log. A car_input
 * works as a mailbox in this direction too: the thread puts, main gets. */
struct steer_status {
    enum steer_state state;
    float request; /* [rad] sent; NAN: "no command" */
    float ff;      /* [rad] the feedforward part */
    float fb;      /* [rad] the PD part */
};
CAR_INPUT_DEFINE(status, struct steer_status);

/* Why LANE can't be used, for the log. Literals only: safe for deferred logging. */
static const char* lane_problem(int64_t age)
{
    if (age == CAR_INPUT_NEVER) {
        return "never received";
    }
    return car_input_fresh(age, LANE_TIMEOUT_MS) ? "invalid" : "stale";
}

#define NOT_SINCE INT64_MIN /* a *_since time that isn't running */

static void control_thread(void* a, void* b, void* c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    struct pd pd = {
        .kp        = PD_KP,
        .kd        = PD_KD,
        .target    = LANE_CENTRE,
        .wheelbase = WHEELBASE,
        .max_angle = MAX_ANGLE,
        .max_rate  = MAX_RATE,
    };
    pd_reset(&pd); /* not engaged: the first request starts from the actual angle */

    enum steer_state state = DISENGAGED;
    int64_t usable_since   = NOT_SINCE; /* [ms] uptime LANE became usable */
    int64_t lost_since     = NOT_SINCE; /* [ms] uptime LANE became unusable */
    bool had_curvature     = true;      /* last period, while engaged: for the log */

    struct car_period period;
    car_period_start(&period, CAR_CAN_PERIOD_MS_STEER_CMD);

    while (true) {
        /* Time since the last period: one period, or more if we ran late. */
        const float dt = car_period_wait(&period);

        /* One copy of each input for this period; NAN where nothing has
         * arrived yet, so the checks below see "invalid". */
        struct car_can_lane l     = {.lateral_offset = NAN, .heading_error = NAN, .curvature = NAN};
        struct car_can_chassis ch = {.wheel_speed = NAN, .steer_angle = NAN};
        const int64_t lane_age    = car_input_get(&lane, &l, sizeof l);
        const int64_t chassis_age = car_input_get(&chassis, &ch, sizeof ch);

        /* Usable: fresh, with a valid offset and heading. The curvature is
         * optional (feedforward only). */
        const bool lane_ok = car_input_fresh(lane_age, LANE_TIMEOUT_MS) &&
                             !isnan(l.lateral_offset) && !isnan(l.heading_error);
        const int64_t now = k_uptime_get();
        if (lane_ok && usable_since == NOT_SINCE) {
            usable_since = now;
        }
        if (!lane_ok) {
            usable_since = NOT_SINCE;
            if (lost_since == NOT_SINCE) {
                lost_since = now;
            }
        }

        /* --- Fail-safe: this period's state --- */
        switch (state) {
        case ENGAGED:
            if (!lane_ok) {
                state = BRIDGING;
                LOG_WRN("LANE %s: holding %.1f deg for up to %d ms", lane_problem(lane_age),
                        (double)(pd.last * RAD_TO_DEG), BRIDGE_MS);
            }
            break;
        case BRIDGING:
            if (lane_ok) {
                state = ENGAGED; /* rate limit continues from the held request */
                LOG_INF("LANE back after %d ms: steering", (int)(now - lost_since));
            } else if (now - lost_since >= BRIDGE_MS) {
                state = DISENGAGED;
                pd_reset(&pd); /* re-engage from where the wheels are */
                LOG_WRN("LANE %s for %d ms: disengaged, no command", lane_problem(lane_age),
                        (int)(now - lost_since));
            }
            break;
        case DISENGAGED:
            if (lane_ok && now - usable_since >= REENGAGE_MS) {
                state = ENGAGED;
                LOG_INF("LANE usable for %d ms: engaged", (int)(now - usable_since));
            }
            break;
        }
        if (lane_ok) {
            lost_since = NOT_SINCE;
        }

        /* --- The command for that state --- */
        struct car_can_steer_cmd cmd = {.steer_angle = NAN}; /* DISENGAGED: no command */
        if (state == ENGAGED) {
            /* The actual angle only seeds the rate limit when engaging. */
            const struct pd_input in = {
                .offset    = l.lateral_offset,
                .heading   = l.heading_error,
                .curvature = PD_FEEDFORWARD ? l.curvature : NAN, /* NAN: no feedforward */
                .actual = car_input_fresh(chassis_age, CHASSIS_TIMEOUT_MS) ? ch.steer_angle : NAN,
            };
            cmd.steer_angle = pd_update(&pd, &in, dt);

            const bool has_curvature = !isnan(l.curvature);
            if (has_curvature != had_curvature) {
                if (has_curvature) {
                    LOG_INF("curvature back: feedforward on");
                } else {
                    LOG_WRN("curvature invalid: PD without feedforward");
                }
                had_curvature = has_curvature;
            }
        } else if (state == BRIDGING) {
            cmd.steer_angle = pd.last; /* the last request, held */
        }

        const struct steer_status s = {
            .state = state, .request = cmd.steer_angle, .ff = pd.ff, .fb = pd.fb};
        car_input_put(&status, &s, sizeof s);

        /* Sent every period, also without a command: the receiver sees the
         * ECU alive, and NAN packs as the invalid marker. */
        struct can_frame frame = {.id = CAR_CAN_ID_STEER_CMD, .dlc = CAR_CAN_DLC_STEER_CMD};
        car_can_steer_cmd_pack(frame.data, &cmd);
        (void)car_ecu_send(can_dev, &frame); /* a failure is logged by the helper */
    }
}

/* name, stack [bytes], entry, 3 args, priority (lower = more urgent; main()
 * runs at 0), options, start delay: SYS_FOREVER_MS = not until main() calls
 * k_thread_start(), so nothing is sent before the CAN controller has started. */
CAR_THREAD_DEFINE(control_tid, 2048, control_thread, NULL, NULL, NULL, 5, 0, SYS_FOREVER_MS);

/* --- Status --- */

/* One line per input: its values, its age and whether it's fresh enough. */
static void log_status(void)
{
    struct car_can_lane l;
    const int64_t lane_age = car_input_get(&lane, &l, sizeof l);
    if (lane_age == CAR_INPUT_NEVER) {
        LOG_INF("LANE: nothing received yet");
    } else {
        LOG_INF("LANE: offset %.3f m, heading %.2f deg, curvature %.5f 1/m, %d ms old%s",
                (double)l.lateral_offset, (double)(l.heading_error * RAD_TO_DEG),
                (double)l.curvature, (int)lane_age,
                car_input_fresh(lane_age, LANE_TIMEOUT_MS) ? "" : " (stale)");
    }

    struct car_can_chassis c;
    const int64_t chassis_age = car_input_get(&chassis, &c, sizeof c);
    if (chassis_age == CAR_INPUT_NEVER) {
        LOG_INF("CHASSIS: nothing received yet");
    } else {
        LOG_INF("CHASSIS: speed %.2f m/s, wheels %.2f deg, %d ms old%s", (double)c.wheel_speed,
                (double)(c.steer_angle * RAD_TO_DEG), (int)chassis_age,
                car_input_fresh(chassis_age, CHASSIS_TIMEOUT_MS) ? "" : " (stale)");
    }

    struct steer_status s;
    if (car_input_get(&status, &s, sizeof s) != CAR_INPUT_NEVER) {
        if (s.state == DISENGAGED) {
            LOG_INF("STEER_CMD: no command (disengaged)");
        } else if (s.state == BRIDGING) {
            LOG_INF("STEER_CMD: %.2f deg, held (LANE lost)", (double)(s.request * RAD_TO_DEG));
        } else {
            LOG_INF("STEER_CMD: %.2f deg (feedforward %.2f, PD %.2f)",
                    (double)(s.request * RAD_TO_DEG), (double)(s.ff * RAD_TO_DEG),
                    (double)(s.fb * RAD_TO_DEG));
        }
    }
}

int main(void)
{
    /* Device check, the input filters, then can_start(). Logs what failed. */
    if (car_ecu_can_init(can_dev, rx_frames, ARRAY_SIZE(rx_frames)) < 0) {
        return 0;
    }
    LOG_INF("steering ECU: lane centre %.2f m, kp %.3f rad/m, kd %.3f, feedforward %s, "
            "STEER_CMD every %u ms",
            (double)LANE_CENTRE, (double)PD_KP, (double)PD_KD, PD_FEEDFORWARD ? "on" : "OFF",
            CAR_CAN_PERIOD_MS_STEER_CMD);

    k_thread_start(control_tid);

    /* Status once a second. The control thread stays silent: 50 lines a
     * second would flood the console and slow the loop. */
    while (true) {
        log_status();
        k_sleep(K_SECONDS(1));
    }
    return 0;
}
