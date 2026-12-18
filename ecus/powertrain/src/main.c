/*
 * Powertrain ECU: cruise control.
 *
 * Reads the measured speed (CHASSIS 0x200) and the driver's set speed
 * (CRUISE_SET 0x300), runs a PI controller at 50 Hz and sends throttle and
 * brake (DRIVE_CMD 0x101). Frames and scaling: common/can/car_can.h.
 *
 * If an input can't be trusted (invalid or stale), the fail-safe takes over:
 * no speed means release the throttle and brake gently; no set speed means
 * aim for standstill. Once stopped with a set speed of 0, the brake holds the
 * car (standstill hold). The controller itself is in pi.c; receiving, the
 * loop timing and sending are common/ecu's (car_ecu.h).
 *
 * It also supervises the steering ECU through its STEER_CMD (0x100): once
 * steering has been seen active (a valid command), a STEER_CMD that turns
 * into "no command" or goes silent means nobody steers the car, so it aims
 * for standstill, as without a set speed. Until steering has been seen, as
 * in a run without the steering ECU, this check stays out of the way.
 */
#include "car_can.h"
#include "car_ecu.h"

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pi.h"

/* Fail-safe: how old an input may be before it's not trusted, and what to do then. */
#define SPEED_TIMEOUT_MS 50   /* 5 missed CHASSIS (10 ms) */
#define SET_TIMEOUT_MS 500  /* 5 missed CRUISE_SET (100 ms) */
#define STEER_TIMEOUT_MS 100 /* 5 missed STEER_CMD (20 ms) */
#define SAFE_BRAKE 0.3f /* speed unusable: no throttle, this much brake */

/* PI gains, tuned with scripts/step-test.sh. Near a steady speed the car
 * accelerates about 3.5 m/s^2 per unit of pedal, so:
 *   - P alone follows a step with a time constant of 1 / (3.5 * KP): 0.57 s.
 *   - With I, the loop's damping is about 3.5 * KP / (2 * sqrt(3.5 * KI)):
 *     1.2, so practically no overshoot. KI above 3.5 * KP^2 / 2 (damping
 *     below 0.7) overshoots; much lower leaves a slow tail of steady error.
 * Measured: 72 -> 36 km/h settles in 1.8 s with 0.1 % overshoot and no
 * steady error. The sim's throttle and brake respond instantly; real ones
 * lag, which costs stability margin, so a real car would want lower gains. */
#define PI_KP 0.5f /* pedal per m/s of error */
#define PI_KI 0.15f /* pedal per (m/s * s) of accumulated error */

/* Standstill hold. At a target of 0 the speed can't go below 0, so the error
 * can't correct a leftover integral: PI would leave a few % of throttle or
 * brake on, depending on how the stop went. Below these, the PI stops and the
 * brake holds the car instead. */
#define HOLD_TARGET 0.05f /* [m/s] a set speed below this counts as 0 */
#define HOLD_SPEED 0.1f  /* [m/s] and the car slower than this: standing still */
#define HOLD_BRAKE 0.3f  /* brake while holding */

LOG_MODULE_REGISTER(powertrain, LOG_LEVEL_INF);

/* The controller the devicetree chose as "the" CAN bus. On native_sim,
 * boards/native_sim.overlay points it at the host's vcan0. */
static const struct device* const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/* --- Inputs: written by the CAN callbacks, read by the control thread --- */

CAR_INPUT_DEFINE(chassis, struct car_can_chassis);   /* wheel_speed: [m/s] measured */
CAR_INPUT_DEFINE(cruise, struct car_can_cruise_set); /* set_speed: [m/s] the driver's */
CAR_INPUT_DEFINE(steer, struct car_can_steer_cmd);   /* steer_angle: NAN = steering gave up */

/* --- CAN receive callbacks: run in the driver's RX thread, keep them short --- */

/* A frame too short to unpack (< 0) is dropped: nothing usable, the input
 * keeps its old frame and ages. Invalid signals are stored as NAN. */

static void chassis_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);

    struct car_can_chassis msg;
    if (car_can_chassis_unpack(&msg, frame->data, frame->dlc) >= 0) {
        car_input_put(user_data, &msg, sizeof msg);
    }
}

static void cruise_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);

    struct car_can_cruise_set msg;
    if (car_can_cruise_set_unpack(&msg, frame->data, frame->dlc) >= 0) {
        car_input_put(user_data, &msg, sizeof msg);
    }
}

static void steer_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);

    struct car_can_steer_cmd msg;
    if (car_can_steer_cmd_unpack(&msg, frame->data, frame->dlc) >= 0) {
        car_input_put(user_data, &msg, sizeof msg);
    }
}

static const struct car_rx rx_frames[] = {
    {CAR_CAN_ID_CHASSIS, chassis_rx, &chassis, "CHASSIS"},
    {CAR_CAN_ID_CRUISE_SET, cruise_rx, &cruise, "CRUISE_SET"},
    {CAR_CAN_ID_STEER_CMD, steer_rx, &steer, "STEER_CMD"},
};

/* --- The control loop: one DRIVE_CMD every 20 ms --- */

/* An input's value with its age: what the fail-safe looks at. */
struct reading {
    float value;   /* NAN: invalid, or nothing received yet */
    int64_t age;   /* [ms], or CAR_INPUT_NEVER */
};

static struct reading read_speed(void)
{
    struct car_can_chassis msg = {.wheel_speed = NAN};
    const int64_t age          = car_input_get(&chassis, &msg, sizeof msg);
    return (struct reading){.value = msg.wheel_speed, .age = age};
}

static struct reading read_set_speed(void)
{
    struct car_can_cruise_set msg = {.set_speed = NAN};
    const int64_t age             = car_input_get(&cruise, &msg, sizeof msg);
    return (struct reading){.value = msg.set_speed, .age = age};
}

static struct reading read_steer(void)
{
    struct car_can_steer_cmd msg = {.steer_angle = NAN};
    const int64_t age            = car_input_get(&steer, &msg, sizeof msg);
    return (struct reading){.value = msg.steer_angle, .age = age};
}

/* True if the input can be used: a valid value (NAN also means "nothing
 * received yet") that arrived at most max_age_ms ago. */
static bool usable(const struct reading* r, int64_t max_age_ms)
{
    return !isnan(r->value) && car_input_fresh(r->age, max_age_ms);
}

/* Why an input is unusable, for the log: "no valid value" or how old it is. */
static void log_unusable(const char* name, const struct reading* r, const char* action)
{
    if (isnan(r->value)) {
        LOG_WRN("%s: no valid value, %s", name, action);
    } else {
        LOG_WRN("%s: stale (%d ms old), %s", name, (int)r->age, action);
    }
}

static void control_thread(void* a, void* b, void* c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    struct car_period period;
    car_period_start(&period, CAR_CAN_PERIOD_MS_DRIVE_CMD);

    /* Last period's verdicts, so a change is logged once and not 50 times a
     * second. Starting at true logs the state at boot if an input is missing. */
    bool was_speed_ok = true;
    bool was_set_ok   = true;
    bool was_holding  = false;
    bool was_steer_ok = true;
    /* Latched at the first valid STEER_CMD: from then on steering is
     * supervised. Without a steering ECU on the bus it never latches. */
    bool steering_seen = false;

    struct pi pi = {.kp = PI_KP, .ki = PI_KI}; /* integral starts at 0 */

    while (true) {
        /* Time since the last period: one period, or more if we ran late. */
        const float dt = car_period_wait(&period);

        /* One copy of each input: a value and its age always come from the
         * same frame. Everything below works on the copies. */
        const struct reading v = read_speed();
        const struct reading r = read_set_speed();
        const struct reading s = read_steer();

        /* Fail-safe: which inputs can be trusted this period. */
        const bool speed_ok = usable(&v, SPEED_TIMEOUT_MS);
        const bool set_ok   = usable(&r, SET_TIMEOUT_MS);
        const bool steer_ok = usable(&s, STEER_TIMEOUT_MS);
        if (steer_ok && !steering_seen) {
            steering_seen = true;
            LOG_INF("steering: active, supervising its STEER_CMD");
        }
        const bool steering_lost = steering_seen && !steer_ok;

        /* No driver input, or nobody steering: aim for standstill, from a
         * clean integrator, so a returning set speed doesn't start from a
         * push built up before. */
        float target = r.value;
        if (!set_ok || steering_lost) {
            target = 0.0f;
            pi_reset(&pi);
        }

        if (steering_seen && steer_ok != was_steer_ok) {
            if (steer_ok) {
                LOG_INF("steering: back, resuming");
            } else if (car_input_fresh(s.age, STEER_TIMEOUT_MS)) {
                LOG_WRN("steering: no command, stopping the car");
            } else {
                LOG_WRN("steering: silent (%d ms), stopping the car", (int)s.age);
            }
            was_steer_ok = steer_ok;
        }

        if (speed_ok != was_speed_ok) {
            if (speed_ok) {
                LOG_INF("speed: back, controlling again");
            } else {
                log_unusable("speed", &v, "braking");
            }
            was_speed_ok = speed_ok;
        }
        if (set_ok != was_set_ok) {
            if (set_ok) {
                LOG_INF("set speed: back, %.2f m/s", (double)r.value);
            } else {
                log_unusable("set speed", &r, "aiming for 0");
            }
            was_set_ok = set_ok;
        }

        /* Standstill hold: asked to stand still, and (almost) standing. */
        const bool holding = speed_ok && target < HOLD_TARGET && v.value < HOLD_SPEED;
        if (holding != was_holding) {
            /* Two calls: LOG_* needs a literal format string. */
            if (holding) {
                LOG_INF("standstill: holding the brake");
            } else {
                LOG_INF("standstill: released");
            }
            was_holding = holding;
        }

        struct car_can_drive_cmd cmd;
        if (!speed_ok) {
            /* Can't control without knowing the speed: release the throttle
             * and brake gently. The error means nothing now, so forget it. */
            pi_reset(&pi);
            cmd = (struct car_can_drive_cmd){.throttle = 0.0f, .brake = SAFE_BRAKE};
        } else if (holding) {
            /* Nothing to regulate at 0: hold the car with the brake, and let
             * the PI start from a clean integrator when the driver sets a
             * speed again. */
            pi_reset(&pi);
            cmd = (struct car_can_drive_cmd){.throttle = 0.0f, .brake = HOLD_BRAKE};
        } else {
            const float u = pi_update(&pi, target - v.value, dt);
            /* One signed output, two pedals: never both pressed at once. */
            cmd = (struct car_can_drive_cmd){.throttle = CLAMP(u, 0.0f, 1.0f),
                                             .brake    = CLAMP(-u, 0.0f, 1.0f)};
        }

        struct can_frame frame = {.id = CAR_CAN_ID_DRIVE_CMD, .dlc = CAR_CAN_DLC_DRIVE_CMD};
        car_can_drive_cmd_pack(frame.data, &cmd);
        /* A failure is logged by the helper; the next period simply sends again. */
        (void)car_ecu_send(can_dev, &frame);
    }
}

/* name, stack [bytes], entry, 3 args, priority (lower = more urgent; main()
 * runs at 0), options, start delay: SYS_FOREVER_MS = not until main() calls
 * k_thread_start(), so nothing is sent before the CAN controller has started. */
CAR_THREAD_DEFINE(control_tid, 2048, control_thread, NULL, NULL, NULL, 5, 0, SYS_FOREVER_MS);

int main(void)
{
    /* Device check, the input filters, then can_start(). Logs what failed. */
    if (car_ecu_can_init(can_dev, rx_frames, ARRAY_SIZE(rx_frames)) < 0) {
        return 0;
    }
    LOG_INF("powertrain ECU: running");

    k_thread_start(control_tid);

    /* Status once a second. The control thread stays silent: 50 lines a
     * second would flood the console and slow the loop. */
    while (true) {
        const struct reading v = read_speed();
        const struct reading r = read_set_speed();

        LOG_INF("speed %.2f m/s, set %.2f m/s", (double)v.value, (double)r.value);
        k_sleep(K_SECONDS(1));
    }

    return 0;
}
