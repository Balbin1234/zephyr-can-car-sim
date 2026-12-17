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
 * car (standstill hold). The controller itself is in pi.c.
 */
#include "car_can.h"

#include <math.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pi.h"

/* Fail-safe: how old an input may be before it's not trusted, and what to do then. */
#define SPEED_TIMEOUT_MS 50   /* 5 missed CHASSIS (10 ms) */
#define SET_TIMEOUT_MS 500  /* 5 missed CRUISE_SET (100 ms) */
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

/* --- Shared between the CAN callbacks (writers) and the control thread (reader) --- */

struct signal {
    float value; /* NAN: invalid, or nothing received yet */
    int64_t at;  /* [ms] k_uptime_get() when it arrived */
};

static struct k_spinlock lock; /* guards everything below */
static struct signal speed     = {.value = NAN}; /* [m/s] measured, from CHASSIS */
static struct signal set_speed = {.value = NAN}; /* [m/s] the driver's, from CRUISE_SET */

/* --- CAN receive callbacks: run in the driver's RX thread, keep them short --- */

static void chassis_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    struct car_can_chassis msg;
    if (car_can_chassis_unpack(&msg, frame->data, frame->dlc) < 0) {
        return; /* too short: nothing usable, keep the old value */
    }
    const int64_t now = k_uptime_get();

    k_spinlock_key_t key = k_spin_lock(&lock);
    speed.value          = msg.wheel_speed; /* NAN if the sender marked it invalid */
    speed.at             = now;
    k_spin_unlock(&lock, key);
}

static void cruise_rx(const struct device* dev, struct can_frame* frame, void* user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    struct car_can_cruise_set msg;
    if (car_can_cruise_set_unpack(&msg, frame->data, frame->dlc) < 0) {
        return;
    }
    const int64_t now = k_uptime_get();

    k_spinlock_key_t key = k_spin_lock(&lock);
    set_speed.value      = msg.set_speed;
    set_speed.at         = now;
    k_spin_unlock(&lock, key);
}

/* One filter per frame: an exact match on the 11-bit ID (no flags: standard
 * ID, classic CAN). Must run before can_start(), so no early frame is missed.
 * Returns 0, or the negative errno of the first filter that failed. */
static int add_rx_filters(void)
{
    const struct can_filter chassis = {.id = CAR_CAN_ID_CHASSIS, .mask = CAN_STD_ID_MASK};
    const struct can_filter cruise  = {.id = CAR_CAN_ID_CRUISE_SET, .mask = CAN_STD_ID_MASK};

    /* Returns a filter id >= 0 (for can_remove_rx_filter()), or -errno. */
    int ret = can_add_rx_filter(can_dev, chassis_rx, NULL, &chassis);
    if (ret < 0) {
        LOG_ERR("CHASSIS filter failed (%d)", ret);
        return ret;
    }
    ret = can_add_rx_filter(can_dev, cruise_rx, NULL, &cruise);
    if (ret < 0) {
        LOG_ERR("CRUISE_SET filter failed (%d)", ret);
        return ret;
    }
    return 0;
}

/* --- The control loop: one DRIVE_CMD every 20 ms --- */

/* Fires on its own schedule, so a late wake-up doesn't push the next one back. */
K_TIMER_DEFINE(control_timer, NULL, NULL); /* no expiry/stop callbacks */

/* True if the input can be used: a valid value (NAN also means "nothing
 * received yet") that arrived at most max_age_ms ago. */
static bool usable(const struct signal* s, int64_t now, int64_t max_age_ms)
{
    return !isnan(s->value) && (now - s->at) <= max_age_ms;
}

/* Why an input is unusable, for the log: "no valid value" or how old it is. */
static void log_unusable(const char* name, const struct signal* s, int64_t now, const char* action)
{
    if (isnan(s->value)) {
        LOG_WRN("%s: no valid value, %s", name, action);
    } else {
        LOG_WRN("%s: stale (%d ms old), %s", name, (int)(now - s->at), action);
    }
}

static void control_thread(void* a, void* b, void* c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    const k_timeout_t period = K_MSEC(CAR_CAN_PERIOD_MS_DRIVE_CMD);
    k_timer_start(&control_timer, period, period); /* first expiry, then every period */

    /* Last period's verdicts, so a change is logged once and not 50 times a
     * second. Starting at true logs the state at boot if an input is missing. */
    bool was_speed_ok = true;
    bool was_set_ok   = true;
    bool was_holding  = false;

    struct pi pi = {.kp = PI_KP, .ki = PI_KI}; /* integral starts at 0 */

    while (true) {
        /* Blocks until the next expiry. Returns how many expiries since the
         * last call: 1 normally, more if this thread ran late. */
        const uint32_t expired = k_timer_status_sync(&control_timer);
        if (expired > 1) {
            LOG_WRN("late: missed %u periods", expired - 1);
        }

        /* One consistent snapshot: a value and its arrival time always come
         * from the same frame. Everything below works on the copies. */
        k_spinlock_key_t key  = k_spin_lock(&lock);
        const struct signal v = speed;
        const struct signal r = set_speed;
        k_spin_unlock(&lock, key);

        /* Fail-safe: which inputs can be trusted this period. now is read
         * after the snapshot, so an age is never negative. */
        const int64_t now   = k_uptime_get();
        const bool speed_ok = usable(&v, now, SPEED_TIMEOUT_MS);
        const bool set_ok   = usable(&r, now, SET_TIMEOUT_MS);
        /* No driver input: aim for standstill, from a clean integrator, so a
         * returning set speed doesn't start from a push built up before. */
        float target = r.value;
        if (!set_ok) {
            target = 0.0f;
            pi_reset(&pi);
        }

        if (speed_ok != was_speed_ok) {
            if (speed_ok) {
                LOG_INF("speed: back, controlling again");
            } else {
                log_unusable("speed", &v, now, "braking");
            }
            was_speed_ok = speed_ok;
        }
        if (set_ok != was_set_ok) {
            if (set_ok) {
                LOG_INF("set speed: back, %.2f m/s", (double)r.value);
            } else {
                log_unusable("set speed", &r, now, "aiming for 0");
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
            /* Time since the last update: one period, or more if we ran late. */
            const float dt = (float)expired * (CAR_CAN_PERIOD_MS_DRIVE_CMD / 1000.0f);
            const float u  = pi_update(&pi, target - v.value, dt);
            /* One signed output, two pedals: never both pressed at once. */
            cmd = (struct car_can_drive_cmd){.throttle = CLAMP(u, 0.0f, 1.0f),
                                             .brake    = CLAMP(-u, 0.0f, 1.0f)};
        }

        struct can_frame frame = {.id = CAR_CAN_ID_DRIVE_CMD, .dlc = CAR_CAN_DLC_DRIVE_CMD};
        car_can_drive_cmd_pack(frame.data, &cmd);
        /* Blocking send (no callback): fine from this thread, a deadlock from
         * an RX callback on native_sim. A failure is logged; the next period
         * simply sends again. */
        const int ret = can_send(can_dev, &frame, K_MSEC(10), NULL, NULL);
        if (ret != 0) {
            LOG_WRN("DRIVE_CMD send failed (%d)", ret);
        }
    }
}

/* name, stack [bytes], entry, 3 args, priority (lower = more urgent; main()
 * runs at 0), options, start delay: SYS_FOREVER_MS = not until main() calls
 * k_thread_start(), so nothing is sent before the CAN controller has started. */
K_THREAD_DEFINE(control_tid, 2048, control_thread, NULL, NULL, NULL, 5, 0, SYS_FOREVER_MS);

int main(void)
{
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN device %s not ready (is vcan0 up? scripts/vcan-up.sh)", can_dev->name);
        return 0;
    }
    LOG_INF("powertrain ECU: CAN device %s ready", can_dev->name);

    if (add_rx_filters() < 0) {
        return 0;
    }

    int ret = can_start(can_dev);
    if (ret != 0) {
        LOG_ERR("can_start failed (%d)", ret);
        return 0;
    }

    k_thread_start(control_tid);

    /* Status once a second. The control thread stays silent: 50 lines a
     * second would flood the console and slow the loop. */
    while (true) {
        k_spinlock_key_t key  = k_spin_lock(&lock);
        const struct signal v = speed; /* copy out under the lock */
        const struct signal r = set_speed;
        k_spin_unlock(&lock, key);

        LOG_INF("speed %.2f m/s, set %.2f m/s", (double)v.value, (double)r.value);
        k_sleep(K_SECONDS(1));
    }

    return 0;
}
