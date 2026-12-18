/*
 * Shared ECU helpers: the mechanism every ECU needs, none of the policy.
 *
 *   - Inputs: the last decoded frame of a kind plus when it arrived, written
 *     by a CAN receive callback and read by the control loop.
 *   - CAN setup: device check, one exact-ID filter per input, start.
 *   - The periodic loop: a fixed-rate timer that reports late wake-ups.
 *   - Sending: one frame, with a timeout, failures logged.
 *
 * What an ECU does with a stale or invalid input (its timeouts, its
 * fail-safe) stays in the ECU. Roughly what AUTOSAR COM does: a deadline per
 * received frame, an invalid value per signal.
 *
 * Logging: the helpers log what only they know (which filter failed, a late
 * loop, a failed send) under their own tag, "car_ecu", and return -errno so
 * the ECU decides what happens next. Level: CONFIG_CAR_ECU_LOG_LEVEL.
 *
 * Zephyr only. The simulator doesn't build this folder; it shares
 * common/can.
 */
#ifndef CAR_ECU_H
#define CAR_ECU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Inputs ------------------------------------------------------------------- */

/* The last decoded frame of one kind (e.g. a struct car_can_lane) and when it
 * arrived. The whole frame is stored and read as one, so its signals always
 * belong together: an offset never comes from a newer frame than its heading.
 * Freshness is per frame (car_input_get's age); validity is per signal (NAN
 * after unpack: the sender marked it invalid).
 *
 * Written from a CAN receive callback, read from the control loop: the
 * spinlock makes each put and get atomic. Define one with CAR_INPUT_DEFINE. */
struct car_input {
    struct k_spinlock lock;
    void* msg;      /* the stored frame, size bytes */
    size_t size;    /* sizeof the message type */
    int64_t at;     /* [ms] k_uptime_get() when it arrived */
    bool received;  /* false until the first put */
};

/* A static input called name that stores a msg_type, e.g.
 *     CAR_INPUT_DEFINE(lane, struct car_can_lane);
 * defines `static struct car_input lane` and its storage. */
#define CAR_INPUT_DEFINE(name, msg_type)                                                           \
    static msg_type name##_msg;                                                                    \
    static struct car_input name = {.msg = &name##_msg, .size = sizeof(msg_type)}

/* car_input_get's age when nothing has arrived yet. */
#define CAR_INPUT_NEVER ((int64_t) - 1)

/* Stores a decoded frame (size must be the input's message size) and stamps
 * it with the current uptime. Short: fine from a CAN receive callback. */
void car_input_put(struct car_input* in, const void* msg, size_t size);

/* Copies the last frame into msg and returns its age in ms, or
 * CAR_INPUT_NEVER (msg untouched) if nothing has arrived yet. The age is
 * taken after the copy, so it is never negative. */
int64_t car_input_get(struct car_input* in, void* msg, size_t size);

/* True if an age from car_input_get is at most max_age_ms: something has
 * arrived and it is recent enough. Says nothing about the signals' validity. */
static inline bool car_input_fresh(int64_t age_ms, int64_t max_age_ms)
{
    return age_ms >= 0 && age_ms <= max_age_ms;
}

/* --- CAN setup --------------------------------------------------------------- */

/* One frame to receive: its 11-bit ID, the callback that unpacks it (usually
 * into a car_input, passed as user_data) and a name for the log. */
struct car_rx {
    uint32_t id;
    can_rx_callback_t callback;
    void* user_data;
    const char* name;
};

/* Checks the CAN device, adds an exact-ID filter (standard ID, classic CAN)
 * for each of the count entries in rx, then starts the controller: filters
 * first, so no early frame is missed. Logs what failed. Returns 0 or -errno. */
int car_ecu_can_init(const struct device* dev, const struct car_rx* rx, size_t count);

/* Sends one frame, waiting at most 10 ms for a free TX slot. A failure is
 * logged with the frame's ID; the caller's next period simply sends again.
 * Blocking: call it from a thread, never from a receive callback (on
 * native_sim that deadlocks). Returns 0 or -errno. */
int car_ecu_send(const struct device* dev, const struct can_frame* frame);

/* --- Threads ------------------------------------------------------------------- */

/* K_THREAD_DEFINE with the same arguments, minus one false alarm from our
 * -Wpedantic: Zephyr's macro stores the start delay as a compound literal,
 * (k_timeout_t){...}, which ISO C doesn't count as a constant expression in a
 * static initializer (GNU C, which Zephyr is written in, accepts it). GCC
 * reports it on the caller's line, so -isystem on Zephyr's headers can't hide
 * it. The pragmas switch -Wpedantic off for this one definition only:
 *     CAR_THREAD_DEFINE(control_tid, 2048, control_thread, NULL, NULL, NULL, 5, 0, 0);
 * A pragma can't go inside a declaration, so the macro ends the definition
 * with its own ';' before the pop. The _Static_assert after it does nothing
 * but take the caller's ';' (a lone ';' would trip -Wpedantic as well). */
#define CAR_THREAD_DEFINE(...)                                                                     \
    _Pragma("GCC diagnostic push") _Pragma("GCC diagnostic ignored \"-Wpedantic\"")                \
        K_THREAD_DEFINE(__VA_ARGS__);                                                              \
    _Pragma("GCC diagnostic pop") _Static_assert(1, "takes the caller's ';'")

/* --- The periodic loop ------------------------------------------------------- */

/* A fixed-rate period on a kernel timer: it fires on its own schedule, so a
 * late wake-up doesn't push the next one back. */
struct car_period {
    struct k_timer timer;
    uint32_t period_ms;
};

/* Starts the timer: the first expiry one period from now. */
void car_period_start(struct car_period* p, uint32_t period_ms);

/* Blocks until the next expiry and returns the time since the previous one
 * in seconds: one period, or a multiple if this thread ran late (logged as a
 * warning). Use it as the controller's dt. */
float car_period_wait(struct car_period* p);

#ifdef __cplusplus
}
#endif

#endif /* CAR_ECU_H */
