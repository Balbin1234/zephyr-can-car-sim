/*
 * Shared ECU helpers. API and design notes: car_ecu.h.
 */
#include "car_ecu.h"

#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>

LOG_MODULE_REGISTER(car_ecu, CONFIG_CAR_ECU_LOG_LEVEL);

/* --- Inputs ------------------------------------------------------------------- */

void car_input_put(struct car_input* in, const void* msg, size_t size)
{
    __ASSERT(size == in->size, "car_input_put: %u bytes for a %u-byte input", (unsigned)size,
             (unsigned)in->size);
    const int64_t now = k_uptime_get();

    k_spinlock_key_t key = k_spin_lock(&in->lock);
    memcpy(in->msg, msg, in->size);
    in->at       = now;
    in->received = true;
    k_spin_unlock(&in->lock, key);
}

int64_t car_input_get(struct car_input* in, void* msg, size_t size)
{
    __ASSERT(size == in->size, "car_input_get: %u bytes for a %u-byte input", (unsigned)size,
             (unsigned)in->size);

    k_spinlock_key_t key = k_spin_lock(&in->lock);
    const bool received  = in->received;
    const int64_t at     = in->at;
    if (received) {
        memcpy(msg, in->msg, in->size);
    }
    k_spin_unlock(&in->lock, key);

    /* now after the copy: a frame that arrives in between is not in msg, and
     * its time can't make the age negative. */
    return received ? k_uptime_get() - at : CAR_INPUT_NEVER;
}

/* --- CAN setup --------------------------------------------------------------- */

int car_ecu_can_init(const struct device* dev, const struct car_rx* rx, size_t count)
{
    if (!device_is_ready(dev)) {
        LOG_ERR("CAN device %s not ready (is vcan0 up? scripts/vcan-up.sh)", dev->name);
        return -ENODEV;
    }

    for (size_t i = 0; i < count; i++) {
        /* An exact match on the 11-bit ID. No flags: standard ID, classic CAN. */
        const struct can_filter filter = {.id = rx[i].id, .mask = CAN_STD_ID_MASK};
        /* Returns a filter id >= 0 (for can_remove_rx_filter()), or -errno. */
        const int ret = can_add_rx_filter(dev, rx[i].callback, rx[i].user_data, &filter);
        if (ret < 0) {
            LOG_ERR("%s (0x%03x) filter failed (%d)", rx[i].name, rx[i].id, ret);
            return ret;
        }
    }

    const int ret = can_start(dev);
    if (ret != 0) {
        LOG_ERR("can_start failed (%d)", ret);
        return ret;
    }
    LOG_INF("CAN device %s started, receiving %u frame(s)", dev->name, (unsigned)count);
    return 0;
}

int car_ecu_send(const struct device* dev, const struct can_frame* frame)
{
    /* No callback: blocks until sent or the timeout. */
    const int ret = can_send(dev, frame, K_MSEC(10), NULL, NULL);
    if (ret != 0) {
        LOG_WRN("send 0x%03x failed (%d)", frame->id, ret);
    }
    return ret;
}

/* --- The periodic loop ------------------------------------------------------- */

void car_period_start(struct car_period* p, uint32_t period_ms)
{
    p->period_ms = period_ms;
    k_timer_init(&p->timer, NULL, NULL); /* no expiry/stop callbacks */
    k_timer_start(&p->timer, K_MSEC(period_ms), K_MSEC(period_ms));
}

float car_period_wait(struct car_period* p)
{
    /* Blocks until the next expiry. Returns how many expiries since the last
     * call: 1 normally, more if this thread ran late. */
    const uint32_t expired = k_timer_status_sync(&p->timer);
    if (expired > 1) {
        LOG_WRN("late: missed %u periods", expired - 1);
    }
    return (float)expired * ((float)p->period_ms / 1000.0f);
}
