#include "pd.h"

#include <math.h>

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void pd_reset(struct pd* pd)
{
    pd->last = NAN;
}

/* The curvature of the line `target` to the left of a line with curvature
 * kappa: same centre, radius 1/kappa - target. In a left bend (kappa > 0) a
 * line to the right (target < 0) is on the outside, so it bends less. */
static float offset_curvature(float kappa, float target)
{
    const float scale = 1.0f - kappa * target;
    /* scale <= 0 would put the line past the bend's centre (a radius under
     * |target|, 1.75 m here): no real road, so keep the road's curvature. */
    return scale > 0.1f ? kappa / scale : kappa;
}

float pd_update(struct pd* pd, const struct pd_input* in, float dt)
{
    /* Feedforward: the steady angle for the lane centre's bend. Without a
     * valid curvature there is none, and the PD alone lags in bends. */
    pd->ff = 0.0f;
    if (!isnan(in->curvature)) {
        pd->ff = atanf(pd->wheelbase * offset_curvature(in->curvature, pd->target));
    }

    /* Feedback: left of the lane centre or pointing left -> steer right. */
    const float error = in->offset - pd->target;
    pd->fb            = -pd->kp * error - pd->kd * in->heading;

    float request = clampf(pd->ff + pd->fb, -pd->max_angle, pd->max_angle);

    /* Rate limit, from the last request, or from where the wheels are when
     * engaging, so the request never jumps. If neither is known, the first
     * request goes out unlimited (the actuator still limits the wheels). */
    const float from = isnan(pd->last) ? in->actual : pd->last;
    if (!isnan(from)) {
        const float step = pd->max_rate * dt;
        request          = clampf(request, from - step, from + step);
    }

    pd->last = request;
    return request;
}
