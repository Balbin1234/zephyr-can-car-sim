#include "pi.h"

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void pi_reset(struct pi* pi)
{
    pi->integral = 0.0f;
}

float pi_update(struct pi* pi, float error, float dt)
{
    /* The output with the integral as it stands. */
    const float u = pi->kp * error + pi->ki * pi->integral;

    /* Anti-windup (conditional integration). While the output is at a limit
     * and the error pushes further into it, the car is already doing all it
     * can: integrating would only store up a push that has to be unwound
     * later, as overshoot. Integrating the other way (unwinding) is always
     * allowed. Only the stored integral is affected, never this output. */
    const int pushing_past_max = u >= 1.0f && error > 0.0f;
    const int pushing_past_min = u <= -1.0f && error < 0.0f;
    if (!pushing_past_max && !pushing_past_min) {
        pi->integral += error * dt; /* used from the next period on */
    }

    return clampf(u, -1.0f, 1.0f);
}
