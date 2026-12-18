#pragma once

/*
 * Lane-keeping controller: curvature feedforward plus PD on the lane error.
 *
 *   delta = atan(L * kappa_lane)  -  kp * e  -  kd * psi
 *           feedforward              feedback
 *
 *   e     = offset - target  [m]   how far left of the lane centre
 *   psi   = heading error    [rad] car heading - road heading, +left
 *   delta = front-wheel angle [rad], +left; clamped and rate-limited
 *
 * The feedforward is the steady angle that drives the lane centre's
 * curvature, so in a bend the feedback only has to correct errors, not hold
 * the car in the turn. The lane centre runs parallel to the road's centre
 * line at `target` (+left), so its curvature differs from the road's:
 * kappa_lane = kappa / (1 - kappa * target). On the default track's tightest
 * left-hander (kappa 0.093, right lane) that is 14 % less.
 *
 * Why psi is the "D" term: on the kinematic model, for small angles,
 *   e'   = v * psi
 *   psi' = (v / L) * (delta - delta_ff)
 * so with this control law
 *   e'' + (v * kd / L) e' + (v^2 * kp / L) e = 0
 *   wn   = v * sqrt(kp / L)            grows with speed
 *   zeta = kd / (2 * sqrt(kp * L))     does not depend on speed
 * The heading error is the lane error's rate divided by v, which is what
 * keeps the damping constant. What isn't modelled: the 20 ms period, the
 * LANE frame's age and the steering actuator's rate limit, all delays that
 * cost damping as wn grows, so at high speed.
 *
 * Pure C, no Zephyr: it can be compiled and tested on the host.
 */

/* What the controller needs each period. */
struct pd_input {
    float offset;    /* [m] from the road's centre line, +left */
    float heading;   /* [rad] car heading - road heading, +left */
    float curvature; /* [1/m] of the road's centre line, +left; NAN: no feedforward */
    float actual;    /* [rad] the wheels' actual angle; NAN if unknown */
};

struct pd {
    /* Set once. */
    float kp;        /* [rad/m] wheel angle per metre of lane error */
    float kd;        /* [rad/rad] wheel angle per radian of heading error */
    float target;    /* [m] the lane centre's offset from the road's centre line, +left */
    float wheelbase; /* [m] */
    float max_angle; /* [rad] clamp, both ways */
    float max_rate;  /* [rad/s] how fast the request may change */

    /* State. */
    float last; /* [rad] last request; NAN: not engaged (start from the actual angle) */

    /* The last period's parts, for the log. */
    float ff; /* [rad] feedforward */
    float fb; /* [rad] feedback (PD) */
};

/* Disengage: the next update starts its rate limit from the wheels' actual
 * angle instead of the last request. Call it whenever no command is sent. */
void pd_reset(struct pd* pd);

/* One control period, dt [s] since the last call. Offset and heading must be
 * valid; a NAN curvature only drops the feedforward. Returns the wheel angle
 * to request [rad]: clamped to +-max_angle, and moved at most max_rate * dt
 * from the last request. */
float pd_update(struct pd* pd, const struct pd_input* in, float dt);
