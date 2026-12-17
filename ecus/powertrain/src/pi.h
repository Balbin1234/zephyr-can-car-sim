#pragma once

/*
 * PI speed controller: u = kp * e + ki * (integral of e dt), e = target - speed.
 *
 * u is one signed "pedal" value in -1..1: positive means throttle, negative
 * means brake, so the two can never be pressed together. The caller maps it
 * to DRIVE_CMD.
 *
 * Pure C, no Zephyr: it can be compiled and tested on the host.
 */
struct pi {
    float kp;       /* [1/(m/s)] pedal per m/s of error */
    float ki;       /* [1/m] pedal per (m/s * s) of accumulated error */
    float integral; /* [m] integral of the error so far */
};

/* Forget the accumulated error. Call it whenever the error stops meaning
 * anything (an input lost), so the next valid period starts clean. */
void pi_reset(struct pi* pi);

/* One control period: error [m/s], dt [s] since the last call. Returns u,
 * clamped to -1..1. Integrates only when that doesn't push further into a
 * limit (anti-windup). */
float pi_update(struct pi* pi, float error, float dt);
