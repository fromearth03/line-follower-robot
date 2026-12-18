/* Line follower v6.7: v5 logic, corrected with measurements of 2026-12-13.
 * Pure code, no registers: also compiles on a PC (test_logic6.c).
 *
 * Measured on the track: white 43 / 40, black 878 / 873, noise 1-2 counts
 * (motors off). Lowest supply samples: 3.8 V with one motor turning the robot,
 * 3.07 V with both (may include measuring spikes, see README). The robot
 * starts to rotate at about power 80 (estimated by eye).
 *
 * Changes from v5:
 * - Fixed white/black references. Anything darker than BLACK_REF counts as
 *   fully black, so both sensors read exactly 1000 when centred.
 * - On/off-line flags come from the analog value with a wide gap, not from DO.
 * - Turns and search use one motor only (no spin, no reverse): less current.
 * - The driving wheel never gets less than TURN_POWER in a turn (no stall).
 *
 * v6.1, from the recorded track run (run1_eeprom.bin): floor of other colours
 * reads 200-600 and counted as line above 500, so the robot circled left on it
 * for ever. Now only real black (above 720) counts, and the robot stops when
 * both sensors have not been on black together for LOST_MS.
 *
 * v6.2, from the run of 2026-12-18 (run2_wobble_v6.1.txt): v6.1 swung left and
 * right about once a second. A sensor at the edge of the line reads about 640
 * with the other at 820-930. That counted as "off the line" and stopped one
 * wheel. Now the edge gives a gentle turn in proportion to the difference, and
 * a wheel stops only when a sensor is really over white (PIVOT_WHITE).
 *
 * v6.4, from run5_v6.3.txt: with the motors running all readings are about 12 %
 * lower (656 running, 730 at the moment of stopping), so black looked like a
 * lost line: corrected in sensor_comp(). The right wheel was too weak to turn
 * the car (stuck up to 3 s): more turning power, which grows while a turn
 * makes no progress, and a push when a wheel starts from standstill.
 *
 * v6.6, from run7_v6.5.txt: v6.5 (v6 steering) ignored the edge of the line,
 * ended with one sensor fully on white, stayed 1 to 3.5 s in a one-wheel turn
 * and then jumped across the line. Now the edge already gives a firm turn with
 * both wheels rolling, and turning power stays moderate (v6.4 had too much).
 *
 * v6.7, from run9_v6.6.txt: v6.6 did not wobble but was too fast for the
 * turns. Same steering, lower speed. Shiny spots on the line read about 650 on
 * both sensors and no longer count as a lost line (SEE_WHITE). When the line is
 * found again both wheels go to straight speed at once (SOFT_FIND).
 *
 * Speeds are PWM 0..255.
 */
#ifndef ROBOT_LOGIC6_H
#define ROBOT_LOGIC6_H
#include <stdint.h>

/* ---- Tuning (change one at a time) ---- */
#ifndef SPEED_LEFT
#define SPEED_LEFT       86   /* Straight speed, left wheel. */
#endif
#ifndef TRIM_R_PCT
#define TRIM_R_PCT       121   /* Right wheel = left x this %. Drifts right: raise. Drifts left: lower. */
#endif
#ifndef TURN_POWER
#define TURN_POWER       130   /* Left wheel power in a full right turn or search. */
#endif
#ifndef STEER_PCT
#define STEER_PCT        70   /* Inner wheel cut in a normal turn: it always keeps rolling. Only a pivot stops it. */
#endif
#ifndef DAMPING
#define DAMPING          150   /* %. Eases a turn while the car is already returning (the D of PID). */
#endif
#ifndef STEER_GAIN
#define STEER_GAIN       150   /* Steering strength, %. Wobbles: lower. Runs off in curves: raise. */
#endif
#ifndef DEADBAND
#define DEADBAND         70   /* Sensor difference (of 1000) treated as centred. */
#endif
#define FILTER             3   /* Error smoothing: higher = smoother but slower. */
#ifndef HARD_TURN_MS
#define HARD_TURN_MS     100   /* One sensor really on white this long: inner wheel stops (pivot). */
#endif
#define SLEW               8   /* Max speed change per 5 ms step. */
#ifndef TURN_RIGHT
#define TURN_RIGHT       140   /* Right wheel power in a full left turn or search. */
#endif
#ifndef STUCK_MS
#define STUCK_MS         500   /* Turning longer than this: add power, 1 per 10 ms ... */
#endif
#ifndef STUCK_MAX
#define STUCK_MAX        30   /* ... up to this much. */
#endif
#ifndef SOFT_FIND
#define SOFT_FIND          1
#endif
#define GRACE_MS          80   /* Line gone for less than this: keep going as before. */
#define MOTOR_COMP_PCT   113   /* Sensor correction while the motors run. */
#define KICK_LEFT        130   /* Start-up kick from standstill (lower than v5: less voltage dip). */
#define KICK_RIGHT       165
#define KICK_MS          100
#define CONTROL_MS         5
#define START_DELAY_MS  1500   /* After power-on, then go as soon as a sensor sees the line. */
#ifndef SEARCH_MS
#define SEARCH_MS        1300   /* Give up searching after this, then stop and buzz. */
#endif
#define LOST_MS         3000   /* Not centred on the line for this long: stop and buzz. */
#define RESUME_MS        200   /* Stopped: both sensors on black this long = go again. */
#define BUZZ_MS         1000
#define BUZZ_WHILE_STOPPED 1   /* 1 = buzz the whole time the car is stopped. */

/* Sensor references (raw 0..1023). */
#define WHITE_REF         60   /* Track white measured 40-43. */
#ifndef BLACK_REF
#define BLACK_REF        1000   /* No clipping: the edge of the line must be visible early. */
#endif
#ifndef PIVOT_WHITE
#define PIVOT_WHITE      200   /* Below (raw): really off the line, so turn sharply. */
#endif
#define EDGE_OK          500   /* Both sensors above this (raw), one on black: still on the line. */
#define SEE_BLACK        720   /* Above: on the line. Track black 745-994, other floors up to 640. */
#define SEE_WHITE        560   /* Below: off the line. Between: keep the last answer. */

/* Undo the drop of the readings while the motors run. */
static inline int16_t sensor_comp(int16_t raw, uint8_t motors_on)
{
    if (!motors_on) return raw;
    int32_t v = (int32_t)raw * MOTOR_COMP_PCT / 100;
    return v > 1023 ? 1023 : (int16_t)v;
}

static inline int16_t normalise(int16_t raw)
{
    if (raw <= WHITE_REF) return 0;
    if (raw >= BLACK_REF) return 1000;
    return (int16_t)((int32_t)(raw - WHITE_REF) * 1000 / (BLACK_REF - WHITE_REF));
}

static inline uint8_t sees_black(uint8_t last, int16_t raw)
{
    return raw > SEE_BLACK ? 1 : raw < SEE_WHITE ? 0 : last;
}

#define SPEED_RIGHT ((int16_t)((int32_t)SPEED_LEFT * TRIM_R_PCT / 100))

enum { ST_WAIT, ST_KICK, ST_RUN, ST_SEARCH, ST_STOP };

typedef struct {
    uint8_t state;
    int8_t last_dir;        /* +1 line last seen on the left, -1 right, 0 unknown. */
    int8_t one_side;        /* +1 only left DO black, -1 only right, 0 otherwise. */
    int16_t es;             /* Error averaged over about 0.1 s, for the damping. */
    int16_t ef;             /* Smoothed error. */
    int16_t cur_l, cur_r;   /* Current (slewed) speeds. */
    uint16_t since, side_since, resume_since, centred_at, seen_at, turn_at;
    int8_t turning;         /* Direction of the present turn, 0 = straight. */
} ctl_t;

static inline int16_t v6_slew(int16_t cur, int16_t target)
{
    if (target > cur + SLEW) return cur + SLEW;
    if (target < cur - SLEW) return cur - SLEW;
    return target;
}

/* Extra power after a turn has lasted t ms. */
static inline int16_t v6_stuck(uint16_t t)
{
    if (t <= STUCK_MS) return 0;
    t = (uint16_t)((t - STUCK_MS) / 10);
    return t > STUCK_MAX ? STUCK_MAX : (int16_t)t;
}

/* Scale v by (1000 - cut) / 1000. */
static inline int16_t v6_scale(int16_t v, int32_t cut)
{
    if (cut >= 1000) return 0;
    if (cut <= 0) return v;
    return (int16_t)((int32_t)v * (1000 - cut) / 1000);
}

static inline uint8_t ctl_step(ctl_t *c, uint8_t armed, uint8_t dl, uint8_t dr,
                               int16_t nl, int16_t nr, uint16_t now,
                               int16_t *left, int16_t *right)
{
    uint8_t on = dl || dr;
    uint8_t next = c->state;
    if (on || c->state != ST_RUN) c->seen_at = now;

    if (!armed) {
        next = ST_WAIT;
    } else switch (c->state) {
    case ST_WAIT:
        if (on) next = ST_KICK;
        break;
    case ST_STOP:
        if (!(dl && dr)) c->resume_since = now;
        if ((uint16_t)(now - c->resume_since) >= RESUME_MS) next = ST_KICK;
        break;
    case ST_KICK:
        if ((uint16_t)(now - c->since) >= KICK_MS) next = ST_RUN;
        break;
    case ST_RUN:
        if ((uint16_t)(now - c->seen_at) >= GRACE_MS) next = c->last_dir ? ST_SEARCH : ST_STOP;
        break;
    case ST_SEARCH:
        if (on) next = ST_RUN;
        else if ((uint16_t)(now - c->since) >= SEARCH_MS) next = ST_STOP;
        break;
    }

    /* Circling on something that is not the line: give up. */
    uint8_t centred = on && nl > normalise(EDGE_OK) && nr > normalise(EDGE_OK);
    if (centred || next == ST_WAIT || next == ST_KICK || next == ST_STOP) c->centred_at = now;
    else if ((uint16_t)(now - c->centred_at) >= LOST_MS) next = ST_STOP;

    uint8_t stopped_now = 0;
    if (next != c->state) {
        if (next == ST_KICK) { c->ef = 0; c->es = 0; c->one_side = 0; }
        if (next == ST_RUN && c->state == ST_SEARCH) {
            c->ef = c->es = nl - nr;
            if (SOFT_FIND) { c->cur_l = SPEED_LEFT; c->cur_r = SPEED_RIGHT; }  /* Stop rotating at once. */
        }
        if (next == ST_RUN && c->state == ST_KICK) { c->cur_l = SPEED_LEFT; c->cur_r = SPEED_RIGHT; }
        if (next == ST_STOP) { stopped_now = 1; c->last_dir = 0; c->resume_since = now; }
        c->state = next;
        c->since = now;
    }

    switch (c->state) {
    case ST_KICK:
        *left = KICK_LEFT;
        *right = KICK_RIGHT;
        return stopped_now;
    case ST_RUN: {
        if (!on) {                       /* Line gone for a moment: keep the same speeds. */
            *left = c->cur_l;
            *right = c->cur_r;
            return stopped_now;
        }
        /* 1. Smoothed error with dead zone. */
        int16_t e = nl - nr;
        c->ef += (e - c->ef) / FILTER;
        c->es += (c->ef - c->es) / 12;
        int16_t u = c->ef + (int16_t)((int32_t)(c->ef - c->es) * DAMPING / 100);
        int16_t a = u < 0 ? -u : u;
        int32_t m = a > DEADBAND ? (int32_t)(a - DEADBAND) * STEER_GAIN / 100 : 0;
        if (m > 1000) m = 1000;

        int8_t side = (dl && nr < normalise(PIVOT_WHITE)) ? 1 : (dr && nl < normalise(PIVOT_WHITE)) ? -1 : 0;
        if (side != c->one_side) { c->one_side = side; c->side_since = now; }
        if (side) c->last_dir = side;
        else if (c->ef > DEADBAND) c->last_dir = 1;
        else if (c->ef < -DEADBAND) c->last_dir = -1;

        /* 3. Pivot when one sensor has been off the line for a while. */
        uint8_t pivot = side && (uint16_t)(now - c->side_since) >= HARD_TURN_MS;
        if (pivot) m = 1000;
        int8_t dir = pivot ? side : (u > 0 ? 1 : -1);

        /* 2. Cut the inner wheel; keep the driving wheel strong enough to turn. */
        int16_t tl = SPEED_LEFT, tr = SPEED_RIGHT;
        int32_t steer = pivot ? 1000 : m * STEER_PCT / 100;
        if (m > 0 && dir > 0) {
            tl = v6_scale(SPEED_LEFT, steer);
            tr += (int16_t)((int32_t)(TURN_RIGHT - SPEED_RIGHT) * m / 1000);
        } else if (m > 0) {
            tr = v6_scale(SPEED_RIGHT, steer);
            tl += (int16_t)((int32_t)(TURN_POWER - SPEED_LEFT) * m / 1000);
        }

        /* A real turn that takes long: the driving wheel is stuck, add power. */
        int8_t turning = m > 300 ? dir : 0;
        if (turning != c->turning) { c->turning = turning; c->turn_at = now; }
        int16_t extra = v6_stuck((uint16_t)(now - c->turn_at));
        if (turning > 0) tr += extra;
        else if (turning < 0) tl += extra;

        /* 4. Smooth changes. */
        c->cur_l = v6_slew(c->cur_l, tl);
        c->cur_r = v6_slew(c->cur_r, tr);
        *left = c->cur_l;
        *right = c->cur_r;
        return stopped_now;
    }
    case ST_SEARCH:  /* One wheel drives, the other stands: turn back to the line. */
        c->turning = 0;
        c->cur_l = v6_slew(c->cur_l, c->last_dir > 0 ? 0 : TURN_POWER + v6_stuck((uint16_t)(now - c->since)));
        c->cur_r = v6_slew(c->cur_r, c->last_dir > 0 ? TURN_RIGHT + v6_stuck((uint16_t)(now - c->since)) : 0);
        *left = c->cur_l;
        *right = c->cur_r;
        return stopped_now;
    default:
        *left = 0;
        *right = 0;
        return stopped_now;
    }
}

#endif
