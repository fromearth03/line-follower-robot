/* PC test of robot_logic6.h:  gcc -Wall -Wextra -o /tmp/t6 test_logic6.c -lm && /tmp/t6 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "robot_logic6.h"

static ctl_t c; static int16_t l, r; static uint16_t now; static int fails; static uint8_t fl, fr;
static uint8_t raw(int rl, int rr, int ms) {       /* feed raw sensor readings */
    uint8_t s = 0;
    for (int i = 0; i < ms; i += CONTROL_MS, now += CONTROL_MS) {
        int16_t a = sensor_comp((int16_t)rl, l || r), b = sensor_comp((int16_t)rr, l || r);
        fl = sees_black(fl, a); fr = sees_black(fr, b);
        s |= ctl_step(&c, 1, fl, fr, normalise(a), normalise(b), now, &l, &r);
    }
    return s;
}
#define CHECK(x, m) do { int ok_ = (x); if (!ok_) ++fails; printf("%s %-50s st=%d l=%d r=%d\n", ok_ ? "ok:  " : "FAIL:", m, c.state, l, r); } while (0)

/* Circle (radius R cm, 0 = straight) simulated for 30 s. Geometry and motor
 * model are ASSUMED (not measured): checks signs and stability only. */
static void sim(double R, int dir, double half, double gain_r, const char *name) {
    ctl_t z = {0}; c = z; fl = fr = 0; now = 0; l = r = 0;
    double x = 0, y = R ? -dir * 0.0 : 0, h = 0, vl = 0, vr = 0, worst = 0; int lost = 0, stops = 0;
    for (int i = 0; i < 6000; ++i) {
        double s[2];
        for (int k = 0; k < 2; ++k) {
            double side = k ? -1.25 : 1.25, sx = x + 8 * cos(h) - side * sin(h), sy = y + 8 * sin(h) + side * cos(h);
            double d = R ? fabs(hypot(sx, sy - dir * R) - R) : fabs(sy);
            double b = (half - d) / 0.4 + 0.5; b = b < 0 ? 0 : b > 1 ? 1 : b;
            s[k] = 42 + 833 * b + rand() % 5 - 2;
        }
        stops += raw((int)s[0], (int)s[1], CONTROL_MS);
        if (c.state == ST_SEARCH) ++lost;
        double tl = l > 50 ? (l - 50) * 0.6 : 0, tr = r > 50 ? (r - 50) * 0.6 * gain_r : 0;
        vl += (tl - vl) * 0.08; vr += (tr - vr) * 0.08;
        h += (vr - vl) / 13 * 0.005; x += (vl + vr) / 2 * cos(h) * 0.005; y += (vl + vr) / 2 * sin(h) * 0.005;
        double d = R ? fabs(hypot(x, y - dir * R) - R) : fabs(y); if (d > worst) worst = d;
    }
    int good = !stops && worst < 8; if (!good) ++fails;
    printf("%s sim %-32s farthest %.1f cm, searching %.1f s, stops %d\n", good ? "ok:  " : "FAIL:", name, worst, lost * 0.005, stops);
}

int main(void) {
    now = 60000;
    raw(43, 40, 300);   CHECK(c.state == ST_WAIT && !l && !r, "white floor: waits");
    raw(878, 873, 10);  CHECK(c.state == ST_KICK, "put on line: starts without lifting");
    raw(878, 873, 400); CHECK(l == SPEED_LEFT && r == SPEED_RIGHT, "878/873 straight");
    raw(745, 994, 400); CHECK(l >= SPEED_LEFT && r > 85, "745/994 (07 Dec black) nearly straight");
    raw(878, 40, 400);  CHECK(l == 0 && r >= TURN_POWER, "878/40: turn left, strong right wheel");
    raw(43, 40, 100);   CHECK(c.state == ST_SEARCH && l == 0 && r >= TURN_POWER, "lost: turn back left, one motor");
    raw(878, 873, 400); CHECK(c.state == ST_RUN && l == SPEED_LEFT, "found");
    raw(43, 873, 400);  CHECK(r == 0 && l >= TURN_POWER, "43/873: turn right, strong left wheel");
    CHECK(raw(43, 40, SEARCH_MS + GRACE_MS + 50) && !l && !r, "not found: stop + buzz");
    raw(878, 873, RESUME_MS + 20); CHECK(c.state == ST_KICK, "back on line: restarts");
    /* Recorded 13 Dec, 36-49 s: the loop on coloured floor. */
    raw(878, 873, 600); raw(248, 916, 180); raw(240, 596, 140);
    CHECK(c.state != ST_STOP, "left the line onto coloured floor: tries to return");
    { int stop = 0, t = 0;
      for (; t < 14000 && !stop; t += 1000) { stop |= raw(504, 296, 900); stop |= raw(246, 370, 100); }
      CHECK(stop && c.state == ST_STOP && t <= 4000, "coloured floor loop: stops, no endless circling"); }
    CHECK(!raw(640, 565, 1000) && c.state == ST_STOP, "desk 640/565: stays stopped");
    raw(878, 40, 1000); CHECK(c.state == ST_STOP, "stopped, one sensor on black: stays stopped");
    raw(878, 873, RESUME_MS + 20); CHECK(c.state == ST_KICK, "stopped, both on black: restarts");
    raw(878, 873, 400);
    { int stop = raw(878, 40, LOST_MS + 100); CHECK(stop && !l && !r, "one side black for 3 s: stops"); }
    /* Recorded 18 Dec: edge of the line. v6.1 stopped one wheel here and wobbled. */
    raw(878, 873, RESUME_MS + 600);
    raw(636, 896, 400); CHECK(c.state == ST_RUN && r > 70 && r < SPEED_RIGHT && l >= SPEED_LEFT, "edge 636/896: gentle right, both wheels on");
    raw(868, 632, 400); CHECK(c.state == ST_RUN && l > 55 && r >= SPEED_RIGHT && l < SPEED_LEFT, "edge 868/632: gentle left, both wheels on");
    { int stop = raw(636, 896, 5000); CHECK(!stop && c.state == ST_RUN, "edge for 5 s: keeps driving"); }
    raw(724, 150, 200); CHECK(l == 0 && r >= TURN_POWER, "724/150: really off, sharp left");
    raw(878, 873, 400); CHECK(l == SPEED_LEFT && r == SPEED_RIGHT, "back on black: straight");
    /* Recorded 18 Dec, run5: black reads 656/656 with the motors on. */
    raw(656, 656, 2000); CHECK(c.state == ST_RUN && l == SPEED_LEFT && r == SPEED_RIGHT, "656/656 while driving: straight, no stop");
    raw(577, 573, 3500); CHECK(c.state == ST_RUN && l >= SPEED_LEFT - 5 && r >= SPEED_RIGHT - 5, "shiny spot (shown as 652/648): drives on");
    raw(656, 656, 300);
    raw(300, 300, 50);  CHECK(c.state == ST_RUN && l > 60 && r > 90, "line gone 50 ms: keeps going");
    raw(780, 780, 400);
    raw(772, 252, 250); { int r0 = r; raw(772, 252, 600); CHECK(r > r0 + 20 && r <= TURN_RIGHT + STUCK_MAX, "left turn stuck: right wheel gets more power"); }
    raw(780, 780, 400); CHECK(l == SPEED_LEFT && r == SPEED_RIGHT, "then straight again");
    sim(0, 1, 2.5, 0.77, "straight, balanced");
    sim(0, 1, 2.5, 0.65, "straight, right motor weak");
    sim(0, 1, 2.5, 0.9, "straight, right motor strong");
    sim(40, 1, 2.5, 0.77, "left curve R 40 cm");
    sim(40, -1, 2.5, 0.77, "right curve R 40 cm");
    sim(20, 1, 2.5, 0.77, "left curve R 20 cm");
    sim(20, -1, 2.5, 0.77, "right curve R 20 cm");
    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return !!fails;
}
