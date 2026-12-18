#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdint.h>
#include <avr/eeprom.h>

/* ==================== ALGORITHM (robot_logic6.h) ==================== */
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

/* ==================== HARDWARE ==================== */

/* Line follower v6.7. Logic, measurements and tuning: ALGORITHM part above.
 *
 * Pins (Arduino Uno):
 *   L298N IN1..IN4  D8..D11 (PB0..PB3)   right = A (IN1/IN2), left = B (IN3/IN4)
 *   Left sensor AO  A3, right sensor AO A4   (DO pins D3/D2 are only recorded)
 *   LCD             D4..D7 = D4..D7, RS A0, E A1, RW GND
 *   Buzzer          + A2, - A5 (passive; both legs driven, about 3 kHz).
 *                   Also works, quieter, with - on GND.
 *   Left red LED    D12 (PB4), right red LED D13 (PB5), each via 220 ohm:
 *                   on = this program sees black with that sensor
 *
 * The left wheel is powered at the start of each PWM period and the right
 * wheel at the end, so the motors draw current at different times.
 *
 * The sensors are read only while both motor pulses are off: a running motor
 * pulls both readings down by about 13 % (run3_v6.2.txt), which looked like
 * losing the line.
 *
 * Recorder: every change of state or sensor is kept in EEPROM (last 128).
 * It is printed at 115200 baud after each reset: python3 read_run.py
 */
#define RIGHT_FWD  (1 << PB0)
#define RIGHT_REV  (1 << PB1)
#define LEFT_REV   (1 << PB2)
#define LEFT_FWD   (1 << PB3)
#define MOTOR_MASK 0x0F
#define LED_L      (1 << PB4)
#define LED_R      (1 << PB5)

#define LCD_RS  (1 << PC0)
#define LCD_E   (1 << PC1)
#define BUZZER  (1 << PC2)
#define BUZZER2 (1 << PC5)
/* Alarm: 0.3 s steady 5 V (loud on an active buzzer), 0.3 s 2.9 kHz, 0.3 s 3.3 kHz (passive buzzer). */
static const uint8_t alarm_ticks[3] = { 0, 7, 6 };

static volatile uint8_t right_bits, left_bits, right_duty, left_duty;
static volatile uint8_t pwm_phase;
static volatile uint16_t ms_ticks;
static volatile uint8_t tone_on, tone_ticks;

/* 40 kHz: software PWM with 255 steps (157 Hz); 40 interrupts = 1 ms. */
ISR(TIMER1_COMPA_vect) {
    static uint8_t phase, tick, tone;
    uint8_t out = 0;
    if ((uint8_t)(254 - phase) < right_duty) out |= right_bits;
    if (phase < left_duty) out |= left_bits;
    PORTB = (PORTB & ~MOTOR_MASK) | out;
    if (++phase >= 255) phase = 0;
    pwm_phase = phase;
    if (tone_on && tone_ticks && ++tone >= tone_ticks) { tone = 0; PINC = BUZZER | BUZZER2; } /* Toggle both. */
    if (++tick >= 40) { tick = 0; ++ms_ticks; }
}

/* Motors off from phase p for long enough to read both sensors? */
static uint8_t quiet(uint8_t p) {
    return p >= left_duty + 4 && p + 12 + right_duty <= 254;
}

static uint16_t millis(void) {
    uint16_t t;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = ms_ticks; }
    return t;
}

static uint8_t mag(int16_t v) { if (v < 0) v = -v; return v > 255 ? 255 : (uint8_t)v; }

static void set_wheels(int16_t left, int16_t right) {
    left_duty = mag(left);
    left_bits = left > 0 ? LEFT_FWD : left < 0 ? LEFT_REV : 0;
    right_duty = mag(right);
    right_bits = right > 0 ? RIGHT_FWD : right < 0 ? RIGHT_REV : 0;
}

static uint16_t adc_read(uint8_t ch) {
    ADMUX = (1 << REFS0) | ch;
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)) {}
    return ADC;
}

static void buzzer(uint8_t on, uint8_t ticks) {
    if (on == tone_on && ticks == tone_ticks) return;
    tone_on = 0; tone_ticks = ticks;
    if (on) { PORTC |= BUZZER; PORTC &= ~BUZZER2; tone_on = 1; }   /* Opposite levels. */
    else { tone_on = 0; PORTC &= ~BUZZER; PORTC &= ~BUZZER2; }
}

/* ---- Run recorder (EEPROM ring of 8-byte records) ---- */
#define REC_N 128
typedef struct { uint8_t seq, what; uint16_t t; uint8_t l, r, vmin, duty; } rec_t;
/* seq 1..255; what = state | left flag 8 | right flag 16 | DO left 32 | DO right 64 | boot 128;
 * l, r = raw / 4; vmin = lowest supply / 20 mV since the previous record; duty = larger wheel power. */
static rec_t rec_q[6];
static uint8_t rec_head, rec_tail, rec_byte, rec_slot, rec_seq;

static void rec_add(rec_t e) {
    uint8_t n = (uint8_t)((rec_head + 1) % 6);
    if (n == rec_tail) return;                   /* Queue full: drop. */
    e.seq = rec_seq; rec_seq = rec_seq == 255 ? 1 : rec_seq + 1;
    rec_q[rec_head] = e; rec_head = n;
}
static void rec_poll(void) {                     /* Writes at most one byte, never waits. */
    if (rec_head == rec_tail || !eeprom_is_ready()) return;
    eeprom_write_byte((uint8_t *)(uintptr_t)(rec_slot * 8u + rec_byte), ((uint8_t *)&rec_q[rec_tail])[rec_byte]);
    if (++rec_byte == 8) { rec_byte = 0; rec_slot = (rec_slot + 1) % REC_N; rec_tail = (uint8_t)((rec_tail + 1) % 6); }
}

/* ---- 1602 LCD, 4-bit, write only ---- */
static void lcd_nibble(uint8_t n) {
    PORTD = (PORTD & 0x0F) | (uint8_t)(n << 4);
    _delay_us(2);
    PORTC |= LCD_E;
    _delay_us(3);
    PORTC &= ~LCD_E;
    _delay_us(3);
}
static void lcd_byte(uint8_t b, uint8_t is_data) {
    if (is_data) PORTC |= LCD_RS; else PORTC &= ~LCD_RS;
    lcd_nibble(b >> 4);
    lcd_nibble(b & 0x0F);
    _delay_us(80);
}
static void lcd_init(void) {
    _delay_ms(100);
    PORTC &= ~(LCD_RS | LCD_E);
    lcd_nibble(0x3); _delay_ms(5);
    lcd_nibble(0x3); _delay_us(150);
    lcd_nibble(0x3); _delay_us(150);
    lcd_nibble(0x2); _delay_us(150);
    lcd_byte(0x28, 0);
    lcd_byte(0x0C, 0);
    lcd_byte(0x06, 0);
    lcd_byte(0x01, 0);
    _delay_ms(5);
}
static void lcd_line(uint8_t row, const char *s) {
    lcd_byte(row ? 0xC0 : 0x80, 0);
    for (uint8_t i = 0; i < 16; ++i) lcd_byte(s[i], 1);
}

static void put_num(char *p, uint8_t w, int16_t v) {
    uint8_t neg = v < 0;
    uint16_t u = (uint16_t)(neg ? -v : v);
    for (uint8_t i = 0; i < w; ++i) p[i] = ' ';
    uint8_t i = w;
    do { p[--i] = '0' + u % 10; u /= 10; } while (u && i);
    if (neg && i) p[--i] = '-';
}

#ifdef TIMING_TEST
static uint16_t t_steps, t_fallback, t_samples;
#endif
static const char state_names[][4] = { "WAI", "KIK", "RUN", "SEA", "STP" };

static void putc_(char c) { while (!(UCSR0A & (1 << UDRE0))) {} UDR0 = c; }
static void dump_records(void) {                 /* Oldest first, then find where to continue. */
    uint8_t seq = eeprom_read_byte((uint8_t *)0), i = 1;
    for (; i < REC_N; ++i) {
        uint8_t want = seq == 255 ? 1 : seq + 1, got = eeprom_read_byte((uint8_t *)(uintptr_t)(i * 8u));
        if (got != want) break;
        seq = got;
    }
    rec_slot = i % REC_N;
    rec_seq = seq == 255 ? 1 : seq + 1;
    for (uint8_t k = 0; k < REC_N; ++k) {
        rec_t e; char n[7]; eeprom_read_block(&e, (void *)(uintptr_t)(((rec_slot + k) % REC_N) * 8u), 8);
        const uint16_t f[7] = { e.seq, e.what, e.t / 10, e.l * 4u, e.r * 4u, e.vmin * 20u, e.duty };
        putc_('#');
        for (uint8_t j = 0; j < 7; ++j) { put_num(n, 6, (int16_t)f[j]); for (uint8_t q = 0; q < 6; ++q) putc_(n[q]); }
        putc_('\r'); putc_('\n');
    }
}

int main(void) {
    PORTB &= ~(MOTOR_MASK | LED_L | LED_R);
    DDRB |= MOTOR_MASK | LED_L | LED_R;
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD &= ~((1 << PD2) | (1 << PD3));
    DDRD |= 0xF0;
    PORTC &= ~(LCD_RS | LCD_E | BUZZER | BUZZER2 | (1 << PC3) | (1 << PC4));
    DDRC |= LCD_RS | LCD_E | BUZZER | BUZZER2;
    DDRC &= ~((1 << PC3) | (1 << PC4));
    DIDR0 = (1 << ADC3D) | (1 << ADC4D);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

    UBRR0 = 16;                                     /* 115200 baud. */
    UCSR0A = 1 << U2X0;
    UCSR0B = 1 << TXEN0;
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);

    dump_records();
    lcd_init();
    lcd_line(0, "Line follow v6.7");
    lcd_line(1, "Put on the line ");

    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);
    TCNT1 = 0; OCR1A = 49;
    TIFR1 = (1 << OCF1A);
    TIMSK1 = (1 << OCIE1A);
    sei();

    ctl_t ctl = { 0 };
    /* Short 0.6 s beep at power-on: shows that the buzzer is connected. */
    uint8_t buzzing = 1, lcd_row = 0, samples = 0, fl = 0, fr = 0, last_key = 0xFF;
    uint16_t buzz_start = (uint16_t)(600 - BUZZ_MS), lcd_last = 0, ctl_last = 0, rec_last = 0;
    uint16_t vmin_rec = 9999, vmin_lcd = 9999;
    uint32_t sum_l = 0, sum_r = 0, any_l = 0, any_r = 0;
    uint8_t any_n = 0;
    int16_t raw_l = 0, raw_r = 0, ls = 0, rs = 0;

    rec_add((rec_t){ 0, 128, 0, 0, 0, 0, 0 });      /* Power-on or reset marker. */

    for (;;) {
        uint16_t now = millis();

        uint8_t p0 = pwm_phase, good = quiet(p0);
        uint16_t al = adc_read(3), ar = adc_read(4);
        uint8_t p1 = pwm_phase;
        if (good && p1 >= p0 && p1 + right_duty <= 255) { sum_l += al; sum_r += ar; ++samples; }
        else { any_l += al; any_r += ar; ++any_n; }
        rec_poll();

        /* Normally one step per PWM period (6.4 ms). After 14 ms use any reading. */
        uint16_t waited = (uint16_t)(now - ctl_last);
        if ((waited >= CONTROL_MS && samples) || (waited >= 14 && (samples || any_n))) {
            ctl_last = now;
#ifdef TIMING_TEST
            ++t_steps; if (!samples) ++t_fallback; t_samples += samples;
#endif
            if (!samples) { sum_l = any_l; sum_r = any_r; samples = any_n; }
            raw_l = sensor_comp((int16_t)(sum_l / samples), ls || rs);
            raw_r = sensor_comp((int16_t)(sum_r / samples), ls || rs);
            sum_l = sum_r = any_l = any_r = 0; samples = any_n = 0;
            fl = sees_black(fl, raw_l);
            fr = sees_black(fr, raw_r);
            if (fl) PORTB |= LED_L; else PORTB &= ~LED_L;   /* Single sbi/cbi: safe with the ISR. */
            if (fr) PORTB |= LED_R; else PORTB &= ~LED_R;

            static uint8_t armed;
            if (now >= START_DELAY_MS) armed = 1;
            if (ctl_step(&ctl, armed, fl, fr, normalise(raw_l), normalise(raw_r), now, &ls, &rs)) {
                buzzing = 1; buzz_start = now;
            }
#ifdef TIMING_TEST   /* Motor pins stay LOW; only the timing of these powers is tested. */
            static const uint8_t tl[5] = { 100, 0, 130, 60, 115 }, tr[5] = { 121, 140, 0, 131, 60 };
            static uint8_t tk; static uint16_t t0;
            if ((uint16_t)(now - t0) >= 1000) {
                const uint16_t f[5] = { tl[tk], tr[tk], t_steps, t_fallback, t_samples };
                putc_('T');
                for (uint8_t j = 0; j < 5; ++j) { char n[6]; put_num(n, 6, (int16_t)f[j]); for (uint8_t q = 0; q < 6; ++q) putc_(n[q]); }
                putc_('\r'); putc_('\n');
                t0 = now; t_steps = t_fallback = t_samples = 0; tk = (uint8_t)((tk + 1) % 5);
            }
            left_bits = right_bits = 0; left_duty = tl[tk]; right_duty = tr[tk];
#else
            set_wheels(ls, rs);
#endif

            /* Supply voltage from the internal 1.1 V reference. It needs about 1 ms
             * to settle after the sensors; median of 3 ignores single spikes. */
            for (uint8_t i = 0; i < 12; ++i) adc_read(0x0E);
            uint16_t a = adc_read(0x0E), b = adc_read(0x0E), d = adc_read(0x0E);
            if (a > b) { uint16_t x = a; a = b; b = x; }
            if (b > d) b = d;
            if (a > b) b = a;
            adc_read(3);                         /* Settle again on a sensor. */
            uint16_t mv = b ? (uint16_t)(1125300UL / b) : 0;
            if (mv < vmin_rec) vmin_rec = mv;
            if (mv < vmin_lcd) vmin_lcd = mv;

            uint8_t key = ctl.state | (fl << 3) | (fr << 4);
            if (key != last_key || (ctl.state == ST_RUN && (uint16_t)(now - rec_last) >= 1000)) {
                uint8_t pins = PIND;
                last_key = key; rec_last = now;
                rec_add((rec_t){ 0, (uint8_t)(key | (((pins >> PD3) & 1) << 5) | (((pins >> PD2) & 1) << 6)), now,
                    (uint8_t)(raw_l >> 2), (uint8_t)(raw_r >> 2), (uint8_t)(vmin_rec >= 5100 ? 255 : vmin_rec / 20),
                    mag(ls) > mag(rs) ? mag(ls) : mag(rs) });
                vmin_rec = 9999;
            }
        }

        if (buzzing && (uint16_t)(now - buzz_start) >= BUZZ_MS) buzzing = 0;
        /* Standing still: stopped after losing the line, or waiting off the line. */
        uint8_t still = ctl.state == ST_STOP || (ctl.state == ST_WAIT && now >= START_DELAY_MS + 300);
        buzzer(buzzing || (BUZZ_WHILE_STOPPED && still), alarm_ticks[(now / 300) % 3]);

        /* LCD, one line every 100 ms.
         * Line 1: "L:  90   R: 121"   wheel speeds (PWM 0..255)
         * Line 2: "RUN 100 100 4.9V"  state, normalised sensors, lowest supply */
        if ((uint16_t)(now - lcd_last) >= 100) {
            lcd_last = now;
            char s[17];
            for (uint8_t i = 0; i < 16; ++i) s[i] = ' ';
            if (lcd_row == 0) {
                s[0] = 'L'; s[1] = ':'; put_num(s + 2, 4, ls);
                s[9] = 'R'; s[10] = ':'; put_num(s + 11, 4, rs);
            } else {
                for (uint8_t i = 0; i < 3; ++i) s[i] = state_names[ctl.state][i];
                put_num(s + 4, 3, normalise(raw_l) / 10);
                put_num(s + 8, 3, normalise(raw_r) / 10);
                s[12] = '0' + (vmin_lcd / 1000) % 10; s[13] = '.'; s[14] = '0' + vmin_lcd / 100 % 10; s[15] = 'V';
                vmin_lcd = 9999;
            }
            s[16] = 0;
            lcd_line(lcd_row, s);
            lcd_row ^= 1;
        }
    }
}
