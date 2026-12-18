#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdint.h>
#include <avr/eeprom.h>
#include "robot_logic6.h"

/* Line follower v6.7. Logic, measurements and tuning: robot_logic6.h.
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
