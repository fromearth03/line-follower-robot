#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>

static void stop(void) { PORTB &= ~0x0F; }
static void print(const char *s) {
    while (*s) {
        while (!(UCSR0A & (1 << UDRE0))) {}
        UDR0 = *s++;
    }
}
int main(void) {
    stop();
    DDRB |= 0x0F;  /* D8-D11 -> IN1-IN4. */
    UBRR0H = 0;
    UBRR0L = 103;
    UCSR0A = 0;
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
    print("Motor test ready. a = OUT1/OUT2, b = OUT3/OUT4.\r\n");
    while (1) {
        if (!(UCSR0A & (1 << RXC0))) continue;
        unsigned char status = UCSR0A;
        unsigned char cmd = UDR0;
        if (status & ((1 << FE0) | (1 << DOR0) | (1 << UPE0))) {
            stop();
            continue;
        }
        stop();
        if (cmd == 'a' || cmd == 'b') {
            print(cmd == 'a' ? "Motor A: 300 ms\r\n" : "Motor B: 300 ms\r\n");
            PORTB = (PORTB & ~0x0F) | (cmd == 'a' ? 0x01 : 0x04);
            for (unsigned char i = 0; i < 30; ++i) {
                _delay_ms(10);
                if (UCSR0A & (1 << RXC0)) {
                    unsigned char incoming = UDR0;
                    if (incoming == 's') break;
                }
            }
            stop();
            /* Discard queued commands so one burst cannot repeat tests. */
            while (UCSR0A & (1 << RXC0)) { (void)UDR0; }
            print("Stopped.\r\n");
        }
    }
}
