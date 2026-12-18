#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>

static void send(char c) {
    while (!(UCSR0A & (1 << UDRE0))) {}
    UDR0 = c;
}
static void print(const char *s) {
    while (*s) send(*s++);
}
int main(void) {
    /* Hold IN1-IN4 (D8-D11) LOW throughout this sensor-only test. */
    PORTB &= ~0x0F;
    DDRB |= 0x0F;
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD &= ~((1 << PD2) | (1 << PD3));
    UBRR0H = 0;
    UBRR0L = 103; /* 9600 baud with 16 MHz clock, normal speed. */
    UCSR0A = 0;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
    print("Sensor test: motors held stopped\r\n");
    while (1) {
        unsigned char pins = PIND;
        print("Left D3: ");
        send((pins & (1 << PD3)) ? '1' : '0');
        print(" | Right D2: ");
        send((pins & (1 << PD2)) ? '1' : '0');
        print("\r\n");
        _delay_ms(200);
    }
}
