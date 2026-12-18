# Line follower robot (Arduino Uno, bare-metal AVR C)

A two-wheel robot that follows a wide black line on a white surface. It is written in C directly on the ATmega328P registers, without the Arduino library.

- PD control on two analog infrared sensors
- Software PWM from a Timer1 interrupt (40 kHz, 255 steps, 157 Hz)
- Searches for the line when it is lost, then stops and sounds the buzzer
- 16x2 LCD shows the PWM value of each wheel (0 to 255) and the robot state
- Two red LEDs show which sensor sees black

## Files

| File | Purpose |
|---|---|
| `line_follower_v6.c` | Hardware: pins, timer interrupt, ADC, LCD, buzzer, main loop |
| `robot_logic6.h` | Control algorithm and all tuning values |
| `line_follower_v6.hex` | Compiled firmware, version 6.7 |
| `test_logic6.c` | Tests of the algorithm that run on a PC |
| `sim_wobble.c` | PC simulation used to compare versions for wobble |
| `flash.sh` | Uploads a hex file from Linux |
| `atmel_studio/` | The same program in one `main.c`, with steps for Atmel Studio 7 |
| `recordings/` | Data recorded by the robot on the track |
| `tools/` | Sensor test, motor test and scripts that read the recorder |

## Wiring

| Part | Arduino Uno |
|---|---|
| L298N IN1, IN2 (right motor) | D8, D9 |
| L298N IN3, IN4 (left motor) | D10, D11 |
| Left sensor AO / DO | A3 / D3 |
| Right sensor AO / DO | A4 / D2 |
| LCD RS, E | A0, A1 |
| LCD D4 to D7 (RW to GND) | D4 to D7 |
| Buzzer + / - | A2 / A5 |
| Left / right red LED, each through 220 ohm | D12 / D13 |

The ENA and ENB jumpers stay on the L298N, so the PWM is on the IN pins. Battery, L298N and Arduino share one ground. The battery supply goes to VIN, never to the 5V pin.

## How it works

1. Both sensors are read while the motor pulses are off, then scaled to 0 (white) to 1000 (black).
2. The error is the difference between the sensors. It is smoothed to remove noise.
3. PD control: `u = error + 1.5 * (change of error)`. Small values of `u` (below 70) are ignored.
4. In a turn the inner wheel slows down by up to 70 % and the outer wheel speeds up.
5. If both sensors lose the line, the robot turns towards the side where it last saw it. If that fails, it stops and the buzzer sounds.

States: WAIT, KICK (short push to start the wheels), RUN, SEARCH, STOP.

## Build, test and upload (Linux)

```bash
gcc -Wall -Wextra -o /tmp/t6 test_logic6.c -lm && /tmp/t6
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o line_follower_v6.elf line_follower_v6.c
avr-objcopy -O ihex -R .eeprom line_follower_v6.elf line_follower_v6.hex
./flash.sh line_follower_v6.hex
```

`flash.sh` needs `avrdude` and `python3-serial`. The port is `/dev/ttyACM0`; change it with `PORT=/dev/ttyUSB0 ./flash.sh ...`. For Windows see `atmel_studio/STEPS.txt`.

## Status

- Version 6.6 followed the real track without wobble, but was too fast and missed some turns.
- Version 6.7 (this one) uses the same steering at a lower speed. It passes the PC tests and is flashed on the robot, but has not been confirmed on the track yet.
- The Atmel Studio steps have not been tried on a Windows PC yet.
- There are no wheel encoders. The LCD shows PWM values, not measured speed.
