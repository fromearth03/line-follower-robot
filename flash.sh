#!/bin/bash
# Usage: ./flash.sh file.hex   Resets the board over USB, uploads, retries up to 8 times.
P=${PORT:-/dev/ttyACM0}
for i in 1 2 3 4 5 6 7 8; do
  python3 -c "
import serial,time
s=serial.Serial('$P',1200); s.dtr=False; time.sleep(0.1); s.dtr=True; time.sleep(0.05); s.close()"
  sleep 0.25
  if timeout 20 avrdude -c arduino -p m328p -P "$P" -b 115200 -U flash:w:"$1":i 2>&1 | grep 'flash verified'; then exit 0; fi
  echo "try $i failed"; sleep 2
done
exit 1
