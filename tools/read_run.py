"""Print the run stored by line_follower_v6.  python3 read_run.py"""
import serial, time
b = b''
for attempt in range(4):               # The USB chip sometimes keeps an old speed: set it again.
    s = serial.Serial('/dev/ttyACM0', 9600); time.sleep(0.1); s.baudrate = 115200; s.timeout = 0.3
    t = time.time() + 4; b = b''
    while time.time() < t: b += s.read(512)
    s.close()
    if b.count(b'#') > 100: break
else: raise SystemExit('No readable recording received.')
st = ['WAIT', 'KICK', 'RUN', 'SEARCH', 'STOP', '?', '?', '?']
print(' time    state  flag  DO   rawL rawR  minV  power')
for l in b.decode(errors='replace').splitlines():
    f = l.lstrip('#').split()
    if not l.startswith('#') or len(f) != 7 or f[0] in ('0', '255') and f[1] == '255': continue
    q, w, tm, rl, rr, v, d = map(int, f)
    if w & 128: print('---- power on / reset ----'); continue
    print(f'{tm/100:6.2f}  {st[w&7]:6}  {w>>3&1}{w>>4&1}   {w>>5&1}{w>>6&1}   {rl:4} {rr:4}  {v/1000:4.2f}  {d:4}')
