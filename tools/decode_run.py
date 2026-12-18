"""Decode a raw EEPROM copy of the v6 recorder.  python3 decode_run.py run1_eeprom.bin"""
import sys
b = open(sys.argv[1], 'rb').read(); R = [b[i*8:i*8+8] for i in range(128)]
i = 1
while i < 128 and R[i][0] == (1 if R[i-1][0] == 255 else R[i-1][0] + 1): i += 1
R = R[i % 128:] + R[:i % 128]
st = ['WAIT', 'KICK', 'RUN', 'SEARCH', 'STOP', '?', '?', '?']
print(' time    state  flag  DO   rawL rawR  minV  power')
for r in R:
    if r[0] in (0, 255) and r[1] == 255: continue
    w, t = r[1], r[2] + 256 * r[3]
    if w & 128: print('---- power on / reset ----'); continue
    print(f'{t/1000:6.2f}  {st[w&7]:6}  {w>>3&1}{w>>4&1}   {w>>5&1}{w>>6&1}   {r[4]*4:4} {r[5]*4:4}  {r[6]/50:4.2f}  {r[7]:4}')
