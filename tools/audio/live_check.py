# Judges a live run of the sound (--astro-live <dir> --audio-listen <dir>): python3 -I tools/audio/live_check.py <dir>
# listen.wav is what the AudioListener put out, marks.txt says when what happened.
import sys, os, wave, numpy as np
from scipy import signal
d = sys.argv[1]; fails = 0
def load(p):
    w = wave.open(p); return w.getframerate(), np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, w.getnchannels()) / 32767.
sr, x = load(os.path.join(d, 'listen.wav')); m = [l.split() for l in open(os.path.join(d, 'marks.txt'))]; t = [float(a) for a, _ in m]; n = [b for _, b in m]
def seg(i, a=0.25, b=0): e = t[i + 1] if i + 1 < len(t) else len(x) / sr; return x[int((t[i] + a) * sr):int((e - b) * sr)]
def db(y): return 86 + 20 * np.log10(np.sqrt((y ** 2).mean()) + 1e-9) if len(y) else -99
def bands(y): F, P = signal.welch(y.mean(1), sr, nperseg=2048); return (F * P).sum() / P.sum()
def check(ok, s):
    global fails; fails += not ok; print('PASS' if ok else 'FAIL', s)
idx = {}; [idx.setdefault(k, []).append(i) for i, k in enumerate(n)]
for k in n: pass
L = {k: db(seg(idx[k][0])) for k in idx}
print('dB SPL:', ', '.join(f'{k} {v:.1f}' for k, v in L.items()))
check(len(x) / sr > t[-1] - 0.5, f'recorded {len(x)/sr:.1f} s; longest run of exact zeros while sounding {max(len(r) for r in "".join("0" if v else "1" for v in (np.abs(x[int(t[0]*sr):int(t[idx["pause"][0]]*sr)]).sum(1) > 0)).split("0"))/sr*1000:.1f} ms')
# clicks: the largest jump between two samples round each cut, against the largest elsewhere in the same second
j = np.abs(np.diff(x, 2, axis=0)).max(1)
for i, k in enumerate(n):
    if k in ('cut_v', 'cut_tab', 'pause', 'resume', 'slow', 'normal', 'mute', 'unmute', 'none'):
        c = int(t[i] * sr); w = j[max(0, c - int(.03 * sr)):c + int(.08 * sr)].max(); o = j[max(0, c - int(1.5 * sr)):c + int(1.5 * sr)]; o = np.sort(o)[-int(.001 * len(o))]
        check(w < max(4 * o, 0.02), f'{k} at {t[i]:.2f} s: largest jump {w:.4f} (around it {o:.4f})')
y = seg(idx['pause'][0], 0.8); check(db(y) < 5, f'paused, from 0.8 s on: {db(y):.1f} dB'); check(db(seg(idx['none'][0], 0.4)) < 5, f"every part at 0 %: {db(seg(idx['none'][0], 0.4)):.1f} dB"); check(db(seg(idx['mute'][0])) < 0, f"muted: {db(seg(idx['mute'][0])):.1f} dB")
check(bands(seg(idx['slow'][0], 0.5)) < 0.75 * bands(seg(idx['walk2'][0])), f"slow motion x0.3: brightness {bands(seg(idx['walk2'][0])):.0f} -> {bands(seg(idx['slow'][0], 0.5)):.0f} Hz")
for k, s in (('left', 1), ('right', -1)): y = seg(idx[k][0], 0); lr = 20 * np.log10(np.sqrt((y[:, 0] ** 2).mean()) / np.sqrt((y[:, 1] ** 2).mean())); c = [(y[60:-60, 0] * np.roll(y[:, 1], -i)[60:-60]).sum() for i in range(-60, 61)]; late = (int(np.argmax(c)) - 60) / sr * 1000; check(s * lr > 1 and 0.3 < s * late < 0.8, f'{k}, 1.5 m off: left minus right {lr:.1f} dB, right ear {late:.2f} ms later (a head: 0.6)')
check(np.abs(x).max() < 0.95, f'peak {np.abs(x).max():.2f}'); print('PASS' if not fails else f'FAIL ({fails})'); sys.exit(fails > 0)
