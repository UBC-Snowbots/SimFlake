# Look at sounds: waveform + spectrogram of each WAV in one picture, and the numbers that map to what people say (claude/sound-model.md).
# python3 -I tools/audio/look.py out.png a.wav [b.wav ...] [--t0 s --t1 s] [--ref dB]     (digital full scale = 86 dB SPL)
import sys, wave, numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from scipy import signal
a = sys.argv[1:]; opt = {}
for k in ('--t0', '--t1', '--ref'):
    if k in a: i = a.index(k); opt[k] = float(a[i + 1]); del a[i:i + 2]
out, files = a[0], a[1:]
fig, ax = plt.subplots(2, len(files), figsize=(min(4.2 * len(files) + 1, 19), 6), squeeze=False, gridspec_kw={'height_ratios': [1, 3]})
print(f"{'file':28s} {'dB SPL':>7s} {'peak':>6s} {'crest':>6s} {'centroid':>8s} {'>2.5k':>6s} {'<200':>6s} {'kurt':>6s} {'flat':>5s} {'L/R dB':>6s}")
for j, f in enumerate(files):
    w = wave.open(f); sr = w.getframerate(); ch = w.getnchannels(); x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, ch) / 32767.
    x = x[int(opt.get('--t0', 0) * sr): int(opt['--t1'] * sr) if '--t1' in opt else None]; m = x.mean(1)
    rms = np.sqrt((m ** 2).mean()) + 1e-12; F, P = signal.welch(m, sr, nperseg=min(8192, len(m))); P = P + 1e-30
    hp = signal.sosfilt(signal.butter(4, 1500, 'hp', fs=sr, output='sos'), m); k = (hp ** 4).mean() / max((hp ** 2).mean() ** 2, 1e-30)
    b = (F > 100) & (F < 12000); lr = 20 * np.log10((np.sqrt((x[:, 0] ** 2).mean()) + 1e-9) / (np.sqrt((x[:, -1] ** 2).mean()) + 1e-9))
    name = f.split('/')[-1][:-4]
    print(f"{name[:28]:28s} {20*np.log10(rms)+86:7.1f} {np.abs(x).max():6.3f} {20*np.log10(np.abs(m).max()/rms+1e-9):6.1f} {(F*P).sum()/P.sum():8.0f} {P[F>2500].sum()/P.sum()*100:5.1f}% {P[F<200].sum()/P.sum()*100:5.1f}% {k:6.1f} {np.exp(np.log(P[b]).mean())/P[b].mean():5.2f} {lr:6.1f}")
    t = np.arange(len(m)) / sr + opt.get('--t0', 0); ax[0, j].plot(t, m, lw=0.4, color='#246'); ax[0, j].set_title(name, fontsize=9); ax[0, j].margins(x=0)
    n = 512 if len(m) < 2 * sr else 2048; top = 20 * np.log10(np.abs(m).max() + 1e-9)
    f2, t2, Z = signal.spectrogram(m, sr, nperseg=min(n, len(m)), noverlap=min(n, len(m)) * 3 // 4, mode='magnitude'); Z = 20 * np.log10(Z + 1e-9); r = opt.get('--ref', Z.max())
    ax[1, j].pcolormesh(t2 + opt.get('--t0', 0), np.maximum(f2, 20), Z, vmin=r - 70, vmax=r, cmap='magma', shading='auto'); ax[1, j].set_yscale('log'); ax[1, j].set_ylim(40, 20000)
plt.tight_layout(); plt.savefig(out, dpi=75)
