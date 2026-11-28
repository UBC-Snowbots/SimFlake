# Whole-file numbers for --audio-record WAVs: level, peak, crest, centroid, energy per band, high-passed (>2 kHz) kurtosis = crackle.
# python3 -I tools/audio/stats.py <dir>/mix.wav [<dir>/stem_*.wav ...]
import sys, numpy as np, wave
def load(p):
    w=wave.open(p); n=w.getnframes(); ch=w.getnchannels(); sw=w.getsampwidth(); sr=w.getframerate()
    d=np.frombuffer(w.readframes(n), dtype={2:np.int16,4:np.int32}[sw]).astype(np.float64)/(2**(8*sw-1))
    return d.reshape(-1,ch).mean(1), sr
for p in sys.argv[1:]:
    x,sr=load(p)
    rms=np.sqrt(np.mean(x**2))+1e-12; pk=np.abs(x).max()
    near=np.mean(np.abs(x)>0.9)
    # spectral split
    X=np.abs(np.fft.rfft(x*np.hanning(len(x))))**2; f=np.fft.rfftfreq(len(x),1/sr)
    tot=X.sum()
    bands=[(0,200),(200,1000),(1000,4000),(4000,24000)]
    fr=[X[(f>=a)&(f<b)].sum()/tot for a,b in bands]
    cent=(X*f).sum()/tot
    # impulsiveness: kurtosis of 2k-highpassed
    hp=np.fft.irfft(np.fft.rfft(x)*(np.fft.rfftfreq(len(x),1/sr)>2000),len(x))
    k=np.mean(hp**4)/(np.mean(hp**2)**2+1e-30)
    print(f"{p.split('scratchpad/')[-1]:32s} rms {20*np.log10(rms):6.1f} dBFS pk {20*np.log10(pk+1e-12):6.1f} crest {20*np.log10(pk/rms):5.1f} >0.9 {near:.4f} cent {cent:6.0f}Hz  <200 {fr[0]:.2f} 200-1k {fr[1]:.2f} 1-4k {fr[2]:.2f} >4k {fr[3]:.2f}  kurt(hp) {k:6.1f}")
