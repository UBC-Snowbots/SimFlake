# Strongest spectral peaks of a WAV between two times (which tones dominate).
# python3 -I tools/audio/peaks.py <file.wav> <t0> <t1>
import sys, numpy as np, wave
w=wave.open(sys.argv[1]); sr=w.getframerate(); ch=w.getnchannels()
x=np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float).reshape(-1,ch).mean(1)/32768
t0,t1=float(sys.argv[2]),float(sys.argv[3]); x=x[int(t0*sr):int(t1*sr)]
X=np.abs(np.fft.rfft(x*np.hanning(len(x))));f=np.fft.rfftfreq(len(x),1/sr)
idx=[i for i in range(1,len(X)-1) if X[i]>X[i-1] and X[i]>X[i+1] and f[i]>30]
idx=sorted(idx,key=lambda i:-X[i])[:10]
m=X.max()
for i in sorted(idx,key=lambda i:-X[i]): print(f"{f[i]:8.1f} Hz {20*np.log10(X[i]/m):6.1f} dB")
