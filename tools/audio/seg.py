# Per segment (from segments.csv) and per stem: level, share above 2.5 kHz (fizz), centroid, kurtosis (clicks).
# python3 -I tools/audio/seg.py <record dir> slow,stop,turn
import sys, numpy as np, wave, csv
d=sys.argv[1]; segs=list(csv.DictReader(open(d+'/segments.csv')))
def load(p):
    w=wave.open(p); sr=w.getframerate(); ch=w.getnchannels()
    return np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float).reshape(-1,ch).mean(1)/32768, sr
stems=['motors','gearboxes','tyres','slip','impacts','arm']
data={s:load(f'{d}/stem_{s}.wav') for s in stems}
want=sys.argv[2].split(',')
for sg in segs:
    if sg['segment'] not in want: continue
    t0,t1=float(sg['t0'])+0.2,float(sg['t1'])
    print('==',sg['segment'])
    for s in stems:
        x,sr=data[s]; x=x[int(t0*sr):int(t1*sr)]
        r=np.sqrt(np.mean(x**2))+1e-12
        if r<1e-5: continue
        X=np.abs(np.fft.rfft(x))**2; f=np.fft.rfftfreq(len(x),1/sr); tot=X.sum()
        hf=X[f>2500].sum()/tot
        k=np.mean(x**4)/np.mean(x**2)**2
        print(f"  {s:10s} {20*np.log10(r):6.1f} dBFS  >2.5k {hf:4.2f}  cent {(X*f).sum()/tot:6.0f}  kurt {k:6.1f}")
