# Per stem and segment: level and kurtosis of the >1.5 kHz part (crackle: ~3 = smooth noise/tones, >10 = audible clicks).
# python3 -I tools/audio/hp.py <record dir> slow,fast,turn
import sys, numpy as np, wave, csv
d=sys.argv[1]; segs={r['segment']:r for r in csv.DictReader(open(d+'/segments.csv'))}
for st in ['motors','gearboxes','tyres','slip','impacts']:
    w=wave.open(f'{d}/stem_{st}.wav'); sr=w.getframerate(); x=np.frombuffer(w.readframes(w.getnframes()),np.int16).astype(float)/32768
    out=[]
    for sg in sys.argv[2].split(','):
        r=segs[sg]; y=x[int((float(r['t0'])+0.2)*sr):int(float(r['t1'])*sr)]
        Y=np.fft.rfft(y); f=np.fft.rfftfreq(len(y),1/sr); hp=np.fft.irfft(Y*(f>1500),len(y))
        rms=np.sqrt(np.mean(y**2))+1e-12; k=np.mean(hp**4)/(np.mean(hp**2)**2+1e-30)
        out.append(f"{sg}: {20*np.log10(rms):6.1f} dB hpkurt {k:6.1f}")
    print(f"{st:10s}", " | ".join(out))
