# Spectrograms of stems with the segments marked. Needs matplotlib.
# python3 -I tools/audio/spec.py <record dir> out.png mix,stem_tyres,stem_slip
import sys,wave,csv,numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
d,out=sys.argv[1],sys.argv[2]; stems=sys.argv[3].split(',')
segs=list(csv.DictReader(open(d+'/segments.csv')))
fig,ax=plt.subplots(len(stems),1,figsize=(14,2.6*len(stems)),sharex=True)
ax=np.atleast_1d(ax)
for a,st in zip(ax,stems):
    w=wave.open(f'{d}/{st}.wav'); sr=w.getframerate(); ch=w.getnchannels(); x=np.frombuffer(w.readframes(w.getnframes()),dtype=np.int16)/32767
    if ch>1: x=x.reshape(-1,ch).mean(1)
    a.specgram(x+1e-9,NFFT=4096,Fs=sr,noverlap=3072,cmap='magma',vmin=-150,vmax=-40)
    a.set_yscale('symlog',linthresh=200); a.set_ylim(20,12000); a.set_ylabel(st)
    for s in segs: a.axvline(float(s['t0']),color='c',lw=0.5); a.text(float(s['t0'])+0.1,8000,s['segment'],color='c',fontsize=7)
plt.tight_layout(); plt.savefig(out,dpi=70)
