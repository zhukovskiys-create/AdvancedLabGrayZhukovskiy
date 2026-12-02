"""Stage 4/5/6 production analysis: settling test + sensor fits for one or more periods of a multi-step PI/P log.

usage: python production_analysis.py LOG.csv MODE PERIOD [PERIOD ...]
  e.g. python production_analysis.py data/run.csv pi 100 200 300 400
Method: for each period, fit every complete cycle window (mean + linear drift + sine) for T1..T5, find the first
window k0 after which every retained sensor changes less than the tolerances between successive windows, then fit
all windows >= k0 together (need >= 5).  Writes results/production_<period>s.png and results/production_summary.csv.
Positions: x from T1 (rod-base boundary) in cm.
"""
import sys,csv,math,os,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); RES=os.path.join(HERE,"results"); os.makedirs(RES,exist_ok=True)
X_FROM_PLATE={"T1":2.27,"T2":6.1,"T3":9.9,"T4":15.0,"T5":21.3}; X={k:v-2.27 for k,v in X_FROM_PLATE.items()}
TOL_AMP_ABS,TOL_AMP_REL,TOL_PHASE_DEG,TOL_MEAN_DRIFT=0.05,0.03,2.0,0.15   # change between successive complete cycles
MIN_AMP_RETAIN=0.40     # deg C: a sensor is 'retained' if its fitted amplitude is at least this
LAST="--last" in sys.argv; sys.argv=[a for a in sys.argv if a!="--last"]
f,mode=sys.argv[1],sys.argv[2]; periods=[float(p) for p in sys.argv[3:]]
rows=[r for r in csv.reader(open(f)) if r and r[0]=="DATA" and r[1]!="elapsed_ms"]
def segments(P):
    out=[];cur=[]
    for r in rows:
        ok=(r[2]=="RUNNING" or (r[2]=="COMPLETE" and cur and float(r[1])-float(cur[0][1])<=float(r[5])+300)) and r[3]==mode and abs(float(r[8])-P)<1e-6
        if ok and cur and float(r[1])-float(cur[-1][1])>20000: out.append(cur);cur=[]
        if ok: cur.append(r)
        elif cur: out.append(cur);cur=[]
    if cur: out.append(cur)
    return out
def fit_win(t,y,w):
    t0=t.mean(); A=np.column_stack([np.ones_like(t),t-t0,np.cos(w*t),np.sin(w*t)]); c,*_=np.linalg.lstsq(A,y,rcond=None)
    return c[0],c[1],math.hypot(c[2],c[3]),math.atan2(c[2],c[3]),y-A@c
summary=[]
for P in periods:
    S=segments(P)
    if not S: print(f"{P:.0f}s: no RUNNING {mode} rows"); continue
    run=S[-1] if LAST else max(S,key=len); w=2*math.pi/P
    t=(np.array([float(r[1]) for r in run])-float(run[0][1]))/1000
    ch={f"T{k}":np.array([float(r[11+k]) for r in run]) for k in range(1,6)}; ch["T0"]=np.array([float(r[11]) for r in run])
    nwin=int((t[-1]+6.0)//P)   # rows are ~5 s apart: the last window counts as complete if it reaches the step end
    W=[(t>=i*P)&(t<(i+1)*P) for i in range(nwin)]
    tab={c:[fit_win(t[m],y[m],w)[:4] for m in W] for c,y in ch.items()}
    def stable(i):  # window i vs i-1, for T0..T5 that are retained
        for c in ("T0","T1","T2","T3","T4","T5"):
            m1,d1,a1,p1=tab[c][i-1]; m2,d2,a2,p2=tab[c][i]
            if c!="T0" and a2<MIN_AMP_RETAIN: continue
            dp=abs(math.degrees((p2-p1+math.pi)%(2*math.pi)-math.pi))
            if abs(a2-a1)>max(TOL_AMP_ABS,TOL_AMP_REL*a2) or dp>TOL_PHASE_DEG: return False
            if c=="T1" and abs(m2-m1)>TOL_MEAN_DRIFT: return False   # T1 mean change between successive cycles (deg C per cycle)
        return True
    k0=None
    for i in range(1,nwin):
        if all(stable(j) for j in range(i,nwin)): k0=i; break
    n_settled=nwin-k0 if k0 is not None else 0
    print(f"\n=== {P:.0f} s: {t[-1]:.0f} s run = {t[-1]/P:.2f} cycles, {nwin} complete windows")
    print("settled from window",None if k0 is None else k0+1,f"-> {n_settled} settled cycles", "OK (>=5)" if n_settled>=5 else "NOT ENOUGH (need >=5)")
    if k0 is None: k0=max(0,nwin-5)   # still report a fit on the last 5 windows for planning
    m=np.zeros_like(t,bool)
    for i in range(k0,nwin): m|=W[i]
    res={}
    for c in ("T1","T2","T3","T4","T5"):
        mm,dd,a,p,r=fit_win(t[m],ch[c][m],w); res[c]=(mm,a,p,float(np.sqrt(np.mean(r**2))))
    ret=[c for c in res if res[c][1]>=MIN_AMP_RETAIN]
    print("retained sensors (amp>=%.2f C):"%MIN_AMP_RETAIN,ret)
    xs=np.array([X[c] for c in ret]); amps=np.array([res[c][1] for c in ret]); ph=np.unwrap(np.array([res[c][2] for c in ret]))
    ph=ph-ph[0]
    for c in ret: print(f"  {c} x={X[c]:5.1f} cm  mean {res[c][0]:.2f}  amp {res[c][1]:.3f}  resid rms {res[c][3]:.3f}")
    if len(ret)>=2:
        kr=-np.polyfit(xs,np.log(amps),1)[0]; ki=-np.polyfit(xs,ph,1)[0]   # phase decreases with x -> positive lag gradient
        print(f"  decay rate {kr:.3f} /cm, phase gradient {abs(ki):.3f} rad/cm, farthest retained phase lag {abs(ph[-1]):.2f} rad, farthest/T1 amplitude {amps[-1]/amps[0]:.2f} (target ~1/e = 0.37)")
        summary.append([int(P),n_settled,",".join(ret),round(kr,4),round(abs(ki),4),round(abs(ph[-1]),3),round(amps[-1]/amps[0],3)])
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig,ax=plt.subplots(1,3,figsize=(15,4.2))
    for c in ret: ax[0].plot(t,ch[c],label=c)
    ax[0].axvline(k0*P,color="gray",ls="--"); ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("°C"); ax[0].legend(); ax[0].set_title(f"{P:.0f} s: data (dashed = start of settled interval)")
    ax[1].semilogy(xs,amps,"o-"); ax[1].set_xlabel("x from T1 (cm)"); ax[1].set_ylabel("amplitude (°C)"); ax[1].set_title("amplitude vs position")
    ax[2].plot(xs,ph,"o-"); ax[2].set_xlabel("x from T1 (cm)"); ax[2].set_ylabel("unwrapped phase (rad)"); ax[2].set_title("phase vs position")
    fig.tight_layout(); fig.savefig(os.path.join(RES,f"production_{P:.0f}s.png"),dpi=130); plt.close(fig)
if summary:
    with open(os.path.join(RES,"production_summary.csv"),"w",newline="") as o:
        w_=csv.writer(o); w_.writerow(["period_s","settled_cycles","retained_sensors","decay_rate_per_cm","phase_gradient_rad_per_cm","farthest_phase_lag_rad","farthest_over_T1_amplitude"]); w_.writerows(summary)
