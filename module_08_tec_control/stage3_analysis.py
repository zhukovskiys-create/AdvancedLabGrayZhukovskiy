"""Stage 3 (S18.6-S18.8) analysis of one settled interval of a telemetry CSV.

usage: python stage3_analysis.py LOG.csv MODE [skip_cycles] [n_cycles] [--period SECONDS] [--plot]
  (a multi-step schedule is split by period; --period picks the step, default = longest)
  MODE = raw_offset_sine (feedforward, S18.6) | p | pi
Reports mean TEC temp, amplitude (fitted / requested), phase lag of TEC vs setpoint,
RMS tracking error, PWM saturation, peak rod-base T1.  Requested setpoint = 40 + 16 sin(wt).
"""
import sys, csv, math, os, numpy as np
Ta, Tb = 40.0, 16.0
argv=sys.argv[1:]
want_period=None
if "--period" in argv:
    i=argv.index("--period"); want_period=float(argv[i+1]); del argv[i:i+2]
args=[a for a in argv if not a.startswith("--")]
f, mode = args[0], args[1]
skip=int(args[2]) if len(args)>2 else 1
ncyc=int(args[3]) if len(args)>3 else None
rows=[r for r in csv.reader(open(f)) if r and r[0]=="DATA" and r[1]!="elapsed_ms"]
segs=[];cur=[]
for r in rows:
    ok=r[2]=="RUNNING" and r[3]==mode
    if ok and cur and (float(r[1])-float(cur[-1][1])>20000 or r[8]!=cur[-1][8] or r[22]!=cur[-1][22]): segs.append(cur);cur=[]
    if ok: cur.append(r)
    elif cur: segs.append(cur);cur=[]
if cur: segs.append(cur)
pool=[g for g in segs if want_period is None or abs(float(g[0][8])-want_period)<1e-6 or (g[0][3]=='raw_offset_sine' and abs(2*math.pi/float(g[0][22])-want_period)<1)]
run=max(pool,key=len)
t=np.array([float(r[1]) for r in run])/1000; t-=t[0]
T=np.array([float(r[11]) for r in run]); u=np.array([float(r[19]) for r in run]); sp=np.array([float(r[9]) for r in run])
rod1=np.array([float(r[12]) for r in run]); ratio=float(run[0][18])
if mode=="raw_offset_sine":
    w=float(run[0][22]); P=2*math.pi/w
else:
    P=float(run[0][8]); w=2*math.pi/P
n=int((t[-1]//P)-skip) if ncyc is None else ncyc
sel=(t>=skip*P)&(t<(skip+n)*P)
def fit(y,tt):
    A=np.column_stack([np.ones_like(tt),np.cos(w*tt),np.sin(w*tt)]); c,*_=np.linalg.lstsq(A,y,rcond=None)
    return c[0],math.hypot(c[1],c[2]),math.atan2(c[1],c[2]),y-A@c
mT,aT,pT,_=fit(T[sel],t[sel])
if mode=="raw_offset_sine":
    mU,aU,pU,_=fit(u[sel],t[sel]); ref_phase=pU; req_amp=Tb
    print(f"applied PWM: Ua={mU:.1f}  Ub={aU:.1f}")
else:
    mS,aS,pS,_=fit(sp[sel],t[sel]); ref_phase=pS; req_amp=aS
lag=math.degrees(ref_phase-pT)%360
if lag>180: lag-=360
ref=Ta+Tb*np.sin(w*t[sel]+ref_phase)
rms=float(np.sqrt(np.mean((T[sel]-ref)**2)))
sat=float(np.mean(np.abs(u[sel])>=250))
print(f"mode {mode}  period {P:.1f}s  settled cycles {n} (skipped {skip})  samples {sel.sum()}  dt {np.mean(np.diff(t)):.2f}s")
print(f"mean TEC {mT:.2f} C (requested {Ta})   amplitude {aT:.2f} C   ratio {aT/Tb:.2f}   lag {lag:.1f} deg")
print(f"RMS tracking error {rms:.2f} C   PWM saturation {100*sat:.1f}%   TEC max {T.max():.1f}  T1(rod base) max {rod1.max():.1f}  PWM range {u.min():.0f}..{u.max():.0f}")
if "--plot" in sys.argv:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig,ax=plt.subplots(2,1,sharex=True,figsize=(9,6))
    ax[0].plot(t,T,label="TEC"); ax[0].plot(t,rod1,label="T1 rod base",alpha=.6)
    ax[0].plot(t,Ta+Tb*np.sin(w*t+ref_phase),"r--",label="requested"); ax[0].legend(); ax[0].grid(alpha=.3); ax[0].set_ylabel("°C")
    ax[1].plot(t,u,"k"); ax[1].set_ylabel("applied PWM"); ax[1].set_xlabel("time (s)"); ax[1].grid(alpha=.3)
    out=os.path.join(os.path.dirname(os.path.abspath(__file__)),"results",f"stage3_{mode}_{round(P):.0f}s.png"); os.makedirs(os.path.dirname(out),exist_ok=True)
    fig.savefig(out,dpi=140); print("saved",out)
