"""Stage 2 (S18.3) analysis: fit measured TEC temperature and signed PWM, plus one-lump simulation."""
import csv, sys, math, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os
HERE=os.path.dirname(os.path.abspath(__file__))
OUT=os.path.join(HERE,"results")+os.sep
os.makedirs(OUT,exist_ok=True)
def load(f):
    rows=[r for r in csv.reader(open(f)) if r and r[0]=="DATA" and r[1]!="elapsed_ms"]
    # longest contiguous RUNNING raw_sine segment at a single omega (a log can hold several runs)
    segs=[];cur=[]
    for r in rows:
        ok=r[2]=="RUNNING" and r[3]=="raw_sine"
        if ok and cur and (r[22]!=cur[-1][22] or float(r[1])-float(cur[-1][1])>20000): segs.append(cur);cur=[]
        if ok: cur.append(r)
        elif cur: segs.append(cur);cur=[]
    if cur: segs.append(cur)
    want=sys.argv[2] if len(sys.argv)>2 else None   # optional omega, e.g. 0.031400
    pool=[g for g in segs if want is None or abs(float(g[0][22])-float(want))<1e-6]
    run=max(pool,key=len)
    t=np.array([float(r[1]) for r in run])/1000; t-=t[0]
    return t,np.array([float(r[11]) for r in run]),np.array([float(r[19]) for r in run]),np.array([float(r[12]) for r in run]),float(run[0][22]),rows
def fit(t,y,w):
    A=np.column_stack([np.ones_like(t),np.cos(w*t),np.sin(w*t)])
    c,*_=np.linalg.lstsq(A,y,rcond=None); m,a,b=c
    amp=math.hypot(a,b); ph=math.atan2(a,b)  # y=m+amp*sin(wt+ph)
    res=y-A@c
    return m,amp,ph,res
# ---- experiment
f=sys.argv[1] if len(sys.argv)>1 else os.path.join(HERE,"data","stage2_T100_raw_20261118_111507.csv")
t,T,u,r1,w,rows=load(f)
period=2*math.pi/w
pre=[float(r[11]) for r in rows if r[2]=="PAUSED" and r[3]=="raw_sine"][:20]
room=float(np.median(pre))
settled=t>=period   # drop first cycle (startup transient)
n=int((t[-1]-period)//period)             # whole settled cycles
sel=(t>=period)&(t<period*(1+n))
mT,aT,pT,rT=fit(t[sel],T[sel],w); mU,aU,pU,rU=fit(t[sel],u[sel],w)
lag=math.degrees(pU-pT)%360
print(f"period {period:.1f}s  room(proxy) {room:.2f}  settled cycles {n}  samples {sel.sum()}")
print(f"mean T {mT:.2f}  mean-room {mT-room:.2f}  amp {aT:.2f}  PWM amp {aU:.1f}  lag {lag:.1f} deg  resid peak {np.max(np.abs(rT)):.2f} rms {np.sqrt(np.mean(rT**2)):.2f}")
res_exp=dict(period=round(period),mean_minus_room=mT-room,amp=aT,lag=lag,resid_peak=float(np.max(np.abs(rT))),resid_rms=float(np.sqrt(np.mean(rT**2))))
fig,ax=plt.subplots(2,1,sharex=True,figsize=(9,6))
ax[0].plot(t,T,"o-",ms=3,label="TEC temp"); ax[0].plot(t[sel],mT+aT*np.sin(w*t[sel]+pT)+0,"r--",label="fundamental fit (settled)")
ax[0].axhline(room,color="gray",ls=":",label=f"room proxy {room:.1f} °C"); ax[0].set_ylabel("°C"); ax[0].legend(); ax[0].grid(alpha=.3)
ax[1].plot(t,u,"o-",ms=3,color="k"); ax[1].set_ylabel("signed PWM"); ax[1].set_xlabel("time (s)"); ax[1].grid(alpha=.3)
ax[0].set_title(f"Stage 2: measured T = {round(period,-1):.0f} s, Ub = {u.max():.0f}"); fig.tight_layout(); fig.savefig(OUT+f"stage2_T{round(period,-1):.0f}_measured.png",dpi=140)
# ---- simulation (one-lump, tau=80, T_amb=T0=22, Ub=80)
def sim(period,chi_h,r,tau=80.0,ub=80.0,amb=22.0,dt=0.01):
    w=2*math.pi/period; N=int(12*period/dt); th=0.0; tt=np.arange(N)*dt; y=np.empty(N)
    for i in range(N):
        uu=ub*math.sin(w*tt[i]); chi=chi_h if uu>=0 else chi_h/r
        th+=dt*(-th+chi*uu)/tau; y[i]=amb+th
    s=tt>=6*period; ts,ys=tt[s],y[s]
    m,a,p,res=fit(ts,ys,w)
    lag=math.degrees(0-p)%360   # PWM = sin(wt) has phase 0
    return m-amb,a,lag,float(np.max(np.abs(res))),float(np.sqrt(np.mean(res**2)))
rows_out=[]
for r in (2.0,5.3):
    for P in (100,200,300):
        for chi in (0.23,0.46):
            m,a,l,rp,rr=sim(P,chi,r); rows_out.append((r,P,chi,m,a,l,rp,rr))
with open(OUT+"stage2_sim_table.csv","w",newline="") as fo:
    wr=csv.writer(fo); wr.writerow(["ratio_r","period_s","chi_h","mean_minus_room_C","fund_amp_C","phase_lag_deg","resid_peak_C","resid_rms_C"])
    for x in rows_out: wr.writerow([x[0],x[1],x[2]]+[round(v,3) for v in x[3:]])
for x in rows_out: print(x[0],x[1],x[2],*[round(v,2) for v in x[3:]])
with open(OUT+f"stage2_measured_T{round(period,-1):.0f}.csv","w",newline="") as fo:
    wr=csv.writer(fo); wr.writerow(["period_s","room_proxy_C","mean_minus_room_C","fund_amp_C","phase_lag_deg","resid_peak_C","resid_rms_C"])
    wr.writerow([int(round(period,-1)),round(room,2),round(res_exp["mean_minus_room"],2),round(res_exp["amp"],2),round(res_exp["lag"],1),round(res_exp["resid_peak"],2),round(res_exp["resid_rms"],2)])
