"""S19: one-lump simulation of P-only and PI tracking of T_set = 40 + 16 sin(2 pi t/P) with the measured parameters."""
import math, csv, os, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
chi_h,chi_c,tau,Tamb=0.615,0.115,80.0,20.1; r=chi_h/chi_c; UMAX=255.0
Ta,Tb=40.0,16.0
def simulate(P,Kp,Ki,ncyc=6,dt=0.05):
    w=2*math.pi/P; N=int(ncyc*P/dt); T=Tamb; I=0.0; t=np.arange(N)*dt; Ts=np.empty(N); sp=np.empty(N); U=np.empty(N)
    for i in range(N):
        s=Ta+Tb*math.sin(w*t[i]); e=s-T
        prop=Kp*e; raw=prop+Ki*I
        u=raw if raw>=0 else r*raw
        sat=abs(u)>UMAX
        if Ki>0 and not (sat and ((u>0 and e>0) or (u<0 and e<0))): I+=e*dt
        u=max(-UMAX,min(UMAX,u))
        chi=chi_h if u>=0 else chi_c
        T+=dt*(-(T-Tamb)+chi*u)/tau
        Ts[i]=T; sp[i]=s; U[i]=u
    return t,Ts,sp,U,w
def fit(y,t,w):
    A=np.column_stack([np.ones_like(t),np.cos(w*t),np.sin(w*t)]); c,*_=np.linalg.lstsq(A,y,rcond=None); return c[0],math.hypot(c[1],c[2]),math.atan2(c[1],c[2])
rows=[]
for P,Kp,Ki,label in [(100,10,0.0,"P-only"),(100,10,0.04,"PI Ki=0.04"),(100,10,0.12,"PI Ki=0.12"),(100,10,0.30,"PI Ki=0.30"),(200,10,0.0,"P-only"),(200,10,0.12,"PI Ki=0.12"),(300,10,0.0,"P-only"),(300,10,0.12,"PI Ki=0.12")]:
    t,T,sp,U,w=simulate(P,Kp,Ki)
    s=(t>=1*P)&(t<5*P)
    mT,aT,pT=fit(T[s],t[s],w); mS,aS,pS=fit(sp[s],t[s],w)
    lag=math.degrees(pS-pT)%360; lag=lag-360 if lag>180 else lag
    rms=float(np.sqrt(np.mean((T[s]-sp[s])**2))); sat=float(np.mean(abs(U[s])>=250))*100
    rows.append([label,P,Kp,Ki,round(mT,2),round(aT,2),round(aT/Tb,2),round(lag,1),round(rms,2),round(sat,1),round(float(T.max()),1)])
with open(os.path.join(HERE,"results","stage3_simulation.csv"),"w",newline="") as f:
    w_=csv.writer(f); w_.writerow(["controller","period_s","Kp","Ki","mean_TEC_C","amplitude_C","amplitude_ratio","phase_lag_deg","rms_error_C","pwm_saturation_pct","T_max_C"]); w_.writerows(rows)
for x in rows: print(*x)
