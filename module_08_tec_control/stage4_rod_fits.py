"""Stage 4: per-cycle sinusoid fits of T1..T5 (rod sensors) for settling and amplitude/phase vs position.
usage: python stage4_rod_fits.py LOG.csv MODE PERIOD_S"""
import sys,csv,math,numpy as np
f,mode,P=sys.argv[1],sys.argv[2],float(sys.argv[3]); w=2*math.pi/P
rows=[r for r in csv.reader(open(f)) if r and r[0]=="DATA" and r[1]!="elapsed_ms"]
segs=[];cur=[]
for r in rows:
    ok=r[2]=="RUNNING" and r[3]==mode and abs(float(r[8])-P)<1e-6
    if ok and cur and float(r[1])-float(cur[-1][1])>20000: segs.append(cur);cur=[]
    if ok: cur.append(r)
    elif cur: segs.append(cur);cur=[]
if cur: segs.append(cur)
run=max(segs,key=len)
t=(np.array([float(r[1]) for r in run])-float(run[0][1]))/1000
Y={f"T{k}":np.array([float(r[11+k]) for r in run]) for k in range(0,6)}  # T0=tec, T1..T5=rod1..rod5 (cols 12..16)
Y["T0"]=np.array([float(r[11]) for r in run])
ncyc=int(t[-1]//P)
print(f"{mode} P={P:.0f}s  run {t[-1]:.0f}s = {t[-1]/P:.2f} cycles; fit per complete cycle (mean, amp, phase[deg, response lags drive by +])")
def fit(y,tt):
    A=np.column_stack([np.ones_like(tt),np.cos(w*tt),np.sin(w*tt)]); c,*_=np.linalg.lstsq(A,y,rcond=None); return c[0],math.hypot(c[1],c[2]),math.atan2(c[1],c[2])
tab={}
for k in range(1,ncyc+1):
    m=(t>=(k-1)*P)&(t<k*P)
    for ch in Y: tab.setdefault(ch,[]).append(fit(Y[ch][m],t[m]))
for ch in Y:
    print(ch," ".join(f"[{i+1}] {m:.2f}/{a:.2f}/{math.degrees(p):.0f}" for i,(m,a,p) in enumerate(tab[ch])))
# change between successive cycles for T1
print("T1 change cycle-to-cycle (mean, amp, phase deg):",[(round(tab['T1'][i+1][0]-tab['T1'][i][0],2),round(tab['T1'][i+1][1]-tab['T1'][i][1],2),round(math.degrees(tab['T1'][i+1][2]-tab['T1'][i][2]),1)) for i in range(len(tab['T1'])-1)])
