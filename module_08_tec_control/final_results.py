"""Final Lab 9 results: q, q', k, h for each period from the chosen settled cycles of the production log.
usage: python final_results.py LOG.csv   (edit RUNS below: period, run index among that period's segments (-1 = last), 1-based windows)"""
import sys,csv,math,os,numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE=os.path.dirname(os.path.abspath(__file__)); RES=os.path.join(HERE,"results")
LOG=sys.argv[1]
X=np.array([0,3.81,7.62,12.7,19.05])/100   # m from T1 (sensor map)
RC=2.43e6; D=0.05; MIN_AMP=0.4
RUNS=[(200,-1,[3,4,5,6,7]),(300,-1,[2,3,4,5])]   # 100 s runs excluded: not settled / T1 baseline jumps (see results notes)
rows=[r for r in csv.reader(open(LOG)) if r and r[0]=="DATA" and len(r)>16 and r[1]!="elapsed_ms" and r[3]=="pi"]
def segment(P,which):
    segs=[];cur=[]
    for r in rows:
        ok=(r[2]=="RUNNING" or (r[2]=="COMPLETE" and cur)) and abs(float(r[8])-P)<1e-6
        if ok and cur and (float(r[1])-float(cur[-1][1])>20000 or r[4]!=cur[-1][4]): segs.append(cur);cur=[]
        if ok and r[2]=="COMPLETE" and cur and float(r[1])-float(cur[0][1])>float(r[5])+300: ok=False
        if ok: cur.append(r)
        elif cur: segs.append(cur);cur=[]
    if cur: segs.append(cur)
    return segs[which]
def fit(t,y,w):
    M=np.c_[np.ones_like(t),t-t.mean(),np.sin(w*t),np.cos(w*t)];c=np.linalg.lstsq(M,y,rcond=None)[0];return math.hypot(c[2],c[3]),math.atan2(c[3],c[2])
out=[];fig,ax=plt.subplots(1,2,figsize=(10,4))
for P,which,wins in RUNS:
    seg=segment(P,which);t=np.array([(float(r[1])-float(seg[0][1]))/1000 for r in seg]);w=2*math.pi/P
    per=[]
    for k in wins:
        m=(t>=(k-1)*P)&(t<k*P+6);tt=t[m]-(k-1)*P;A=[];Ph=[]
        for c in range(12,17):
            a,p=fit(tt,np.array([float(r[c]) for r in seg])[m],w);A.append(a);Ph.append(p)
        A=np.array(A);Ph=np.unwrap(np.array(Ph));keep=A>=MIN_AMP
        if keep.sum()<3: print(P,'s: window',k,'not available yet - skipped'); continue
        q=-np.polyfit(X[keep],np.log(A[keep]),1)[0];qp=-np.polyfit(X[keep],Ph[keep],1)[0]
        k_=w*RC/(2*q*qp);h=k_*D*(q*q-qp*qp)/4;per.append((q,qp,k_,h,int(keep.sum())))
    if len(per)<2: continue
    a=np.array(per);m=a.mean(0);s=a.std(0,ddof=1)
    out.append([P,len(wins),*[round(v,3) for v in (m[0],s[0],m[1],s[1],m[2],s[2],m[3],s[3])],int(a[:,4].min())])
    ax[0].plot([P],[m[2]],"o");ax[1].plot([P],[m[3]],"o")
hdr=["period_s","cycles_used","q","q_sd","qprime","qprime_sd","k","k_sd","h","h_sd","min_sensors"]
os.makedirs(RES,exist_ok=True)
with open(os.path.join(RES,"final_results.csv"),"w",newline="") as o: wr=csv.writer(o);wr.writerow(hdr);wr.writerows(out)
for r in out: print(dict(zip(hdr,r)))
