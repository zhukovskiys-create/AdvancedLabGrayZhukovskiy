import csv,math,numpy as np,os,sys
sys.argv=["x"]; exec(open("/tmp/prelim_kh.py").read().split("out=[]\nfor P,f,cycles")[0])   # reuse load/win/analyse + constants
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
BG="#212121"; FG="#f2f2f2"; GR="#7f7f7f"; COL=["#6fa8dc","#93c47d","#f6b26b","#ea9999","#b4a7d6"]
plt.rcParams.update({"figure.facecolor":BG,"axes.facecolor":BG,"axes.edgecolor":GR,"axes.labelcolor":FG,"xtick.color":FG,"ytick.color":FG,"text.color":FG,"font.size":11,"axes.grid":True,"grid.color":"#3a3a3a"})
def run(P,f,cycles,sens,name):
    t,Y=load(f,"pi",P); w=2*math.pi/P
    A=np.zeros((len(cycles),len(sens)));PH=np.zeros_like(A)
    for i,k in enumerate(cycles):
        m=(t>=(k-1)*P)&(t<k*P)
        for j,s in enumerate(sens): A[i,j],PH[i,j]=win(t[m],Y[m,s],w)
        PH[i]=np.unwrap(PH[i]); PH[i]-=PH[i,0]
    a=A.mean(0); ph=PH.mean(0); x=X[sens]*100
    q=-np.polyfit(x/100,np.log(a),1)[0]; qp=-np.polyfit(x/100,ph,1)[0]
    fig,ax=plt.subplots(1,3,figsize=(13,3.9))
    m=(t>=(cycles[0]-1)*P)&(t<cycles[-1]*P)
    for j,s in enumerate(sens): ax[0].plot(t[m]-t[m][0],Y[m,s],color=COL[j],label=f"T{s+1}")
    ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("temperature (°C)"); ax[0].legend(ncol=5,fontsize=8,loc="upper center",bbox_to_anchor=(.5,1.17),frameon=False)
    ax[1].semilogy(x,a,"o",color=COL[0],ms=7); xx=np.linspace(0,x.max(),50); ax[1].semilogy(xx,np.exp(np.polyval(np.polyfit(x/100,np.log(a),1),xx/100)),"-",color=COL[2])
    from matplotlib.ticker import FixedLocator,FixedFormatter,NullLocator
    ax[1].yaxis.set_major_locator(FixedLocator([0.5,1,2,4,8])); ax[1].yaxis.set_major_formatter(FixedFormatter(["0.5","1","2","4","8"])); ax[1].yaxis.set_minor_locator(NullLocator())
    ax[1].set_xlabel("distance from T1 (cm)"); ax[1].set_ylabel("amplitude (°C)"); ax[1].set_title(f"slope = −q = −{q:.1f} m⁻¹",fontsize=11)
    ax[2].plot(x,ph,"o",color=COL[1],ms=7); ax[2].plot(xx,np.polyval(np.polyfit(x/100,ph,1),xx/100),"-",color=COL[2])
    ax[2].set_xlabel("distance from T1 (cm)"); ax[2].set_ylabel("phase lag (rad)"); ax[2].set_title(f"slope = −q′ = −{qp:.1f} rad/m",fontsize=11)
    ax[2].invert_yaxis() if False else None
    fig.tight_layout(); fig.savefig(f"results/slides/{name}.png",dpi=170,facecolor=BG); plt.close(fig)
    print(name,"q",round(q,2),"q'",round(qp,2),"amps",np.round(a,2),"phase",np.round(ph,2))
run(300,"data/arduino_telemetry_20261201_192007.csv",[3,4,5],[0,1,2,3,4],"fig_q_300s")
run(200,"data/arduino_telemetry_20261201_192007.csv",[3,4],[0,1,2,3,4],"fig_q_200s")
