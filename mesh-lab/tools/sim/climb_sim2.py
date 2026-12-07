import random
def sim(H_true, H_cfg=1250, target=120, noise=0.03, bias=0.0, bnoise=15, bstep=20, seed=1, Kp=0.35, Ki=0.8, vt=40, k1=0.15, k2=0.1, dbg=False):
    random.seed(seed)
    thr_i=H_cfg-30; h=0;v=0; eh=0; ev=0; t=0; dt=0.02; a_lag=0; maxv=0; thr=thr_i
    n=0
    while t<6:
        a_cmd=(thr-H_true)*5.7
        a_lag+= (a_cmd-a_lag)*dt/0.1
        a=a_lag
        if h<=0 and a<0: a=0;v=0
        v+=a*dt; h=max(0,h+v*dt)
        if n%2==0:
            meas=(a if h>0 else 0)+random.gauss(0,noise*981)+bias*981
            ev+=meas*0.04; eh+=ev*0.04
        if n%10==0:  # baro 5 Hz, bias step under thrust grows with height in ground effect
            b=h+random.gauss(0,bnoise)+(bstep if h>0 else 0)
            e=b-eh; eh+=k1*e; ev+=k2*e
        if eh<0: eh=0; ev=max(ev,0)
        err=vt-ev
        thr_i+=Ki*err*dt
        thr_i=min(max(thr_i,H_cfg-40),H_cfg+70)
        thr=min(max(thr_i+Kp*err,H_cfg-40),H_cfg+90)
        maxv=max(maxv,v)
        if dbg and n%10==0: print(round(t,1),round(h),round(v),round(eh),round(ev),round(thr))
        if eh+max(ev,0)*0.4>=target: return ('HOVER',round(t,2), 'real h',round(h),'v',round(v),'est',round(eh),round(ev),'maxv',round(maxv))
        if ev>150: return ('FAST',round(t,2),round(h))
        t+=dt; n+=1
    return ('TIMEOUT', round(h), round(eh))
for H in (1230,1250,1280,1310):
    for b in (0,0.015,-0.015):
        print(H,b,[sim(H,bias=b,seed=s)[:6] for s in (1,2)])
