import random
def sim(H_true, H_cfg=1250, target=120, noise=0.03, bias=0.0, seed=1):
    random.seed(seed)
    thr=H_cfg-30; h=0;v=0; eh=0; ev=0; t=0; dt=0.02; a_lag=0; out=None; maxv=0
    while t<6:
        # truth: accel ∝ thrust excess, 5.7 cm/s^2 per raw unit, ground blocks
        a_cmd=(thr-H_true)*5.7
        a_lag+= (a_cmd-a_lag)*dt/0.1
        a=a_lag
        if h<=0 and a<0: a=0;v=0
        v+=a*dt; h=max(0,h+v*dt)
        if round(t/dt)%2==0:  # acc sample every 40 ms
            meas=(a if h>0 or a>0 else 0)+random.gauss(0,noise*981)+bias*981
            ev+=meas*0.04; eh+=ev*0.04
            if eh<=0: eh=0; ev=max(ev,0)
        if ev<20: thr+=40*dt
        elif ev>60: thr-=40*dt
        thr=min(max(thr,H_cfg-40),H_cfg+70)
        maxv=max(maxv,v)
        if eh+max(ev,0)*0.4>=target: out=('HOVER',round(t,2)); break
        if ev>150: out=('FAST',round(t,2)); break
        t+=dt
    return out, round(h), round(v), round(eh), round(ev), round(thr), round(maxv)
for H in (1250,1270,1290,1310):
    for b in (0,0.01,-0.01):
        print(H,b,sim(H,bias=b))
