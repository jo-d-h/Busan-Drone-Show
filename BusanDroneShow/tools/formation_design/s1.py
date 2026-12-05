from lib import *
from matplotlib.path import Path
rng=np.random.default_rng(3)

def hexfill(poly, pitch, phase=(0,0)):
    P=Path(poly); x0,y0=poly.min(0); x1,y1=poly.max(0)
    pts=[]; r=0
    yy=y0+phase[1]
    while yy<=y1:
        xs=np.arange(x0+phase[0]+(pitch/2 if r%2 else 0),x1,pitch)
        pts+= [(x,yy) for x in xs]; yy+=pitch*0.866; r+=1
    pts=np.array(pts); return pts[P.contains_points(pts)] if len(pts) else pts

def normals(P):
    d=np.gradient(P,axis=0); d/=np.linalg.norm(d,axis=1)[:,None]+1e-9
    return np.c_[-d[:,1],d[:,0]]

def wave(S, base, crest, center, R0, turns, Rend, wmax, nb, step, scale=1, flip=1, phase=0, cols=None, foam=True):
    back=catmull([base]+crest+[(center[0],center[1]+R0)],300)
    th=np.radians(90+np.linspace(0,360*turns,260)+phase)
    R=np.linspace(R0,Rend,len(th))
    spiral=np.c_[center[0]+R*np.cos(th),center[1]+R*np.sin(th)]
    spine=np.vstack([back,spiral[1:]])
    seg=np.r_[0,np.cumsum(np.hypot(*np.diff(spine,axis=0).T))]; u=seg/seg[-1]
    N=normals(spine)
    w=wmax*np.clip((1-u),0,1)**1.3+1.5
    out=[]
    S.tag=('WAVE_LINE',1,'NONE',0,0,0)
    for i in range(nb):
        f=i/(nb-1)
        band=spine+N*(w*f)[:,None]
        c=cols[min(i,len(cols)-1)]
        pts=resample(band,step+0.15*i)
        S.add(pts,c,0.95-0.05*i)
    if foam:
        S.tag=('SPRAY',2,'NONE',0,0,0)
        # foam claws on the outer lip
        idx=np.where((u>0.45)&(u<0.75))[0][::10]
        for j in idx:
            p=spine[j]; n=-N[j]; t=np.gradient(spine,axis=0)[j]; t/=np.linalg.norm(t)
            L=7+5*rng.random()
            claw=[p, p+n*L*0.5+t*L*0.25, p+n*L*0.8+t*L*0.75, p+n*L*0.55+t*L*1.05]
            S.add(resample(catmull(claw,60),2.0),(0.92,0.97,1.0),1.0)
        # spray
        for j in np.where((u>0.33)&(u<0.6))[0][::3]:
            p=spine[j]-N[j]*(6+18*rng.random()**1.5)+rng.normal(0,2.5,2)
            S.add(p,(0.85,0.95,1.0),0.4+0.5*rng.random())
    return spine

BLUES=[hexfill and (0.88,0.97,1.0),(0.45,0.90,1.0),(0.25,0.72,1.0),(0.15,0.55,1.0),(0.10,0.40,0.98),(0.12,0.30,0.92),(0.18,0.22,0.85)]

def gull(S, ox, oy, phi, scale=1.0, far_phi=None):
    from math import cos,sin,radians
    W=(0.95,0.97,1.0); G=(0.70,0.80,0.95); TIP=(0.50,0.62,0.90); Y=(1.0,0.75,0.15)
    tail=np.array([-0.96,-0.28])
    def T(p): return np.array([ox,oy])+np.array(p)*scale
    def wing(phi,L,alpha,part):
        S.tag=('GULL',2,part,*T(np.array([2,1.0])),0)
        d=np.array([cos(radians(phi)),sin(radians(phi))])
        perp=tail-(tail@d)*d; perp/=np.linalg.norm(perp)
        sh=np.array([2,1.0])
        le=[(0,0),(0.22,-2.0),(0.42,-4.2),(0.62,-2.0),(0.85,1.5),(1.0,4.0)]
        te=[(1.0,4.0),(0.93,6.0),(0.86,7.6),(0.79,9.0),(0.72,10.2),(0.64,11.2),(0.55,11.8),(0.42,11.5),(0.25,12.5),(0.0,11.0)]
        def M(s,t): return T(sh+d*s*L+perp*t*L/55)
        LE=catmull([M(s,t) for s,t in le],120); TE=catmull([M(s,t) for s,t in te],140)
        outline=np.vstack([LE,TE])
        body=hexfill(outline,2.7)
        # colour: tips bluish
        cols=[]
        for p in body:
            s=((p-T(sh))@d)/(L*scale)
            cols.append(TIP if s>0.72 else (G if s>0.5 else W))
        S.addc(body,[(c[0]*alpha,c[1]*alpha,c[2]*alpha) for c in cols])
        S.add(resample(outline,1.8,closed=True),tuple(v*alpha for v in W))
        # feather lines (primaries)
        for k,s0 in enumerate(np.linspace(0.58,0.95,5)):
            S.add(resample([M(s0,1),M(s0+0.03,10-k*1.2)],2.0),tuple(v*alpha for v in TIP))
        S.add(resample(catmull([M(0.05,6),M(0.3,5.5),M(0.55,4.8)],60),2.0),tuple(v*alpha for v in G))
    if far_phi is not None: wing(far_phi,40,0.65,'GULL_RIGHT_WING')
    S.tag=('GULL',2,'NONE',0,0,0)
    # body
    body=catmull([(-26,-7),(-14,-5),(0,-2),(12,1),(20,4),(25,7.5),(27,10),(24,12),(18,10.5),(8,7.5),(-4,4.5),(-16,1),(-26,-3.5)],200,closed=True)
    body=np.array([T(p) for p in body])
    S.add(hexfill(body,2.5),W); S.add(resample(body,1.8,closed=True),W)
    tailw=np.array([T(p) for p in [(-24,-3),(-34,-4),(-37,-9),(-33,-12),(-24,-8)]])
    S.add(hexfill(tailw,2.2),W); S.add(resample(tailw,1.8,closed=True),W)
    beak=np.array([T(p) for p in [(26,10.5),(34,9.5),(26,8.2)]])
    S.add(resample(beak,1.5,closed=True),Y); S.add(T((22,10.6)),(0.35,0.4,0.55),0.6)
    wing(phi,62,1.0,'GULL_LEFT_WING')

def bigwave(S,frame):
    ext=[0,6,12][frame%3]   # lip reaches further each frame
    rise=[0,3,1][frame%3]
    O=catmull([(95,3),(62,14),(32,42),(12,80+rise),(-8,112+rise),(-32,133+rise),(-60,138+rise),(-88,128+rise),(-106-ext*0.6,108),(-112-ext,88-ext*0.4)],600)
    H=catmull([(-112-ext,88-ext*0.4),(-100-ext*0.5,99),(-82,108+rise*0.5),(-60,112+rise*0.5),(-44,104),(-38,85),(-38,60),(-44,34),(-52,12),(-56,3)],400)
    poly=np.vstack([O,H,[(95,3)]])
    region=Path(poly)
    N=normals(O)   # left of travel = inside the body
    S.tag=('WAVE_LINE',1,'NONE',0,0,0)
    for i,k in enumerate(np.arange(0,70,3.6)):
        band=O+N*k
        keep=region.contains_points(band,radius=-0.5) if k>0 else np.ones(len(band),bool)
        # split into continuous runs
        runs=[];cur=[]
        for p,kp in zip(band,keep):
            if kp: cur.append(p)
            elif cur: runs.append(cur);cur=[]
        if cur: runs.append(cur)
        t=min(1,k/45)
        col=lerpc((0.90,0.97,1.0),(0.30,0.80,1.0),min(1,k/8)) if k<9 else lerpc((0.25,0.70,1.0),(0.16,0.28,0.88),t)
        for r in runs:
            if len(r)<3: continue
            pts=resample(np.array(r),3.0,offset=0)
            S.add(pts,col,0.95)
    # hollow face line
    S.add(resample(H,2.4),(0.35,0.55,1.0),0.9)
    S.tag=('SPRAY',2,'NONE',0,0,0)
    # claws along the lip and at the tip
    idx=np.linspace(int(len(O)*0.55),len(O)-1,10).astype(int)
    for j in idx:
        p=O[j]; n=-N[j]; t=np.gradient(O,axis=0)[j]; t/=np.linalg.norm(t)
        L=8+4*rng.random()
        claw=[p, p+n*L*0.55+t*L*0.2, p+n*L*0.85+t*L*0.7, p+n*L*0.5+t*L*1.0]
        S.add(resample(catmull(claw,60),2.0),(0.93,0.98,1.0),1.0)
    tip=O[-1]
    for a in (200,235,270,305):
        d=np.array([np.cos(np.radians(a)),np.sin(np.radians(a))])
        e=np.array([-d[1],d[0]])
        claw=[tip,tip+d*6,tip+d*10+e*3,tip+d*9+e*6]
        S.add(resample(catmull(claw,40),2.0),(0.93,0.98,1.0),1.0)
    for j in np.linspace(len(O)*0.45,len(O)-1,60).astype(int):
        p=O[j]-N[j]*(5+16*rng.random()**1.5)+rng.normal(0,2,2)
        S.add(p,(0.85,0.95,1.0),0.35+0.5*rng.random())

def scene(frame=0):
    S=Scene()
    ph=frame*25
    # far back small waves
    wave(S,(-90,4),[(-112,14),(-125,30)],(-135,30),9,0.85,3,11,4,2.6,cols=BLUES[2:],foam=False,phase=ph*0.4)
    # main wave
    lift=[0,4,2][frame%3]
    bigwave(S,frame)
    # second wave in front-right
    wave(S,(148,4),[(120,14),(100,32),(85,44)],(72,38),10,0.95,3,13,4,2.8,cols=BLUES[1:],phase=ph*0.6)
    S.tag=('WAVE_LINE',1,'NONE',0,0,0)
    # sea swell lines
    for i,yb in enumerate([3,10]):
        xs=np.linspace(-150,150,300)
        ys=yb+2.2*np.sin(xs/14+frame*1.2+i)+1.2*np.sin(xs/5.3+i*2)
        S.add(resample(np.c_[xs,ys],2.6+i*0.3),BLUES[2+i],0.9-0.15*i)
    phis=[(100,75),(150,128),(232,250)][frame%3]
    gull(S,92,122,phis[0],1.0,phis[1])
    return S

if __name__=='__main__':
    for f in range(3):
        S=scene(f); print(f,S.count())
        render(S,f'out/s1_f{f}.png','1. 파도와 갈매기',f'프레임 {f+1}/3: 파도 말림이 굴러가고 갈매기가 날갯짓')
