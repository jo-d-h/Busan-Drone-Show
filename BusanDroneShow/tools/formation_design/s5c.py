from lib import *
from matplotlib.path import Path
S=Scene()
IMG=np.array(Image.open('cine_night.png').convert('RGB')).astype(float)
K=0.355; GY=470
def w(p): return (p[0]*K-150, (GY-p[1])*K)
def W(pts): return np.array([w(p) for p in pts])
def px(q): return ((q[0]+150)/K, GY-q[1]/K)
def photo(q,lift=1.0):
    x,y=px(q); c=IMG[int(np.clip(y,0,551)),int(np.clip(x,0,828))]/255
    m=c.max(); c=c/max(m,1e-3)
    g=c.mean(); c=np.clip(g+(c-g)*2.2,0,1); c=c/max(c.max(),1e-3)*min(1,0.6+m*0.5*lift); return tuple(c)
WHITE=(0.93,0.95,1.0); SILVER=(0.70,0.76,0.92); WARM=(1.0,0.80,0.50)
S.tag=('ROOF',3,'NONE',0,0,0)
# ---- roof outline (traced from the night photo)
LT=(40,358)
top_edge=catmull(W([LT,(300,248),(560,140),(829,22)]),200)
Tb=catmull(W([LT,(250,320),(500,216),(700,112),(800,62)]),300)          # top of LED soffit
Bb=catmull(W([LT,(150,377),(300,386),(380,384),(450,388),(522,396),(600,372),(670,346),(716,333)]),300)
prow=catmull(W([(829,22),(812,160),(780,262),(740,318),(716,333)]),120)
S.add(resample(top_edge,2.0),WHITE); S.add(resample(Tb,2.2),WHITE,0.9); S.add(resample(Bb,2.0),WHITE); S.add(resample(prow,2.0),WHITE)
S.add(resample(W([(800,62),(829,22)]),2.0),WHITE)
# roof top surface: silver panel lines + skylight
for t in (0.5,):
    n=min(len(top_edge),len(Tb)); A=resample(top_edge,1,); B=resample(Tb,1)
    m=min(len(A),len(B)); line=A[:m]*(1-t)+B[:m]*t
    S.add(resample(line,4.0),SILVER,0.5)
sky=W([(256,304),(378,237),(366,262),(262,302)])
S.add(resample(sky,1.7,closed=True),(0.45,0.70,1.0))
for t in np.linspace(0.15,0.85,6): S.add(resample([sky[0]*(1-t)+sky[1]*t, sky[3]*(1-t)+sky[2]*t],1.5),(0.4,0.62,1.0),0.8)
# prow vents
for (a,b) in [((792,140),(822,128)),((790,150),(820,138)),((788,160),(818,148)),((774,212),(796,203)),((772,222),(794,213))]:
    S.add(resample(W([a,b]),1.8),SILVER,0.8)
# ---- LED soffit: region between Tb and Bb, curved panel pattern, colours sampled from photo
PI=catmull(W([(800,62),(770,190),(740,280),(716,333)]),80)
S.add(resample(PI,2.4),SILVER,0.7)
reg=Path(np.vstack([Tb,PI,Bb[::-1]]))
seam=catmull(W([(418,250),(440,292),(468,334),(495,368),(523,396)]),200)
S.add(resample(seam,1.9),(0.95,0.85,1.0),0.95)
# family 1: curves shaped like the seam, slid along the roof (they fan as in the photo)
for d in np.arange(-125,240,19.0):
    if abs(d)<4: continue
    sc=1+0.0025*d
    L=seam.copy(); L[:,0]=seam[0,0]+(seam[:,0]-seam[0,0])*sc+d*K; 
    tdir=(Tb[-1]-Tb[0]); tdir/=np.linalg.norm(tdir)
    L[:,1]=seam[:,1]+(d*K)*tdir[1]/tdir[0]
    # extend downward/upward so it spans the whole soffit
    ext=np.vstack([L[0]-(L[5]-L[0])*8, L, L[-1]+(L[-1]-L[-6])*8])
    ext=catmull(ext,300)
    P=resample(ext,3.2); P=P[reg.contains_points(P,radius=-0.6)]
    S.addc(P,[photo(p) for p in P])
# family 2: lines running along the roof between Tb and Bb
A=resample(Tb,0.5); B=resample(Bb,0.5)
iA=np.linspace(0,len(A)-1,400).astype(int); iB=np.linspace(0,len(B)-1,400).astype(int)
for f in np.linspace(0.14,0.88,6):
    P=resample(A[iA]*(1-f)+B[iB]*f,3.2)[5:]; P=P[reg.contains_points(P,radius=-1.5)]
    S.addc(P,[photo(p) for p in P])
S.tag=('SIDE',2,'NONE',0,0,0)
# ---- double cone (hourglass lattice) under the roof with ring deck at the waist
cx=w((398,0))[0]
def ell(cy,rx,ry,a0=0,a1=360,n=120): return arc(cx,cy,rx,ry,a0,a1,n)
Ytop,Ywaist,Ybot=w((0,382))[1],w((0,410))[1],w((0,466))[1]
Rtop,Rwaist,Rbot=26,6,13
def radius(y):
    return np.interp(y,[Ybot,Ywaist,Ytop],[Rbot,Rwaist,Rtop])
GOLD=(0.93,0.95,1.0)   # cone lit like the roof (was warm gold 1.0,0.86,0.58)
for y in np.linspace(Ybot,Ytop,6):
    r=radius(y); S.add(resample(ell(y,r,r*0.22),3.0),GOLD,0.75)
# lattice: helical diagonals both ways
for k in range(6):
    for sgn in (-1,1):
        ys=np.linspace(Ybot,Ytop,60); th=np.radians(k*360/6+sgn*(ys-Ybot)*9)
        front=np.sin(th)<0.25
        P=np.c_[cx+radius(ys)*np.cos(th),ys+radius(ys)*0.22*np.sin(th)][front]
        if len(P)>2: S.add(resample(P,3.0),GOLD,0.45)
# ring deck around the waist (oval walkway)
rc=w((470,0))[0]; ry0=w((0,404))[1]
S.add(resample(arc(rc,ry0,56,4.5,180,360,140),2.0),WHITE)
S.add(resample(arc(rc,ry0+2.5,56,4.0,180,360,140),2.4),SILVER,0.8)
S.add(resample(arc(rc,ry0+2.5,56,3.0,0,180,140),3.6),SILVER,0.45)
# ---- small roof (right) and tall pole, street lamps
S.add(resample(W([(588,352),(770,356),(700,388),(588,352)]),2.0),WHITE,0.9)
S.add(resample(catmull(W([(600,360),(680,368),(740,362)]),60),2.6),(0.35,0.95,0.6),0.8)
S.add(resample(W([(670,232),(670,468)]),2.6),SILVER,0.6)
for (x,y) in [(438,326),(240,384),(95,402)]:
    S.add(resample(W([(x,y),(x+10,470)]),3.0),SILVER,0.45); S.add(w((x,y)),(1.0,0.75,0.35))
S.tag=('BASE',1,'NONE',0,0,0)
# lower building lights
S.add(resample(W([(250,440),(330,440)]),2.6),WARM,0.6); S.add(resample(W([(470,440),(620,440)]),2.6),(0.5,0.8,1.0),0.6)
# ---- light trails on the road (long exposure)
for i,(yy,col) in enumerate([(3.5,(1.0,0.95,0.85)),(0.8,(1.0,0.35,0.25))]):
    xx=np.linspace(-150,150,200); S.add(resample(np.c_[xx,yy+1.5*np.sin(xx/70+i)-xx*0.01],3.4),col,0.8)
print(S.count())
render(S,'out/s5.png','5. 영화의전당','야경 사진 기준: 지붕 밑면 곡선 문양(사진 색 그대로), 이음선 곡선, 모래시계 원뿔 격자 + 원형 데크, 천창·앞머리')
