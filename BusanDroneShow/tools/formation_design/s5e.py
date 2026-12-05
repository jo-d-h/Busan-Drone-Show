# Cinema variant traced from the frontal daytime photo (cine_day2.png): straight roof edges,
# long level-ish left slab, deep curved underside over the cone, big prow face on the right.
# Under-roof parts (cone, ring deck, small roof, poles, trails) and LED colours come from s5c.
import runpy, numpy as np, contextlib, io, lib
from lib import *
from matplotlib.path import Path
_r=lib.render; lib.render=lambda *a,**k: None
with contextlib.redirect_stdout(io.StringIO()):
    g=runpy.run_path('s5c.py')
lib.render=_r
S=Scene()
for p,t in zip(g['S'].pts,g['S'].tags):           # keep everything that is not the roof
    if t[0]=='ROOF': continue
    if t[0]=='SIDE' and abs(p[0]-(670*0.355-150))<0.3: continue   # tall pole would cut through the prow
    S.tag=t; S.add([p[:2]],tuple(p[2:5]),p[5])
K=0.37
def w(p):
    x,y=p[0]*K-148,(470-p[1])*K
    return (-2+(x+2)*1.15, 27+(y-27)*1.15)   # roof enlarged 15% around the belly
def W(pts): return np.array([w(p) for p in pts])
WHITE=(0.93,0.95,1.0); SILVER=(0.70,0.76,0.92)
S.tag=('ROOF',3,'NONE',0,0,0)
LT,A,R=(65,333),(565,80),(720,268)
top=W([LT,A]); right=catmull(W([A,(645,175),R]),80)
crease=catmull(W([LT,(200,330),(330,310),(450,240),(530,150),A]),300)
bottom=catmull(W([LT,(200,352),(330,368),(420,385),(470,388),(540,360),(620,320),(690,290),R]),400)
fold=catmull(W([A,(572,200),(585,322)]),80)
for P,st in ((top,2.0),(right,2.0),(bottom,2.0),(crease,2.2)): S.add(resample(P,st),WHITE)
S.add(resample(fold,3.2),SILVER,0.8)
# top surface: panel lines parallel to the top edge + skylight
for t in (0.35,0.7):
    B=resample(crease,0.5); n=len(B); T0=np.linspace(top[0],top[1],n)
    S.add(resample(T0*(1-t)+B*t,4.0)[2:-2],SILVER,0.5)
sky=W([(222,306),(292,263),(290,283),(226,306)])
S.add(resample(sky,1.7,closed=True),(0.45,0.70,1.0))
for t in np.linspace(0.2,0.8,4): S.add(resample([sky[0]*(1-t)+sky[1]*t, sky[3]*(1-t)+sky[2]*t],1.6),(0.4,0.62,1.0),0.8)
# prow face: vents
for c in [(596,207),(632,240)]:
    for k in range(4): S.add(resample(W([(c[0]-13,c[1]-6+k*4),(c[0]+13,c[1]-12+k*4)]),1.9),SILVER,0.8)
# --- LED underside: between crease (+fold) and bottom, colours mapped from the night photo soffit
upper=np.vstack([crease,fold[1:]]); reg=Path(np.vstack([upper,bottom[bottom[:,0]<=fold[-1,0]][::-1]]))
Tb,Bb,photo=g['Tb'],g['Bb'],g['photo']
TbA=resample(Tb,0.5); BbA=resample(Bb,0.5)
x0,x1=w(LT)[0],w((585,0))[0]
def colour(p):
    u=np.clip((p[0]-x0)/(x1-x0),0,1)
    ytop=np.interp(p[0],upper[:,0],upper[:,1]) if True else 0
    ybot=np.interp(p[0],bottom[:,0],bottom[:,1])
    f=np.clip((ytop-p[1])/max(ytop-ybot,1),0,1)
    i=int(u*(len(TbA)-1)); j=int(u*(len(BbA)-1))
    return photo(TbA[i]*(1-f)+BbA[j]*f)
seam=catmull(W([(440,232),(452,300),(470,388)]),200)
S.add(resample(seam,1.9),(0.95,0.85,1.0),0.95)
for d in np.arange(-150,170,17.0):
    if abs(d)<4: continue
    L=seam.copy(); L[:,0]+=d*K*(1+0.002*d)
    tilt=(crease[-1,1]-crease[0,1])/(crease[-1,0]-crease[0,0])*0.55
    L[:,1]+=d*K*tilt
    ext=catmull(np.vstack([L[0]-(L[5]-L[0])*10,L,L[-1]+(L[-1]-L[-6])*10]),300)
    P=resample(ext,3.1); P=P[reg.contains_points(P,radius=-1.2)]
    S.addc(P,[colour(p) for p in P])
U=resample(upper,0.5); Bt=resample(bottom[bottom[:,0]<=fold[-1,0]],0.5)
iU=np.linspace(0,len(U)-1,400).astype(int); iB=np.linspace(0,len(Bt)-1,400).astype(int)
for f in np.linspace(0.15,0.88,6):
    P=resample(U[iU]*(1-f)+Bt[iB]*f,3.1)[4:]; P=P[reg.contains_points(P,radius=-1.5)]
    S.addc(P,[colour(p) for p in P])
print(S.count())
if __name__=='__main__':
    render(S,'out/s5_photo1.png','5. 영화의전당 (수정안: 정면 사진 윤곽)','왼쪽 얇은 판은 거의 수평, 아랫면은 원뿔 위로 깊게 처지는 곡선, 오른쪽 큰 앞머리 면')
