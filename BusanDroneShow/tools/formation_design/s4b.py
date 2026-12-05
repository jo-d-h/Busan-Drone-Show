from lib import *
S=Scene()
WHITE=(0.95,0.95,1.0); LAV=(0.86,0.78,1.0); VIO=(0.60,0.32,1.0); MAG=(1.0,0.32,0.82); PUR=(0.62,0.45,1.0); WARM=(1.0,0.78,0.42)
TX=108; AX=148; TOP=114
DT,DM,DB=44,38.5,32          # top chord, lower road deck, bottom chord
def ledcol(x):
    t=np.exp(-((x-35)/20)**2)+np.exp(-((x+95)/20)**2)
    return lerpc(VIO,MAG,min(1,t))
def L(a,b,step,col,alpha=1.0): S.add(resample([a,b],step),col,alpha)
# ---- deck: double-deck Warren truss with verticals, LED on every member
for y,st in ((DT,2.3),(DB,2.3)):
    S.tag=('DECK_UP' if y==DT else 'DECK_LOW',3 if y==DT else 2,'NONE',0,0,0)
    P=resample([(-160,y),(160,y)],st); S.addc(P,[ledcol(p[0]) for p in P])
S.tag=('DECK_LOW',2,'NONE',0,0,0)
L((-160,DM),(160,DM),3.0,PUR,0.6)
pitch=8.0; xs=np.arange(-160,160.1,pitch)
for i in range(len(xs)-1):
    a=(xs[i],DB if i%2==0 else DT); b=(xs[i+1],DT if i%2==0 else DB)
    P=resample([a,b],2.4)[1:-1]; S.addc(P,[ledcol(p[0]) for p in P])
for x in xs[1:-1:2]:
    P=resample([(x,DB),(x,DT)],3.0)[1:-1]; S.addc(P,[lerpc(ledcol(x),(1,1,1),0.3) for p in P])
# road lamps on the upper deck
S.tag=('DECK_UP',3,'NONE',0,0,0)
for x in np.arange(-154,155,14.0):
    if abs(abs(x)-TX)<6: continue
    L((x,DT+0.5),(x,DT+6),2.0,(0.75,0.75,0.85),0.7); S.add((x+1.6,DT+6.4),WARM)
# ---- main cable
S.tag=('CABLE',4,'NONE',0,0,0)
def main_y(x): return DT+3+(TOP-3-(DT+3))*(x/TX)**2
xm=np.linspace(-TX,TX,500)
S.add(resample(np.c_[xm,main_y(xm)],2.0),LAV)
S.add(resample(np.c_[xm,main_y(xm)+1.4],4.0),(0.75,0.65,1.0),0.6)
def side_y(x):
    u=(abs(x)-TX)/(AX-TX)
    return (TOP-3)+((DT+12)-(TOP-3))*u - 16*u*(1-u)
for s in (-1,1):
    xx=s*np.linspace(TX,AX,200)
    S.add(resample(np.c_[xx,[side_y(x) for x in xx]],2.0),LAV)
    S.add(resample(np.c_[xx,[side_y(x)+1.4 for x in xx]],4.0),(0.75,0.65,1.0),0.6)
# suspenders every 4 m
for x in np.arange(-TX+5,TX-4,5.0):
    if main_y(x)-DT>5: L((x,DT+1.5),(x,main_y(x)-1),3.4,PUR,0.7)
for s in (-1,1):
    for ax in np.arange(TX+5,AX-7,5.0):
        x=s*ax; L((x,DT+1.5),(x,side_y(x)-1),3.4,PUR,0.7)
# ---- towers:
S.tag=('PIER',1,'NONE',0,0,0)
def tower(cx):
    wb,wt=9.0,6.0
    for s in (-1,1):
        # outer and inner edge of each leg (gives thickness)
        L((cx+s*wb,4),(cx+s*wt,TOP),1.9,WHITE)
    # cap
    L((cx-wt-2,TOP),(cx+wt+2,TOP),1.8,WHITE); L((cx-wt-2,TOP+3),(cx+wt+2,TOP+3),1.8,WHITE)
    L((cx-wt-2,TOP),(cx-wt-2,TOP+3),1.5,WHITE); L((cx+wt+2,TOP),(cx+wt+2,TOP+3),1.5,WHITE)
    # saddle on top
    S.add((cx,TOP+4.5),LAV)
    # upper opening: straight sides then pointed (gothic) arch
    hw=3.2; y0=DT+4; y1=TOP-22
    S.add(resample([(cx-hw,y0),(cx-hw,y1)],1.9),WHITE); S.add(resample([(cx+hw,y0),(cx+hw,y1)],1.9),WHITE)
    for s in (-1,1):
        a=arc(cx-s*hw*0.9,y1,hw*1.9,16,90 if s<0 else 0,180 if s<0 else 90,80)
        a=a[(a[:,0]-cx)*s>=-0.01]
        S.add(resample(a,1.9),WHITE)
    L((cx-hw,y0),(cx+hw,y0),1.9,WHITE)
    # light inside opening (soft uplight)
    for y in np.arange(y0+4,y1+8,4.5): S.add((cx,y),(0.80,0.62,1.0),0.6)
    # lower portal below the deck
    lo=np.vstack([[(cx-hw,6)],arc(cx,DB-7,hw,5,180,0,40),[(cx+hw,6)]]); S.add(resample(lo,1.9),WHITE)
    # pier: stepped footing
    for (w,y) in ((13,4),(15,0)):
        S.add(resample([(cx-w,y),(cx+w,y)],2.2),(0.78,0.78,0.88),0.85)
    L((cx-13,4),(cx-15,0),2,(0.78,0.78,0.88),0.85); L((cx+13,4),(cx+15,0),2,(0.78,0.78,0.88),0.85)
for cx in (-TX,TX): tower(cx)
# ---- anchorages: wedge blocks with slanted face where the cable enters
for s in (-1,1):
    blk=[(s*(AX-6),DB),(s*(AX-2),DT+12),(s*(AX+6),DT+12),(s*(AX+11),0),(s*(AX-1),0),(s*(AX-6),DB)]
    S.add(resample(blk,2.0),(0.85,0.85,0.95),0.9)
print(S.count())
render(S,'out/s4.png','4. 광안대교 (정면)','주경간을 길게, 2층 트러스·수직재, 주탑 아치창, 앵커 블록, 가로등. 트러스 LED는 보라 위로 분홍이 흐름')
