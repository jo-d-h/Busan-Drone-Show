import numpy as np, math
from PIL import Image, ImageDraw, ImageFilter, ImageChops, ImageFont
KFONT='/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'

def catmull(ctrl, n=400, closed=False):
    P=np.array(ctrl,float)
    if closed: P=np.vstack([P[-1],P,P[0],P[1]])
    else: P=np.vstack([2*P[0]-P[1],P,2*P[-1]-P[-2]])
    out=[]
    segs=len(P)-3
    for i in range(segs):
        p0,p1,p2,p3=P[i:i+4]
        for t in np.linspace(0,1,max(2,n//segs),endpoint=(i==segs-1)):
            t2,t3=t*t,t*t*t
            out.append(0.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t2+(-p0+3*p1-3*p2+p3)*t3))
    return np.array(out)

def resample(poly, step, closed=False, offset=0.0):
    P=np.array(poly,float)
    if closed: P=np.vstack([P,P[:1]])
    d=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]
    L=d[-1]
    if L<1e-9: return P[:1]
    n=max(1,int(round(L/step)))
    s=(np.arange(n)+offset)/n*L if closed else np.linspace(0,L,n+1)
    return np.c_[np.interp(s,d,P[:,0]),np.interp(s,d,P[:,1])]

def arc(cx,cy,rx,ry,a0,a1,n=200):
    t=np.radians(np.linspace(a0,a1,n)); return np.c_[cx+rx*np.cos(t),cy+ry*np.sin(t)]

class Scene:
    # tag = (group, stage, part, pivot_x, pivot_y, radius); groups/parts are C++ enum names
    def __init__(s): s.pts=[]; s.tags=[]; s.tag=('NONE',1,'NONE',0,0,0)
    def add(s, P, col, a=1.0):
        c=np.array(col,float)
        for p in np.atleast_2d(P):
            s.pts.append((p[0],p[1],*(c if c.ndim==1 else c), a)); s.tags.append(s.tag)
    def addc(s, P, cols):
        for p,c in zip(P,cols): s.pts.append((p[0],p[1],*c,1.0)); s.tags.append(s.tag)
    def stroke(s, poly, step, col, closed=False, a=1.0):
        s.add(resample(poly,step,closed),col,a)
    def count(s): return len(s.pts)
    def arr(s): return np.array(s.pts)

def hexcol(h): h=h.lstrip('#'); return tuple(int(h[i:i+2],16)/255 for i in (0,2,4))
def lerpc(a,b,t): a=np.array(a);b=np.array(b); return tuple(a+(b-a)*t)

def render(scene, out, title='', sub='', W=1600, H=900, cy=82, hy=95, dot=2.0, cx=0):
    A=scene.arr() if isinstance(scene,Scene) else scene
    # sky
    y=np.linspace(0,1,H)[:,None]
    sky=np.dstack([6+10*y,8+12*y,18+22*y])*np.ones((1,W,1))
    img=Image.fromarray(sky.astype(np.uint8))
    d=ImageDraw.Draw(img)
    hx=hy*W/H
    def P(x,yy): return ((x-cx+hx)/(2*hx)*W, H-((yy-cy)+hy)/(2*hy)*H)
    # sea line
    _,sy=P(0,-2); d.rectangle([0,sy,W,H],fill=(5,8,16))
    glow=Image.new('RGB',(W,H),(0,0,0)); g=ImageDraw.Draw(glow)
    for x,yy,r,gg,b,a in A:
        px,py=P(x,yy); c=tuple(int(min(255,v*255*a)) for v in (r,gg,b))
        g.ellipse([px-4,py-4,px+4,py+4],fill=c)
    glow=glow.filter(ImageFilter.GaussianBlur(6))
    core=Image.new('RGB',(W,H),(0,0,0)); k=ImageDraw.Draw(core)
    for x,yy,r,gg,b,a in A:
        px,py=P(x,yy); c=tuple(int(min(255,(0.30+0.70*v)*255*a)) for v in (r,gg,b))
        k.ellipse([px-dot,py-dot,px+dot,py+dot],fill=c)
    img=ImageChops.add(ImageChops.add(img,glow),core)
    d=ImageDraw.Draw(img)
    if title:
        d.text((28,22),title,font=ImageFont.truetype(KFONT,34),fill=(235,240,250))
    if sub:
        d.text((28,66),sub,font=ImageFont.truetype(KFONT,22),fill=(170,180,200))
    d.text((W-200,H-40),f'드론 {len(A)}대',font=ImageFont.truetype(KFONT,22),fill=(150,160,180))
    img.save(out); return img
