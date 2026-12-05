from lib import *
from matplotlib.path import Path
rng=np.random.default_rng(5)
S=Scene()
def hexgrid(x0,x1,y0,y1,p):
    pts=[];r=0;y=y0
    while y<=y1:
        xs=np.arange(x0+(p/2 if r%2 else 0),x1,p); pts+=[(x,y) for x in xs]; y+=p*0.866; r+=1
    return np.array(pts)
def boost(c):  # night-sky friendly: keep hue, lift brightness, push saturation so pale pink never reads as white
    c=np.array(c)/255.0; g=c.mean(); c=np.clip(g+(c-g)*1.9,0,1); m=c.max(); return tuple(np.clip(c/max(m,1e-3)*min(1,m*1.05+0.05),0,1))
S.tag=('TEXT',1,'NONE',0,0,0)
# ---- B mark: fill from the official image, colours sampled per dot, facet edges drawn
B=np.array(Image.open('logo_b.png').convert('RGBA')).astype(float)
bx0,by0,bs=310,310,1859.0   # bbox in px
SIZE=92; OX,OY=-148,18       # world placement (left, bottom)
def b2w(px,py): return (OX+(px-bx0)/bs*SIZE, OY+(1-(py-by0)/bs)*SIZE)
def w2b(x,y): return (bx0+(x-OX)/SIZE*bs, by0+(1-(y-OY)/SIZE)*bs)
G=hexgrid(OX,OX+SIZE,OY,OY+SIZE,3.4)
for x,y in G:
    px,py=w2b(x,y); px,py=int(px),int(py)
    if 0<=px<B.shape[1] and 0<=py<B.shape[0] and B[py,px,3]>200:
        S.addc([(x,y)],[boost(B[py,px,:3])])
# facet edges (bright creases), from the logo geometry (px in original 2481 image)
k=1.284
V={n:b2w(x*k,y*k) for n,(x,y) in dict(TL=(242,242),TR=(1327,242),R1=(1688,603),N=(1207,1084),R2=(1688,1327),BR=(1327,1688),BL=(242,1688),L1=(242,603)).items()}
for a,b in [('TL','TR'),('TR','R1'),('R1','N'),('N','R2'),('R2','BR'),('BR','BL'),('BL','TL'),('L1','TR'),('L1','R2'),('BL','R2')]:
    P=resample([V[a],V[b]],2.6)
    S.addc(P,[lerpc(boost(B[int(min(B.shape[0]-1,max(0,w2b(*p)[1]))),int(min(B.shape[1]-1,max(0,w2b(*p)[0]))),:3]),(1,1,1),0.0) for p in P])
# ---- wordmark: traced from the official image, letters filled with dots
T=np.array(Image.open('logo_txt.png').convert('RGB')).astype(float)
up=8
Tb=np.array(Image.fromarray(T.astype(np.uint8)).resize((T.shape[1]*up,T.shape[0]*up),Image.BICUBIC)).astype(float)
sat=Tb.max(2)-Tb.min(2)
tx0,tx1,ty0,ty1=24,227,34,150
W=170; s=W/(tx1-tx0); TX,TY=-36,20
# the small 's' of 'is' (logo px x 35-56, y 105-126) reads as 'e' once dotted, because of its two
# terminal stubs; redraw it as a clean stroke without the stubs and sample that mask instead.
SBOX=(33*up,58*up,103*up,128*up)
smask=Image.new('L',(Tb.shape[1],Tb.shape[0]),0)
ImageDraw.Draw(smask).line([(55*up,106.5*up),(37*up,106.5*up),(37*up,115.5*up),(53.5*up,115.5*up),
                            (53.5*up,124.5*up),(35*up,124.5*up)],fill=255,width=int(4.5*up),joint='curve')
ImageDraw.Draw(smask).line([(35*up,127.2*up),(53.5*up,127.2*up)],fill=255,width=int(1.5*up))   # extra light row under the s
smask=np.array(smask)
def inS(ix,iy): return SBOX[0]<=ix<SBOX[1] and SBOX[2]<=iy<SBOX[3]
G=hexgrid(TX,TX+W,TY,TY+(ty1-ty0)*s,2.45)
for x,y in G:
    px=(tx0+(x-TX)/s)*up; py=(ty1-(y-TY)/s)*up
    ix,iy=int(px),int(py)
    if 0<=ix<Tb.shape[1] and 0<=iy<Tb.shape[0] and (smask[iy,ix]>0 if inS(ix,iy) else sat[iy,ix]>70) and iy<150*up:
        # take the colour of the most saturated pixel nearby so anti-aliased (whitish) edges never leak in
        r=14; y0,y1,x0,x1=max(0,iy-r),iy+r+1,max(0,ix-r),ix+r+1
        win=sat[y0:y1,x0:x1]; j=np.unravel_index(np.argmax(win),win.shape)
        S.addc([(x,y)],[boost(Tb[y0+j[0],x0+j[1]])])
nt=S.count()
# ---- fireworks above (side bursts sit 10 higher so their trails rise clear of the logo/text; top stays below the centre burst, so the export scale is unchanged)
for bi,(cx,cy,R,col,n) in enumerate([(-100,146,18,(1.0,0.65,0.15),20),(5,142,24,(1.0,0.25,0.75),26),(108,146,18,(0.25,0.85,1.0),20)]):
    S.tag=('FIREWORK',2,'FIREWORK_%d'%(bi+1),cx,cy,R)
    for kk in range(n):
        a=2*np.pi*kk/n+rng.normal(0,0.04); L=R*(0.85+0.15*rng.random())
        r=np.linspace(R*0.3,L,4)
        S.add(np.c_[cx+r*np.cos(a),cy+r*np.sin(a)],col,1.0)
print(nt,S.count())
render(S,'out/s6.png','6. 피날레','보내주신 공식 B 마크와 Busan is good 워드마크를 그대로 따서 점으로 채움 + 불꽃')
