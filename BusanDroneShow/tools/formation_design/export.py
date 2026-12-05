# Exports the approved mockup formations as C++ data (FormationData.cpp).
# Usage: python export.py            -> writes ../../FormationData.cpp
#        python export.py <out.cpp>  -> writes elsewhere
# Needs: numpy, pillow, matplotlib. Preview PNGs: run each sNN.py directly (needs an out/ folder).
import runpy, sys, os, numpy as np, contextlib, io
here=os.path.dirname(os.path.abspath(__file__)); os.chdir(here); sys.path.insert(0,here)
import lib
lib.render=lambda *a,**k: None   # preview images are not needed when exporting
def grab(script, call=None):
    with contextlib.redirect_stdout(io.StringIO()):
        g=runpy.run_path(script, run_name='export')
    return call(g) if call else g['S']
scenes={'Waves':grab('s1.py',lambda g:g['scene'](0)),'Bridge':grab('s4b.py'),'Cinema':grab('s5e.py'),'Finale':grab('s6b.py')}
BASE=.64
out=['// 자동 생성 파일: tools/formation_design/export.py 로 다시 만듭니다. 직접 수정하지 마세요.',
     '// 승인된 장면 시안(파도·광안대교·영화의전당·피날레)의 점 좌표(미터), 색, 그룹, 단계, 동작 태그입니다.',
     '#include "FormationData.h"','','namespace FormationData','{','namespace','{','using G = DroneGroup;','using P = MotionPart;']
summary=[]
for name,S in scenes.items():
    A=np.array(S.pts,float); T=S.tags
    xmin,xmax,ymin,ymax=A[:,0].min(),A[:,0].max(),A[:,1].min(),A[:,1].max()
    k=min(1.0,150/(ymax-ymin),322/(xmax-xmin)); cx=(xmin+xmax)/2
    def X(x): return (x-cx)*k
    def Y(y): return 12+(y-ymin)*k
    lo=name.lower(); out.append(f'const Point {lo}[] = {{')
    n=0; piv={}
    for p,t in zip(A,T):
        x,y,r,g,b,a=p; grp,st,part,px,py,rad=t
        if grp=='NONE': raise SystemExit(f'untagged point in {name}')
        br=BASE*min(1,a)
        if br<0.05: continue
        if part!='NONE': piv[part]=(X(px),Y(py),rad*k)
        c=[int(round(255*min(1,max(0,v)))) for v in (r,g,b,br)]
        out.append(f'    {{{X(x):.1f}f, {Y(y):.1f}f, {c[0]}, {c[1]}, {c[2]}, {c[3]}, G::{grp}, {st}, P::{part}}},')
        n+=1
    out.append('};')
    if piv:
        out.append(f'const Pivot {lo}Pivots[] = {{')
        for part,(px,py,rad) in piv.items(): out.append(f'    {{P::{part}, {px:.2f}f, {py:.2f}f, {rad:.2f}f}},')
        out.append('};')
    summary.append((name,n,k,bool(piv)))
out+=['} // namespace','Table Get(ShowPlan::Scene scene)','{','    switch (scene)','    {']
for name,n,k,hp in summary:
    lo=name.lower()
    pv=f'{lo}Pivots, int(sizeof({lo}Pivots) / sizeof(Pivot))' if hp else 'nullptr, 0'
    out+=[f'    case ShowPlan::{name}:',f'        return {{{lo}, int(sizeof({lo}) / sizeof(Point)), {pv}}};']
out+=['    default:','        return {nullptr, 0, nullptr, 0};','    }','}','} // namespace FormationData','']
open(sys.argv[1] if len(sys.argv)>1 else os.path.join(here,'..','..','FormationData.cpp'),'w',encoding='utf-8-sig',newline='\r\n').write('\n'.join(out))
for s in summary: print(*s)
