"""Spool-to-first-guide distance (tangent length) per spool in each scene vs RRF M666 Y."""
import math, sys
from pxr import Usd, UsdGeom
from defs import *
seen=set()
for m in CATALOG['machines']:
    if m['line_layering'] or m['scene'] in seen: continue
    seen.add(m['scene'])
    st=Usd.Stage.Open(str(ROOT/m['scene']))
    p,a=rrf(m['rrf_config']); Y=floats(p.get(('M666','Y'))); labels=[l for l in LABELS if l in a]
    from pxr import Gf
    def wpos(prim):
        t=Gf.Vec3d(0,0,0)
        while prim and prim.GetPath().pathString!='/':
            a=prim.GetAttribute('xformOp:translate')
            if a and a.Get() is not None: t+=Gf.Vec3d(*a.Get())
            prim=prim.GetParent()
        return t
    out=[]
    for i,l in enumerate(labels):
        lens=set()
        for prim in st.Traverse():
            if prim.GetTypeName()!='CableJoint': continue
            b0=prim.GetRelationship('physics:body0').GetTargets(); b1=prim.GetRelationship('physics:body1').GetTargets()
            if not b0 or not b1: continue
            n0,n1=b0[0].name,b1[0].name
            if f'Spool{l}' in (n0,n1):
                sp=st.GetPrimAtPath(b0[0] if n0==f'Spool{l}' else b1[0]); other=st.GetPrimAtPath(b1[0] if n0==f'Spool{l}' else b0[0])
                d=(wpos(sp)-wpos(other)).GetLength()*1000; r=sp.GetAttribute('radius').Get()*1000
                ro=(other.GetAttribute('radius').Get() or 0)*1000 if other.GetAttribute('radius') else 0
                lens.add((round(math.sqrt(max(d*d-(r+0)**2,0)),1), other.GetName(), round(ro,1)))
        out.append((l, Y[i] if Y else None, sorted(lens)))
    print(m['scene'], m['rrf_config'].split('/')[-1])
    for o in out: print('   ',o)
