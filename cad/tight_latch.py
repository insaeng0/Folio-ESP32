"""Folio 08_Latch: one pair of tightened cover retaining pins, compatible with both covers.
Usage: python tight_latch.py 01_Base_SnapFit.step output_directory
Run alongside the Folio cad/build.py and cad/lite.py source files.
"""
from pathlib import Path
import sys, json, collections, struct
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
from build import *
import lite
base_path, out=Path(sys.argv[1]),Path(sys.argv[2])
out.mkdir(parents=True,exist_ok=True)
d=Design()
reader=STEPControl_Reader();assert reader.ReadFile(str(base_path)).name=='IFSelect_RetDone'
reader.TransferRoots()
# Current replacement base STEP is exported in printable coordinates.
# Undo original normalization so the pin and lid assembly datums match.
base=move(reader.OneShape(),0,(d.x0,d.y0,0))
assert BRepCheck_Analyzer(base).IsValid()
orig=body(d)
assert all(abs(a-b)<1e-5 for a,b in zip(bounds(base),bounds(orig)))
lids={'B':lid(d),'B_Lite':lite.cover(d)}
def common_volume(a,s):
    ab=bounds(a);sb=bounds(s)
    if any(min(ab[i+3],sb[i+3])-max(ab[i],sb[i])<1e-8 for i in range(3)):return 0.
    op=BRepAlgoAPI_Common(a,s);assert op.IsDone()
    return abs(prop(op.Shape())[0])
def pin(width,height):
    x=d.dx;h=width/2;z0=19-height/2;z1=19+height/2
    # Keep original 24mm length, head shoulder, head width and insertion axis.
    # Leading 2.6mm taper aligns the shank into the 6.6x4.6 slot.
    profile=[(x+55,-2.05),(x+57.6,-h),(x+75.4,-h),
             (x+75.4,-6),(x+78.4,-6),(x+79,-5.4),
             (x+79,5.4),(x+78.4,6),(x+75.4,6),
             (x+75.4,h),(x+57.6,h),(x+55,2.05)]
    s=prism('Z',z0,z1,profile)
    # Top bevel on nose, retaining a totally flat underside for printing.
    cut_wedge=prism('Y',-4,4,[(x+54.9,z1-.5),(x+57.5,z1),(x+57.5,z1+.8),(x+54.9,z1+.8)])
    return clean(cut(s,cut_wedge))
def test_mesh(path,expected_components):
    data=path.read_bytes(); n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+n*50
    edges=collections.Counter();links={}
    for i in range(n):
        pts=[tuple(round(v,5) for v in struct.unpack_from('<3f',data,84+i*50+12+j*12)) for j in range(3)]
        assert len(set(pts))==3
        for a,b in zip(pts,pts[1:]+pts[:1]):
            edges[tuple(sorted((a,b)))]+=1
            links.setdefault(a,set()).add(b);links.setdefault(b,set()).add(a)
    assert set(edges.values())=={2},collections.Counter(edges.values())
    unseen=set(links);components=0
    while unseen:
        components+=1;stack=[unseen.pop()]
        while stack:
            for v in links[stack.pop()] & unseen:
                unseen.remove(v);stack.append(v)
    assert components==expected_components,(components,expected_components)
    return n
results={}
for label,width,height in [('Tight',6.4,4.4),('Snug',6.2,4.2)]:
    s=pin(width,height)
    assert BRepCheck_Analyzer(s).IsValid()
    # Every pin tested at both positions and for insertion/withdrawal, with exact current base.
    tests=0
    for cover_name,cover in lids.items():
        for y in d.locks:
            for shift in [i*.5 for i in range(61)]:
                q=move(s,0,(shift,y,0))
                for obstacle,shape in [('base',base),('lid',cover)]:
                    overlap=common_volume(q,shape)
                    assert overlap<1e-5,(label,cover_name,y,shift,obstacle,overlap)
                    tests+=1
    p=printable('08_Latch',s); bb=bounds(p)
    # Two copies are intentionally separate shells, with 5mm gap.
    q=move(p,0,(0,17,0))
    compound=TopoDS_Compound();builder=BRep_Builder();builder.MakeCompound(compound);builder.Add(compound,p);builder.Add(compound,q)
    path=out/f'08_Latch_{label}_x2.stl';stl(compound,path);n=test_mesh(path,2)
    if label=='Tight':
        step({'08_Latch_1':(p,'amber'),'08_Latch_2':(q,'amber')},out/'08_Latch_Tight_x2.step')
    results[label]={'shank_mm':[width,height], 'clearance_per_side_mm':round((6.6-width)/2,3),
      'clearance_vertical_each_mm':round((4.6-height)/2,3),'dimensions_single_mm':[round(bb[i+3]-bb[i],3) for i in range(3)],
      'pin_count':2,'closed_mesh_shells':2,'triangles':n,'cad_interference_tests':tests,'cad_interferences':0}
audit={'slot_nominal_mm':[6.6,4.6], 'original_pin_shank_mm':[6,4], 'base':'01_Base_SnapFit.step (ESP32+Nano)', 'cover_variants':list(lids),'physical_fit_tested':False,'variants':results}
(out/'08_Latch_Validation.json').write_text(json.dumps(audit,indent=2))
print(json.dumps(audit,indent=2))
