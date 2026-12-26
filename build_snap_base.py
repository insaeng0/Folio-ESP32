"""Folio external demonstration base v2 — millimetres, no cable ties or separate pins.
Uses nominal PCB dimensions; measure actual boards and verify fit before printing.
"""
from pathlib import Path
import sys, math, struct, json, collections
from OCP.gp import gp_Pnt, gp_Vec
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
OUT=Path(sys.argv[1]); OUT.mkdir(parents=True,exist_ok=True)
W,D,T=198.,250.,4.
HOLDER=(2.5,2.,127.5,248.)
# Upside-down boards: nominal dimensions from earlier model, not measured.
BOARDS=[dict(name='ESP32',cx=155.5,y=170.,w=30.,l=57.),
        dict(name='Nano',cx=155.5,y=89.,w=18.,l=45.)]
Z=14.; PCB=1.6; SIDE_CLEAR=.20; TOP_CLEAR=.20
def box(x0,y0,z0,x1,y1,z1):
    assert x1>x0 and y1>y0 and z1>z0
    return BRepPrimAPI_MakeBox(gp_Pnt(x0,y0,z0),gp_Pnt(x1,y1,z1)).Shape()
def xz_prism(profile,y0,y1):
    # Prism runs along the board insertion direction (Y).
    wire=BRepBuilderAPI_MakePolygon()
    for x,z in profile:wire.Add(gp_Pnt(x,y0,z))
    wire.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),gp_Vec(0,y1-y0,0)).Shape()
def xy_prism(profile,z0,z1):
    wire=BRepBuilderAPI_MakePolygon()
    for x,y in profile:wire.Add(gp_Pnt(x,y,z0))
    wire.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),gp_Vec(0,0,z1-z0)).Shape()
def fuse(s,t):
    op=BRepAlgoAPI_Fuse(s,t); assert op.IsDone(); return op.Shape()
def cut(s,t):
    op=BRepAlgoAPI_Cut(s,t); assert op.IsDone(); return op.Shape()
def volume(s):
    p=GProp_GProps();BRepGProp.VolumeProperties_s(s,p);return p.Mass()
def bounds(s):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b,False,False)
    return b.CornerMin().Coord()+b.CornerMax().Coord()
def count(s):
    e=TopExp_Explorer(s,TopAbs_SOLID);n=0
    while e.More():n+=1;e.Next()
    return n
def check_common(s,t):
    op=BRepAlgoAPI_Common(s,t);assert op.IsDone();return abs(volume(op.Shape()))
# 3 mm bevels; no sharp corner on the floor plate.
s=xy_prism([(3,0),(W-3,0),(W,3),(W,D-3),(W-3,D),(3,D),(0,D-3),(0,3)],0,T)
def add(t):
    global s
    s=fuse(s,t)
# Reuse the existing bookshelf as a lift-out module. Captured laterally, not a structural lock.
for ya,yb in [(23,61),(188,226)]:
    add(box(.4,ya,T,2.,yb,T+3.3))
    add(box(128.,ya,T,131.,yb,T+3.3))
for xa,xb in [(19,48),(82,111)]:
    add(box(xa,.4,T,xb,1.5,T+3.3))
    add(box(xa,248.5,T,xb,249.6,T+3.3))
# Inverted PCB slide rails. 1.25mm support ledges, 0.60mm capture lips, 0.20 mm clearance.
# Ends remain open for the USB connector and jumper wires. No printed part presses on components.
for b in BOARDS:
    x0=b['cx']-b['w']/2; x1=b['cx']+b['w']/2
    y0=b['y']; y1=y0+b['l']
    ztop=Z+PCB+TOP_CLEAR
    for side in [-1,1]:
        edge=x0 if side==-1 else x1
        def x(u):return edge+side*u
        # Continuous upright outer rail, small edge ledge, low capture lip over bare PCB margin.
        profile=[(x(2.25),T),(x(-1.25),T),(x(-1.25),Z),(x(SIDE_CLEAR),Z),
                 (x(SIDE_CLEAR),ztop),(x(-.60),ztop),(x(-.60),ztop+1.25),
                 (x(2.25),ztop+1.25)]
        # Two rail segments leave the PCB sides available for access and ventilation.
        for ya,yb in [(y0+4,y0+17),(y0+21,y1-8)]:
            add(xz_prism(profile,ya,yb))
        # Front stop only at outer PCB corners, clear of the connector at the center.
        xa,xb=sorted([x(-.75),x(2.25)])
        add(box(xa,y0-2,T,xb,y0-.20,ztop+1))
    # A long, integral side spring on the right: pull its tab outward, slide in from the rear,
    # release after seating. The catch bears on a rear corner, never the USB connector.
    # Cantilever is independent of plate along its length; root alone joins the plate.
    # The latch is CAD-modelled in the rest position, opening travel must be checked on a sample.
    # The rear catch needs a supported root in front of rail segment, outside nominal PCB.
    rx=x1+3.5
    anchor_y=y1-22
    add(box(rx,anchor_y,T,rx+3,anchor_y+4,Z+PCB+1.15))
    arm=[(rx,anchor_y+2),(rx+1.65,anchor_y+2),(rx+1.65,y1+4.5),
         (x1-1.05,y1+4.5),(x1-1.05,y1+.20),(rx,y1+.20)]
    add(xy_prism(arm,Z-.2,Z+PCB+1.15))
    # Integral finger tab extends out; no additional printed pins, ties or screws.
    add(box(rx+1.1,y1+1,Z-.2,rx+5.8,y1+5.5,Z+PCB+1.15))
# Broad open raceway, interrupted low walls permit leads to exit horizontally or upwards.
for y0,y1 in [(12,58),(69,126),(137,194),(205,238)]:
    add(box(195.,y0,T,197.,y1,T+6))
for y0,y1 in [(19,34),(62,78),(145,157),(230,240)]:
    add(box(180.,y0,T,182.,y1,T+4))
for y0,y1 in [(15,31),(72,83),(144,159),(234,244)]:
    add(box(130.7,y0,T,132.9,y1,T+5.5))
# Mesh validation and collision checks at nominal seat positions.
u=ShapeUpgrade_UnifySameDomain(s,True,True,False);u.Build();s=u.Shape()
assert BRepCheck_Analyzer(s).IsValid() and count(s)==1
assert check_common(s,box(HOLDER[0],HOLDER[1],T+.0001,HOLDER[2],HOLDER[3],155))<1e-5
for b in BOARDS:
    a=b['cx']-b['w']/2;c=b['cx']+b['w']/2;y=b['y'];e=y+b['l']
    assert check_common(s,box(a+.0001,y+.0001,Z+.0001,c-.0001,e-.0001,Z+PCB-.0001))<1e-5
stl=OUT/'Folio_Base_SnapFit.stl'
BRepMesh_IncrementalMesh(s,.035,False,.12,True)
w=StlAPI_Writer();w.ASCIIMode=False;assert w.Write(s,str(stl))
data=stl.read_bytes(); n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+50*n
edges=collections.Counter()
for i in range(n):
    pts=[tuple(round(v,5) for v in struct.unpack_from('<3f',data,84+i*50+12+j*12)) for j in range(3)]
    assert len(set(pts))==3
    for a,b in zip(pts,pts[1:]+pts[:1]):edges[tuple(sorted((a,b)))]+=1
assert set(edges.values())=={2},collections.Counter(edges.values())
step=OUT/'Folio_Base_SnapFit.step'
wr=STEPControl_Writer();assert wr.Transfer(s,STEPControl_AsIs)==IFSelect_RetDone;assert wr.Write(str(step))==IFSelect_RetDone
audit=dict(bounds_mm=list(bounds(s)),solid_count=count(s),watertight=True,triangles=n,
           volume_mm3=round(volume(s),2),holder_nominal_mm=[125,246],nominal_pcb_clearances_mm={"side":SIDE_CLEAR,"top":TOP_CLEAR,"underside":Z-T},
           boards=BOARDS,cad_interference_mm3=0,physical_snap_force_and_fit_tested=False)
(OUT/'Folio_Base_Validation.json').write_text(json.dumps(audit,indent=2))
print(json.dumps(audit,indent=2))
