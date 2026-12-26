"""Folio B/Lite: replacement 01_Base, not the separate demo pad.
Preserve mechanical mating geometry; revise ESP32 seat and add Nano retention in the front bay.
Run using Python + OCP in an environment containing the adjacent original source files.
"""
import sys, json, math, struct, collections
from pathlib import Path
import build as b
import lite
from build import *

# Original board park: nominal PCB width 30 mm; new inverted mount length 57 mm.
PCB_W=30.0; PCB_L=57.0; PCB_T=1.6
SIDE_CLEAR=.20; TOP_CLEAR=.20
MOUNT_Z=14.0  # maintains original lid stop clearance
OUT=Path(sys.argv[1]);OUT.mkdir(parents=True,exist_ok=True)

def common_volume(a,s):
    ab=bounds(a); sb=bounds(s)
    if any(min(ab[i+3],sb[i+3])-max(ab[i],sb[i])<1e-7 for i in range(3)):return 0.0
    op=BRepAlgoAPI_Common(a,s)
    assert op.IsDone()
    return abs(prop(op.Shape())[0])

def mechanism_only(d):
    """Unchanged body from original build.py, excluding the ESP pocket."""
    Z=d.pivot_z;B=d.B;A=d.A;dx=d.dx
    deck=prism('Z',0,7,bevel(d.x0,d.y0,d.x1,d.y1,3),
      [rect(x-3-d.fit,y-5-d.fit,x+3+d.fit,y+5+d.fit) for x in (d.x0+7.5,d.x1-7.5) for y in d.joins])
    side=[(-80,7),(119,7),(119,Z+7),(115,Z+11),(-76,Z+11),(-80,Z+7)]
    bits=[deck,prism('X',-B-6,-B,side,[keyhole(0,Z,5.25)]),
          prism('X',B,B+5.1,side,[keyhole(0,Z,5.25)])]
    for lo,hi in [(-77,-27),(16,118)]:bits.append(box(B,B+5.1,lo,hi,Z+10,125))
    t=radians(d.throw)
    def sl(y):return Z-9/cos(t)+y*tan(t)
    bits.extend([prism('X',-A+2,A-2,[(-77,7),(-57,7),(-57,sl(-57)),(-77,sl(-77))]),
       box(-A+2,A-2,96,118,7,Z-9),box(-A-.2,A+.2,-100,-97,7,63),
       box(-A-.2,A+.2,138,141,7,63),saddle(d)])
    for y in d.locks:
        bits.append(prism('X',dx+58,dx+71.6,rect(y-7,7,y+7,31),[rect(y-3.3,16.7,y+3.3,21.3)]))
    # Keep original rear wire guides (not cable ties).
    for y in (46,70):bits.append(box(dx+68,dx+70,y,y+4,7,25))
    return clean(unite(*bits))

def board_mount(x0,y0,w,l):
    x1=x0+w; y1=y0+l
    z=MOUNT_Z; top=z+PCB_T+TOP_CLEAR
    # Slide under the left rigid retaining lip, then seat the right edge.
    # The board touches only bare PCB margins; verify actual headers do not encroach.
    left=[(x0-2.2,7),(x0+1.15,7),(x0+1.15,z),(x0-SIDE_CLEAR,z),
          (x0-SIDE_CLEAR,top),(x0+.65,top),(x0+.65,top+1.0),
          (x0-2.2,top+1.0)]
    pieces=[]
    for a,c in [(y0+4,y0+17),(y0+25,y1-5)]:
        pieces.append(prism('Y',a,c,left))
    # Right ledges are deliberately separated from spring beams along Y,
    # leaving both snap hooks free to bend over their full upright length.
    for a,c in [(y0+4,y0+17),(y0+25,y1-14),(y1-4.5,y1-2.5)]:
        pieces.append(box(x1-1.15,x1+.65,a,c,7,z))
    # Right wall: 2 downward insertion compliant snap hooks, 1.2 mm spring wall.
    # 0.55 mm positive capture width, 0.20 mm nominal side clearance. Rounded/ramped tip
    # derives from a sloped polygon; upright beam grows directly from the base.
    for a,c in [(y0+19,y0+24),(y1-12,y1-6)]:
        # A small leg from the side clearance line to the outer wall and tapered entry.
        # Flex toward +X away from the PCB when pressed from above or released.
        p=[(x1+SIDE_CLEAR,7),(x1+1.45,7),(x1+1.45,top+.85),
           (x1+.40,top+1.35),(x1-.55,top+.65),(x1-.55,top),
           (x1+SIDE_CLEAR,top)]
        pieces.append(prism('Y',a,c,p))
    # Four short corner stops retain fore/aft motion without blocking rear USB.
    for a,c in [(x0-1.85,x0+1.2),(x1-1.2,x1+1.85)]:
        pieces.append(box(a,c,y0-1.75,y0-.20,7,z+1.0))
        pieces.append(box(a,c,y1+.20,y1+1.25,7,z+1.0))
    return pieces,(x0,y0,x1,y1)

def revised_body(d):
    core=mechanism_only(d)
    esp,ep=board_mount(d.elef,78.5,30,57)
    nano,np=board_mount(d.elef,-78.5,18,45)
    return clean(unite(core,*esp,*nano)),core,ep,np

d=Design()
old=clean(body(d)); new,core,pcb,nano=revised_body(d)
x0,y0,x1,y1=pcb
# Preserve all original mechanical geometry, and prove that differences only occupy the PCB well.
assert BRepCheck_Analyzer(new).IsValid()
assert all(abs(x-y)<1e-6 for x,y in zip(bounds(old),bounds(new))), (bounds(old),bounds(new))
assert prop(cut(core,new))[0]<1e-6
allowed=box(x0-3,x1+4,y0-3,y1+2,6.99,25)
nx0,ny0,nx1,ny1=nano
allowed_n=box(nx0-3,nx1+4,ny0-3,ny1+2,6.99,25)
added=cut(new,old); removed=cut(old,new)
assert abs(prop(added)[0]-common_volume(added,allowed)-common_volume(added,allowed_n))<1e-5
assert abs(prop(removed)[0]-common_volume(removed,allowed))<1e-5
# Nominal inverted board (bare edges; components below, pins above).
board=box(x0,x1,y0,y1,MOUNT_Z,MOUNT_Z+PCB_T)
wroom=box(x0+6,x0+24,y0+4,y0+27,MOUNT_Z-4.5,MOUNT_Z)
usb=box(x0+10,x0+20,y1-9,y1+1.3,MOUNT_Z-5.6,MOUNT_Z)
# Header housings and nominal jumper envelope upwards, just clear of the PCB edges.
headers=[box(a,a+2.6,y0+5,y1-7,MOUNT_Z+PCB_T,MOUNT_Z+PCB_T+15)
         for a in (x0+1.8,x1-4.4)]
pcb_items=[('ESP32_PCB',board),('ESP32_WROOM',wroom),('ESP32_USB',usb),('ESP32_HeaderL',headers[0]),('ESP32_HeaderR',headers[1])]
# Nano USB faces the front of the case. The existing lid remains unchanged; to access
# Nano USB remove the cover first or verify a cable can exit an existing opening.
nano_board=box(nx0,nx1,ny0,ny1,MOUNT_Z,MOUNT_Z+PCB_T)
nano_chips=box(nx0+4,nx1-4,ny0+9,ny1-3,MOUNT_Z-4.0,MOUNT_Z)
nano_usb=box(nx0+5,nx1-5,ny0-1.3,ny0+9,MOUNT_Z-5.6,MOUNT_Z)
nano_headers=[box(a,a+2.6,ny0+5,ny1-5,MOUNT_Z+PCB_T,MOUNT_Z+PCB_T+15) for a in (nx0+1.8,nx1-4.4)]
pcb_items.extend([('Nano_PCB',nano_board),('Nano_chips',nano_chips),('Nano_USB',nano_usb),('Nano_HeaderL',nano_headers[0]),('Nano_HeaderR',nano_headers[1])])
for n,s in pcb_items:
    v=common_volume(new,s);print('PCB check',n,v,flush=True);assert v<1e-6,(n,v)

# Full assemblies: check new replacement base against original and Lite tray/cover
# for every 0.5 degree position. Compare to unchanged original base; new clashes must be absent.
b.init(d); original_shapes=b.shapes.copy()
audit={}
for label in ['B','B_Lite']:
    b.shapes=original_shapes.copy()
    if label=='B_Lite':
        b.shapes['02_Tray']=lite.tray(d); b.shapes['07_Lid']=lite.cover(d)
    b.shapes['01_Base']=new
    lidshape=b.shapes['07_Lid']
    for n,s in pcb_items:
        v=common_volume(lidshape,s);print('Cover check',label,n,v,flush=True)
        assert v<1e-6,(label,n,v)
    issues=[]
    for i in range(41):
        a=i*.5
        assembly=b.one(d,a,esp=False,book=False)
        # Full mechanical check with new base, plus nominal PCB against moving parts.
        for n,(s,c) in assembly.items():
            if n=='01_Base':continue
            v=common_volume(new,s)
            if v>1e-4:issues.append((a,n,round(v,6)))
            for pname,ps in pcb_items:
                v2=common_volume(ps,s)
                if v2>1e-4:issues.append((a,n,pname,round(v2,6)))
        if issues:break
    print(label,'motion checks',issues,flush=True);assert not issues,issues
    audit[label]=dict(angles_checked=41,step_deg=.5,new_base_collisions=0)

p=printable('01_Base',new)
stl(p,OUT/'01_Base_SnapFit.stl')
# STL watertightness and triangle validation.
data=(OUT/'01_Base_SnapFit.stl').read_bytes()
n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+50*n
edges=collections.Counter()
for i in range(n):
    pts=[tuple(round(v,5) for v in struct.unpack_from('<3f',data,84+i*50+12+j*12)) for j in range(3)]
    assert len(set(pts))==3
    for a,c in zip(pts,pts[1:]+pts[:1]):edges[tuple(sorted((a,c)))]+=1
assert set(edges.values())=={2},collections.Counter(edges.values())
step({'01_Base_SnapFit':(p,'blue')},OUT/'01_Base_SnapFit.step')
result=dict(replaces='01_Base.stl',original_bounds_mm=list(bounds(printable('01_Base',old))),new_bounds_mm=list(bounds(p)),mechanical_geometry_unchanged=True,watertight_stl=True,triangles=n,pcb_nominal_dimensions_mm={"ESP32":[30,57,PCB_T],"Nano":[18,45,PCB_T]},pcb_clearance_each_side_mm=SIDE_CLEAR,pcb_top_clearance_mm=TOP_CLEAR,under_board_clearance_mm=MOUNT_Z-7,assembly_motion_checks=audit,physical_fit_and_snap_strength_tested=False)
(OUT/'01_Base_Validation.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2),flush=True)
