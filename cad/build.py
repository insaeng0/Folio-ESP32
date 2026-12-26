"""Python 3.14 + cadquery-ocp-novtk==8.0.1.1.0. Run from a new output directory.
python /path/to/Shelf/build.py [parameter_overrides.json]"""
from geometry import *
import os,sys,json,csv,struct,itertools
from pathlib import Path
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax2,gp_Ax1,gp_Vec,gp_Trsf,gp_Circ
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace,BRepBuilderAPI_MakeEdge,BRepBuilderAPI_MakeWire,BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common,BRepAlgoAPI_Cut,BRepAlgoAPI_Fuse
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.XCAFDoc import XCAFDoc_DocumentTool,XCAFDoc_ColorType
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString as ES
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color,Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
colors=dict(slate='303f50',blue='206478',ice='e4e8e4',amber='ff9439',steel='9aa9b4',black='202934',pcb='137060',servo='2853b6',book='ed7142',mint='4fbcad',paper='fff5da')
def prism(axis,lo,hi,outer,cuts=(),flat=False):
    if flat: axis,lo,hi='Z',0,hi-lo
    def xyz(a,b,c):return {'X':(c,a,b),'Y':(a,c,b),'Z':(a,b,c)}[axis]
    direct=xyz(0,0,1)
    def wire(loop):
        if isinstance(loop,tuple):
            a,b,r=loop;cir=gp_Circ(gp_Ax2(gp_Pnt(*xyz(a,b,lo)),gp_Dir(*direct)),r)
            return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(cir).Edge()).Wire()
        poly=BRepBuilderAPI_MakePolygon()
        sign=sum(a*d-b*c for (a,b),(c,d) in zip(loop,loop[1:]+loop[:1]))
        for a,b in (loop if (sign>0)!=(axis=='Y') else loop[::-1]):poly.Add(gp_Pnt(*xyz(a,b,lo)))
        poly.Close();return poly.Wire()
    face=BRepBuilderAPI_MakeFace(wire(outer),True)
    for cut in cuts:
        w=wire(cut); w.Reverse();face.Add(w)
    s=BRepPrimAPI_MakePrism(face.Face(),gp_Vec(*xyz(0,0,hi-lo))).Shape()
    if not BRepCheck_Analyzer(s).IsValid():raise ValueError((axis,lo,outer,cuts))
    return s
def prop(s):
    m=GProp_GProps();BRepGProp.VolumeProperties_s(s,m)
    return (m.Mass(),*m.CentreOfMass().Coord(),m.MatrixOfInertia().Value(1,1))
def bounds(s):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b,False,False);return b.CornerMin().Coord()+b.CornerMax().Coord()
def move(s,angle=0,xyz=(0,0,0)):
    tr=gp_Trsf();tr.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,0)),radians(angle))
    tr.SetTranslationPart(gp_Vec(*xyz));return BRepBuilderAPI_Transform(s,tr,True).Shape()
def stl(s,path):
    BRepMesh_IncrementalMesh(s,.024,False,.12,True)
    w=StlAPI_Writer();w.ASCIIMode=False;assert w.Write(s,str(path))
def step(objects,path):
    doc=TDocStd_Document(ES('MDTV-XCAF'));tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());ct=XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    root=tool.NewShape();TDataStd_Name.Set_s(root,ES('FOLIO'))
    total=0
    for n,(s,c) in objects.items():
        label=tool.AddShape(s,False);TDataStd_Name.Set_s(label,ES(n))
        ct.SetColor(label,Quantity_Color(*(i/255 for i in bytes.fromhex(colors[c])),Quantity_TOC_sRGB),XCAFDoc_ColorType.XCAFDoc_ColorGen)
        node=tool.AddComponent(root,label,TopLoc_Location());TDataStd_Name.Set_s(node,ES(n))
        total+=prop(s)[0]
    tool.UpdateAssemblies();w=STEPCAFControl_Writer();assert w.Transfer(doc);w.Write(str(path))
    reader=STEPControl_Reader();reader.ReadFile(str(path));reader.TransferRoots();out=reader.OneShape()
    ex=TopExp_Explorer(out,TopAbs_SOLID);n=0
    while ex.More():
        n+=1;assert BRepCheck_Analyzer(ex.Current()).IsValid();ex.Next()
    assert n==len(objects) and abs(prop(out)[0]-total)<.1,(n,len(objects),total,prop(out))
    print('STEP OK',path,n,flush=True)
def box(x1,x2,y1,y2,z1,z2):return prism('X',x1,x2,rect(y1,z1,y2,z2))
def clashes(ob):
    b={n:bounds(s) for n,(s,c) in ob.items()};issues=[]
    for i,j in itertools.combinations(ob,2):
        if any(min(b[i][k+3],b[j][k+3])-max(b[i][k],b[j][k])<1e-5 for k in range(3)):continue
        op=BRepAlgoAPI_Common(ob[i][0],ob[j][0]);assert op.IsDone()
        v=prop(op.Shape())[0]
        if v>1e-4:issues.append((i,j,round(v,4)))
    return issues
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
def unite(*parts):
    s=parts[0]
    for t in parts[1:]:
        op=BRepAlgoAPI_Fuse(s,t);assert op.IsDone();s=op.Shape()
    return s
def cut(s,*tools):
    for t in tools:
        op=BRepAlgoAPI_Cut(s,t);assert op.IsDone();s=op.Shape()
    return s
def clean(s):
    u=ShapeUpgrade_UnifySameDomain(s,True,True,False);u.Build();s=u.Shape()
    ex=TopExp_Explorer(s,TopAbs_SOLID);assert ex.More()
    obj=ex.Current();ex.Next()
    assert not ex.More() and BRepCheck_Analyzer(obj).IsValid()
    return obj
def turn(s,axis,a):
    t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(*axis)),radians(a))
    return BRepBuilderAPI_Transform(s,t,True).Shape()
def keyhole(y,z,r):
    # Round bearing with 45 degree self supporting crown
    return [(y+r*cos(radians(t)),z+r*sin(radians(t))) for t in range(135,406,5)]+[(y,z+r*sqrt(2))]
def shaftprofile(y,z,r):
    # printable chord on underside, ~25 deg of overhang at the edges
    return [(y+r*cos(radians(a)),z+r*sin(radians(a))) for a in range(-55,236,5)]
def bearing(x1,x2,y,z,r):return prism('X',x1,x2,keyhole(y,z,r))
def saddle(d):
    # Vertical slide: both flanges are trapped between front and rear rails.
    m=d.xseat;fl=d.floor;left=d.Y1;right=d.Y2
    x1=m-d.ear-d.servo_fit-4.0;x2=m+d.servo_fit+4.0
    y1=d.l-7;y2=d.r+7
    bits=[box(x1,x2,y1,y2,7,fl)]
    for x in [x1,m+d.servo_fit]:
        for lo,hi in [(y1,left),(right,y2)]:
            bits.append(box(x,x+4,lo,hi,fl,d.servo_z+7))
    return unite(*bits)
def body(d):
    Z=d.pivot_z;B=d.B;A=d.A;dx=d.dx
    deck=prism('Z',0,7,bevel(d.x0,d.y0,d.x1,d.y1,3),
      [rect(x-3-d.fit,y-5-d.fit,x+3+d.fit,y+5+d.fit) for x in (d.x0+7.5,d.x1-7.5) for y in d.joins])
    # Side guards are part of the chassis; slot at A admits the rocker boss from above.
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
    # Open rectangular parking well for the ESP, USB toward the rear; no screws.
    m=d.elef
    bits.extend([box(m-2.8,m-.55,79,136,7,18),box(m+30.55,m+32.8,79,136,7,18),
       box(m-2.8,m+32.8,78,79.5,7,18),box(m+7,m+23,80,134,7,14)])
    for x in (m-2.8,m+24):bits.append(box(x,x+8.8,134.55,136.8,7,18))
    # rear wiring channels with no strain on the servo cable
    for y in (46,70):bits.append(box(dx+68,dx+70,y,y+4,7,25))
    return unite(*bits)
def basket(d):
    A=d.A;Z=d.pivot_z;w=d.w;h=d.h;f=d.f;b=d.b
    u=h+min(137,d.height*.56)
    # Continuous channel floor, deep spine stop and open top.
    pieces=[box(-A,A,d.start,d.end,Z-9,h),
            box(-w,w,d.start,f,h,h+60),box(-w,w,b,d.end,h,h+34)]
    # The diamond openings end at 45 degrees to avoid long unsupported bridges.
    side=[(d.start,h),(d.end,h),(d.end,u-6),(d.end-6,u),(d.start+38,u),(d.start,h+68)]
    voids=[]
    for y,half in [(-40,25),(40,26),(101,24)]:
        mid=h+57
        if y-half>=f+3 and y+half<=b-3 and mid+half+12<u-6:
            voids.append([(y-half,mid-11),(y,mid-11-half),(y+half,mid-11),(y+half,mid+11),(y,mid+11+half),(y-half,mid+11)])
    for x in (-A,w):
        pieces.append(prism('X',x,x+4,side,voids+([keyhole(0,Z+d.rocker,3.3)] if x>0 else [])))
    return cut(unite(*pieces),bearing(-A-1,A+1,0,Z,5.3))
def axle(d):
    B=d.B;Z=d.pivot_z
    pin=prism('X',-B-15,B+5.55,shaftprofile(0,Z,5))
    head=prism('X',B+5.55,B+8.55,bevel(-7.2,Z-5*sin(radians(55)),7.2,Z+7.4,1.6))
    return cut(unite(pin,head),box(-B-10.5,-B-6.5,-1.8,1.8,Z-6,Z+7))
def keeper(d):
    x=-d.B-8.5;z=d.pivot_z
    return prism('Y',-1.5,1.5,[(x-1.25,z-8),(x+1.25,z-8),(x+1.75,z-5),(x+1.75,z+5.25),(x+2.1,z+5.25),(x+2.1,z+9),(x-4,z+9),(x-4,z+5.25),(x-1.75,z+5.25),(x-1.75,z-5)])
def rod(d):
    x=d.dx
    return unite(prism('X',x+27,x+31.6,capsule(d.link,6.0),[hole(d.link,0,6.1)]),
           prism('X',x+20.9,x+27,hole(0,0,11)),prism('X',x+17.0,x+20.9,hole(0,0,6)))
def shoe(d,width=None):
    # Front face at 32.1, horn sits at 35.3, retaining lands wrap the blade.
    # Fit against the circular hub centres the adapter. The slot is open at its tip.
    w=(width or d.blade_width)/2+d.blade_fit
    x=d.dx;v=d.horn;end=max(15.5,v+5)
    outer=bevel(-6.7,-6.7,6.7,end,2)
    s=prism('X',x+32.1,x+35.1+d.blade_thickness+.2,outer,[hole(0,0,6)])
    s=cut(s,prism('X',x+35.1,x+40,hole(0,0,d.hub_diameter+.5)),box(x+35.1,x+40,-w,w,0,end+1))
    return unite(s,prism('X',x+26.85,x+32.1,hole(0,v,5.6)))
def lid(d):
    x=d.dx
    outer=box(x+22,x+75,-84,139,128,131.2)
    wall=prism('X',x+72,x+75,rect(-84,7,139,128),
        [rect(y-3.3,16.7,y+3.3,21.3) for y in d.locks]+[bevel(y,38,y+3.5,87,1.2) for y in (-70,-61,-52,-43,-34,84,93,102,111,120)])
    # Inverted print: every projecting rib grows straight up from the roof.
    rear=prism('Y',136.9,139,[(x+22,7),(x+26,7),(x+26,32),(x+68,32),(x+68,7),(x+72,7),(x+72,128),(x+22,128)])
    return unite(outer,wall,box(x+22,x+72,-84,-81,7,128),rear,
      box(x+32.1,x+35.6,-26,15,88,128),
      box(x+55.5,x+64,d.l+3,d.r-3,d.servo_z+d.body_height/2+.35,128),
      box(x+37.5,x+41,115,121,16.1,128),box(x+51,x+54.5,115,121,16.1,128))
def bolt(d):
    x=d.dx
    return prism('Z',17,21,[(x+55,-2),(x+57,-3),(x+75.4,-3),(x+75.4,-6),(x+79,-6),(x+79,6),(x+75.4,6),(x+75.4,3),(x+57,3),(x+55,2)])
def bridge():
    return prism('Y',-5,5,[(-10.5,1),(-4.5,1),(-4.5,7),(4.5,7),(4.5,1),(10.5,1),(10.5,10),(8.5,12),(-8.5,12),(-10.5,10)])
def make(d):
    return {n:clean(fn(d)) for n,fn in [('01_Base',body),('02_Tray',basket),('03_Axle',axle),('04_AxleKey',keeper),('05_Link',rod),('06_HornShoe',shoe),('07_Lid',lid),('08_Latch',bolt),('09_Join',lambda d:bridge())]}
def one(d,a,esp=True,book=True):
    o={};Z=d.pivot_z;dx=d.dx
    def add(k,s,c='steel'):o[k]=s,c
    def tilt(s):
        t=radians(a);return move(s,a,(0,Z*sin(t),Z*(1-cos(t))))
    for k,c in [('01_Base','blue'),('02_Tray','ice'),('03_Axle','amber'),('04_AxleKey','amber'),('07_Lid','slate')]:
        add(k,tilt(shapes[k]) if k=='02_Tray' else shapes[k],c)
    for j,y in enumerate(d.locks):add('08_Latch'+str(j),move(shapes['08_Latch'],0,(0,y,0)),'amber')
    y,z,u,v,phi,beta,_=d.solve(a)
    add('05_Link',move(shapes['05_Link'],beta,(0,y,z)),'amber')
    sy,sz=d.servo_y,d.servo_z
    def rotor(s):return move(s,phi,(0,sy,sz))
    add('06_HornShoe',rotor(shapes['06_HornShoe']),'blue')
    m=d.xseat;h=d.body_height/2;l=d.l;r=d.r
    add('SG90',box(m-7,m+16,l,r,sz-h,sz+h),'servo')
    for i,(l1,r1) in enumerate([(l-4.7,l),(r,r+4.7)]):
        add('Ear'+str(i),prism('X',m-d.ear,m,rect(l1,sz-h,r1,sz+h),[hole((l1+r1)/2,sz,2.1)]),'servo')
    add('Gearcase',prism('X',m-11,m-7,hole(sy,sz,11.8)),'servo')
    x=dx+35.3
    add('Spline',prism('X',x+d.blade_thickness,m-11,hole(sy,sz,5)),'black')
    hub=prism('X',x,x+d.blade_thickness,hole(0,0,d.hub_diameter))
    horn=unite(hub,box(x,x+d.blade_thickness,-d.blade_width/2,d.blade_width/2,0,13.5))
    add('StockHorn',rotor(clean(horn)),'ice')
    add('StockScrewHead',prism('X',x-1.8,x,hole(sy,sz,4.6)))
    if book:
        l=d.pivot_forward-d.depth/2;r=l+d.depth;t=d.thickness/2;h=d.h;H=d.height
        add('Book_pages',tilt(box(-t+.7,t-.7,l+1,r,h,h+H)),'paper')
        add('Book_cover',tilt(prism('Z',h,h+H,[(-t,l),(t,l),(t,r),(t-.7,r),(t-.7,l+1),(-t+.7,l+1),(-t+.7,r),(-t,r)])),'book')
    if esp:
        m=d.elef
        add('ESP32_ref',box(m,m+30,80,134,14,15.6),'pcb')
        add('WROOM',box(m+6,m+24,83,106,15.6,19),'steel')
        add('USB',box(m+10,m+20,127,136,15.6,19.6))
    return o
def several(d,angles,books=True):
    out={}
    for i,a in enumerate(angles):
        m=one(d,a,i==0,books)
        if i:
            for j,y in enumerate(d.joins):m['09_Join'+str(j)]=(move(shapes['09_Join'],0,(d.x0,y,0)),'amber')
        for n,(s,c) in m.items():out['M%d_'%(i+1)+n]=(move(s,0,(d.pitch*i,0,0)),'mint' if c=='book' and i%2 else c)
    return out
def init(d):
    global shapes
    shapes=make(d)
def fit(d,deg):
    geo=one(d,deg)
    return clashes(geo)
def stand_test(d):
    # Same ear guides, real left thrust face and a spare pair of through gauges
    x=d.dx;z=d.pivot_z;sy=d.servo_y;l=d.l;r=d.r
    b=box(x+18,x+57,l-9,r+9,d.floor-5,d.floor-.8)
    j=cut(saddle(d),box(x,x+80,0,100,0,d.floor-4))
    fence=box(x+21.4,x+26.5,l-7,r+7,d.floor-2,d.servo_z+21)
    return clean(unite(b,fence,j))
def test_parts(d):
    return {'T1_Servo':stand_test(d),'T2_Bores':prism('X',0,5,bevel(0,0,42,20),[keyhole(10,9,5.3),keyhole(24,9,3.3),rect(31,6.7,37.6,11.3)])}
def printable(n,s):
    if n[:2] in ('05','06'):s=turn(s,(0,1,0),90)
    if n[:2]=='07':s=move(s,180)
    if n[:2] in ('04','09'):s=move(s,90)
    b=bounds(s);return move(s,0,tuple(-v for v in b[:3]))
def validate_assembly(d):
    # Positions correspond to the documented assembly sequence. Wires not modelled.
    o=one(d,10,True,False)
    fixed={n:v for n,v in o.items() if n in ('01_Base','ESP32_ref','WROOM','USB')}
    carried={n:v for n,v in o.items() if n not in fixed and n[:2] not in ('03','04','07','08')}
    stages=[('Vertical basket with link and servo',carried,(0,0,90)),
            ('Insert axle from right',{'03_Axle':o['03_Axle']},(76,0,0)),
            ('Drop left key',{'04_AxleKey':o['04_AxleKey']},(0,0,80)),
            ('Lower lid',{'07_Lid':o['07_Lid']},(0,0,125)),
            ('Push two latches', {n:v for n,v in o.items() if n[:2]=='08'},(30,0,0))]
    with open('Check/Assembly.csv','w') as f:
        f.write('operation,offset_mm,intersections\n')
        for note,group,offset in stages:
            for frac in (1,.7,.45,.25,.12,.05,.02,0):
                shift=tuple(q*frac for q in offset)
                temp={n:(move(s,0,shift),c) for n,(s,c) in group.items()}
                res=cross(fixed,temp)
                print(note,shift,res,flush=True)
                f.write(f'{note},{sum(shift):.3f},{len(res)}\n')
                assert not res,(note,shift,res)
            fixed.update(group)
def cross(a,b):
    bb={n:bounds(s) for n,(s,_) in {**a,**b}.items()};issues=[]
    for i,j in itertools.product(a,b):
        if any(min(bb[i][k+3],bb[j][k+3])-max(bb[i][k],bb[j][k])<1e-5 for k in range(3)):continue
        op=BRepAlgoAPI_Common(a[i][0],b[j][0]);assert op.IsDone()
        v=prop(op.Shape())[0]
        if v>1e-4:issues.append((i,j,round(v,4)))
    return issues
def generate(d):
    for folder in ['CAD','Print','Check','Test']:Path(folder).mkdir(exist_ok=True)
    init(d);rows=[]
    for n,s in {**shapes,**test_parts(d)}.items():
        t=printable(n,s);b=bounds(t)
        sizes=[round(k,3) for k in b[3:]]
        assert max(sizes)<=248
        dst='Test/' if n.startswith('T') else 'Print/'
        stl(t,dst+n+'.stl');m,x,y,z,I=prop(s)
        rows.append([n,*sizes,m/1000,x,y,z,I/m])
    with open('Check/Parts.csv','w',newline='') as f:
        w=csv.writer(f);w.writerow('id printX printY printZ cm3 cx cy cz Ixx_mm2'.split());w.writerows(rows)
    validate_assembly(d)
    with open('Check/MotionCheck.csv','w') as f:
        f.write('tray_deg,positive_volume_pairs\n')
        for i in range(41):
            a=i*d.throw/40;res=fit(d,a);print('Stroke',a,res,flush=True)
            assert not res,(a,res)
            f.write(f'{a},{len(res)}\n')
        res=clashes(several(d,[d.throw,d.throw]));assert not res,res
        f.write('Both fully tilted,0\n')
    for label,angles,books in [('Folio_B2',[d.throw,0],True),('Folio_B1',[0],False),('Folio_B4',[0,d.throw,0,0],True),('Folio_B6',[0,d.throw,0,0,d.throw,0],True)]:
        step(several(d,angles,books),'CAD/'+label+'.step')
    m=one(d,d.throw,False,False)
    step({k:v for k,v in m.items() if k[:2] not in ('07','08')},'CAD/Mechanism_B.step')
if __name__=='__main__':generate(Design(**(json.load(open(sys.argv[1])) if len(sys.argv)>1 else {})))
