"""Folio B Lite. Direct replacements for 02 and 07 at default B geometry.
Run in an empty working directory with Source on the import path. Python 3.14 + cadquery-ocp-novtk 8.0.1.1.0."""
import build as b
from build import *
from plates import plate
def tray(d):
    A=d.A;w=d.w;Z=d.pivot_z;h=d.h
    # full-depth pivot land, stop ribs, two edge beams and a central book rail
    slots=[]
    for l,r in [(-79,-66),(-62,-10),(10,54),(58,101),(105,117),(121,133)]:
        for a,u in [(-16.3,-2.1),(2.1,16.3)]:
            slots.append(bevel(a,l,u,r,1.8))
    beam=prism('Z',Z-9,h,rect(-A,d.start,A,d.end),slots)
    pcs=[cut(beam,bearing(-A-1,A+1,0,Z,5.3)),
         box(-w,w,-81.8,-79,h,h+60),box(-w,w,133,135.8,h,h+34)]
    def outline(loop):return [(i,h+j) for i,j in loop]
    rail=outline([(-81.8,0),(135.8,0),(135.8,109),(129.8,115),(-46,115),(-81.8,64)])
    for drive in (False,True):
        # 45 degree roofs and a wide web around the pin. No windows next to the rod travel.
        windows=[outline([(-75,12),(-70,7),(-22,7),(-15,14),(-15,79),(-43,107),(-45,107),(-75,64)])]
        foot=49 if drive else 7
        windows.append(outline([(11,foot+5),(16,foot),(61,foot),(66,foot+5),(66,81),(40,107),(37,107),(11,81)]))
        windows.append(outline([(74,13),(80,7),(123,7),(129,13),(129,81),(103,107),(100,107),(74,81)]))
        l,r=(w,w+2.1) if drive else (-w-2.1,-w)
        side=prism('X',l,r,rail,windows)
        if drive:
            pad=prism('X',r,A,outline([(-11,0),(10,0),(10,42),(4,48),(-5,48),(-11,42)]))
            side=cut(unite(side,pad),bearing(w-1,A+1,0,Z+d.rocker,3.3))
        pcs.append(side)
    return clean(unite(*pcs))
def cover(d):
    # roof on build plate. Keep matching lands at recesses, SG90 clamp, rocker and PCB.
    low=-84; high=139; top=131.2; roof=129.8;t=1.30
    shape=[(22,low),(68,low),(75,low+7),(75,high-5),(70,high),(22,high)]
    hollow=[(20,low+t),(67.45,low+t),(75-t,low+7.55),(75-t,high-5.55),(69.45,high-t),(20,high-t)]
    shell=cut(prism('Z',7,top,shape),prism('Z',5,roof,hollow),box(26,68,136,141,5,32))
    # fastening pads tapered towards roof to avoid floating islands
    for y in d.locks:
        shell=unite(shell,prism('Y',y-6.8,y+6.8,[(72,7),(74,7),(74,30),(72,28)]))
        shell=cut(shell,box(71,76,y-3.3,y+3.3,16.7,21.3))
    # paired group of narrow swept cooling slots
    for i in range(8):
        for g in [-64,70]:
            y=g+6.2*i; lo=35;hi=81+i*4.35
            def vent(p,z):return y+p+.15*(z-lo),z
            path=[vent(0,lo+1.5),vent(1.5,lo),vent(2,lo),vent(3.5,lo+1.5),vent(3.5,hi-1.5),vent(2,hi),vent(1.5,hi),vent(0,hi-1.5)]
            shell=cut(shell,prism('X',72,77,path))
    # Through-roof vents over the electronics and forward bay, away from the link.
    for k in range(6):
        for y in (-71,74):
            v=y+k*6.5
            shell=cut(shell,prism('Z',129,132,[(31,v+1),(32,v),(64,v+4),(65,v+5),(65,v+6.6),(64,v+7.6),(32,v+3.6),(31,v+2.6)]))
    pieces=[shell,box(32.1,34.5,-26,15,88,roof),box(33.8,38,-6,-4,88,roof)]
    # servo seat and board stops
    for y in (d.l+3,d.r-5.5):
        pieces.append(box(55.5,64,y,y+2.5,d.servo_z+d.body_height/2+.35,roof))
    pieces.append(box(58,60,d.l+4,d.r-4,d.servo_z+d.body_height/2+.35,roof))
    for x in (37.5,51):
        pieces.append(box(x,x+2.6,115,121,16.1,roof))
    return clean(unite(*pieces))
def setup():
    d=Design();init(d)
    b.shapes['02_Tray']=tray(d); b.shapes['07_Lid']=cover(d)
    colors.update(blue='292F36',ice='DFE3DF',slate='818B92',amber='353A40',book='EA693B',paper='FFF4DF')
    return d
if __name__=='__main__':
    d=setup()
    for f in ('Check','Print','Plates','CAD'):Path(f).mkdir(exist_ok=True)
    with open('Check/Parts.csv','w',newline='') as f:
        w=csv.writer(f);w.writerow('id printX printY printZ cm3 cx cy cz Ixx_mm2'.split())
        for key,s in b.shapes.items():
            t=printable(key,s);size=bounds(t)[3:];v,x,y,z,I=prop(s);w.writerow([key,*size,v/1000,x,y,z,I/v])
            if key[:2] in ('02','07'):
                print(key,size,v/1000);stl(t,'Print/'+key+'_Lite.stl')
    plate('B_Tray_Lite',[('02',107,18)])
    plate('B_Lid_Lite',[('07',101,16)])
    if 'full' in sys.argv:
        step(one(d,0,True,False),'CAD/Folio_B_Lite.step')
        step(one(d,20,True,True),'CAD/Folio_B_Lite_20.step')
        validate_assembly(d)
        with open('Check/MotionCheck.csv','w') as f:
            f.write('tray_deg,positive_volume_pairs\n')
            for i in range(41):
                a=i/2;res=fit(d,a);print('Stroke',a,res)
                assert not res,(a,res)
                f.write(f'{a},{len(res)}\n')
            res=clashes(several(d,[20,0]));assert not res,res
            f.write('Tilted adjacent to vertical,0\n')
