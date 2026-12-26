"""Folio B. Millimetres. Front = -Y, module pitch along +X.
Only the stock positional servo with its supplied single horn & centre screw,
existing controller/wiring and filament are needed. Nominal geometry, measure first.
"""
from math import *
DEFAULT=dict(depth=210.,height=297.,thickness=30.,pivot_forward=27.,pivot_z=66.,
             rocker=46.,horn=10.,link=60.,servo_y=52.,servo_z=100.,
             throw=20.,body_length=23.,body_height=12.2,ear=2.5,seat_distance=15.,
             blade_width=6.,blade_thickness=2.,hub_diameter=8.,servo_fit=.30,blade_fit=.25,fit=.25)
def rect(a,b,c,d): return [(a,b),(c,b),(c,d),(a,d)]
def bevel(a,b,c,d,r=2):
    return [(a+r,b),(c-r,b),(c,b+r),(c,d-r),(c-r,d),(a+r,d),(a,d-r),(a,b+r)]
def hole(y,z,d): return (y,z,d/2)
def capsule(l,r):
    return [(c+r*cos(radians(a+i*10)),r*sin(radians(a+i*10))) for c,a in [(l,-90),(0,90)] for i in range(19)]
class Design:
 def __init__(self,**kw):
    self.p={**DEFAULT,**kw}
    for k,v in self.p.items():setattr(self,k,v)
    D,H,T=self.depth,self.height,self.thickness
    if not (130<=D<=210 and 185<=H<=315 and 10<=T<=32 and 15<=self.throw<=20):raise ValueError('Rev B book or angle out of range')
    self.A=A=(T+3)/2+4
    self.w=A-4;self.B=A+.9;self.dx=A-20.5
    self.x0=-A-18.5;self.x1=A+65.5;self.pitch=self.x1-self.x0
    self.y0=-104;self.y1=142
    # Shorter books get integral ledges. Foot, stop reach and module key datums are unchanged.
    self.f=self.pivot_forward-D/2-1;self.b=self.pivot_forward+D/2+1
    self.start=min(-83,self.f-4);self.end=max(137,self.b+4)
    if self.start < -84 or self.end>137:raise ValueError('Revise fences and stops')
    self.h=self.pivot_z+9
    self.s=self.servo_y+5.5
    self.xseat=self.dx+35.3+self.seat_distance
    self.l=self.s-self.body_length/2;self.r=self.s+self.body_length/2
    self.Y1=self.l-self.servo_fit;self.Y2=self.r+self.servo_fit
    self.floor=self.servo_z-self.body_height/2
    self.joins=(-94.,132.);self.locks=(-52.,19.)
    self.elef=31+self.dx
    for i in range(101):self.solve(self.throw*i/100)
 def solve(self,deg):
    a=radians(deg); R=self.rocker;r=self.horn;L=self.link
    y=-R*sin(a);z=self.pivot_z+R*cos(a);dy=y-self.servo_y;dz=z-self.servo_z
    d=hypot(dy,dz); c=(d*d+r*r-L*L)/(2*d*r)
    if abs(c)>=1:raise ValueError('Link cannot close at '+str(deg))
    phi=atan2(-dy,dz)-acos(c);u=self.servo_y-r*sin(phi);v=self.servo_z+r*cos(phi)
    beta=atan2(v-z,u-y)
    if cos(phi-beta)<.22 or cos(a-beta)<.3:raise ValueError('Near toggle or crossed link')
    ratio=r*cos(phi-beta)/(R*cos(a-beta))
    return y,z,u,v,degrees(phi),degrees(beta),ratio
