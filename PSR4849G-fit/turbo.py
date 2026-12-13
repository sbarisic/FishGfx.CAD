"""Estimated packaging volumes only. Run with build123d and NumPy to create a fresh local STEP."""
from pathlib import Path
import numpy as np
out=Path(__file__).resolve().parent/'generated'

import build123d as b
from collections import defaultdict
groups=defaultdict(list)
def add(s):
 assert s.is_valid and s.volume>0
 groups[group].append(s)
def cyl(r,a,d,h):
 add(b.Solid.make_cylinder(r,h,b.Plane(origin=a,z_dir=d)))
def rod(r,p,q):
 v=np.subtract(q,p);cyl(r,p,v/np.linalg.norm(v),np.linalg.norm(v))
def lathe(center,axis,pr):
 a=np.array(center,dtype=float);d=np.array(axis,dtype=float);d/=np.linalg.norm(d)
 n=np.cross(d,[0,0,1] if abs(d[2])<.9 else [1,0,0]);n/=np.linalg.norm(n)
 wire=b.Wire.make_polygon([tuple(a+x*d+r*n) for x,r in pr],close=True)
 add(b.Solid.revolve(b.Face(wire),360,b.Axis(a,d)))
def loft(circles):
 add(b.Solid.make_loft([b.Wire.make_circle(rad,b.Plane(origin=o,z_dir=axis)) for o,axis,rad in circles]))
# Local +X is downpipe, +Z is the inlet normal. Centerline offset estimated from end views.
x=(1,0,0);y=(0,1,0);z=(0,0,1)
cy=-46;cz=70
def h(profile,dy=0,dz=0): lathe((0,cy+dy,cz+dz),x,profile)
group='Turbine'
lathe((0,0,0),z,[(0,30.2),(0,38.1),(3.75,38.1),(5.9,32.8),(10,32.8),(10,27),(1.6,27),(1.6,30.2)])
loft([((0,0,9),z,32.8),((0,-1,25),z,32),((0,-4,52),(0,-.18,1),30),((0,-14,81),(0,-.5,1),26),((0,-34,105),(0,-1,.6),22)])
h([(-26,0),(-26,45),(-25,53),(-22,59),(-18,62),(-12,64),(-3,65),(8,65),(15,64),(21,61),(25,56),(27,47),(27,0)],7,5)
h([(20,0),(20,47),(27,45),(34,42),(45,39.5),(67,38),(77,38),(77,0)],12,-2)
h([(73,32),(74,38),(78.8,40.5),(80.9,45.08),(85.43,45.08),(85.43,41),(82.9,41),(82.9,32)],12,-2)
# Wastegate bypass and lever
rod(17,(18,cy+43,cz-12),(63,cy+34,cz-8))
rod(9,(47,cy+32,cz+14),(49,cy+56,cz+30))
rod(5,(49,cy+56,cz+30),(48,cy+78,cz+38))
group='Bearing'
h([(-82,0),(-82,36),(-72,36),(-70,31),(-65,30),(-60,28),(-42,28),(-37,33),(-35,42),(-23,42),(-23,0)])
h([(-37,40),(-37,46),(-35,48),(-24,48),(-22,46),(-22,40)])
for sign in [-1,1]:
 cyl(11,(-51.81,cy+sign*21,cz),(0,sign,0),14)
 cyl(7,(-51.81,cy+sign*35,cz),(0,sign,0),9)
cyl(9,(-51.81,cy,cz+25),z,17)
cyl(14,(-51.81,cy,cz-40),z,18)
add(b.Solid.make_box(25,51,6,b.Plane(origin=(-64.31,cy-25.5,cz-42))))
group='Compressor'
h([(-119.71,0),(-119.71,41),(-118,52),(-115,60),(-111,66),(-106,70),(-99,73),(-91,74),(-85,73),(-78,71),(-72,66),(-70,60),(-70,0)],-4,2)
h([(-146.31,34),(-146.31,38.1),(-144,39.1),(-141,39.1),(-140,38.1),(-122,38.1),(-120,42),(-117,44),(-117,34)])
h([(-73,35),(-73,73),(-68,73),(-66,65),(-66,35)])
for deg in range(0,360,60):
 a=np.radians(deg);cyl(5,(-70,cy+67*np.cos(a),cz+67*np.sin(a)),x,10)
# Charge pipe spigot towards the upper compressor quadrant, clocking estimated.
q=np.array([-100,cy-14,cz+52]);d=np.array([0,-.766,.643])
lathe(q,d,[(0,0),(0,29),(25,28),(45,27),(48,29),(51,29),(51,25.4),(65,25.4),(66,26.6),(69,26.6),(70,25.4),(70,22),(46,22),(46,0)])
group='IWG'
# Actuator, mount, rod and fittings, provisional relative to core
ay=cy+93;az=cz+41
lathe((-90,ay,az),x,[(-36,0),(-36,5),(-23,5),(-23,19),(-19,24),(-16,29),(-10,30),(0,30),(0,32),(5,32),(5,30),(15,30),(22,28),(24,24),(24,0)])
rod(4,(-67,ay,az),(48,cy+78,cz+38))
rod(7,(-68,ay,az),(-52,ay-2,az))
rod(7,(-70,cy+42,cz+23),(-70,ay,az))
cyl(9,(-71,ay,az),x,8)
cyl(5,(-97,ay,az+24),z,17)
def assembly():
 return b.Compound(children=[b.Compound(children=ss,label=g) for g,ss in groups.items()],label='PSR4849G provisional packaging only')
if __name__=='__main__':
 out.mkdir(exist_ok=True)
 model=assembly()
 for key,ss in groups.items():
  g=b.Compound(children=ss,label=key)
  print(key,g.bounding_box(),flush=True)
  b.export_stl(g,out/(key+'.stl'),tolerance=.18,angular_tolerance=.18)
 b.export_step(model,out/'PSR4849G-provisional-local.step')
