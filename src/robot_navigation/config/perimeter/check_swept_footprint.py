#!/usr/bin/env python3
"""Swept-footprint check of a path against arena_map_new.pgm/.yaml (occupied AND unknown = obstacle).
Usage:
  python3 check_swept_footprint.py                       # checks the 4 waypoints + in-place pivots
  python3 check_swept_footprint.py plan.yaml             # checks a nav_msgs/Path saved with:
                                                         #   ros2 topic echo /plan --once > plan.yaml
"""
import sys, re, numpy as np
from PIL import Image
MAP='/home/aditya/smart_cleaning_ws/maps/arena_map_new.pgm'; RES=0.02; OX,OY=-1.341,0.085
HL,HW=0.25+0.02,0.15+0.02                      # footprint + footprint_padding
im=np.array(Image.open(MAP)); H,W=im.shape
r,c=np.nonzero(im!=254)
OBS=np.column_stack([OX+(c+.5)*RES, OY+(H-1-r+.5)*RES]); CELL_R=RES*2**.5/2
def clear(x,y,th):
    d=OBS-[x,y]; cs,sn=np.cos(th),np.sin(th)
    lx=d[:,0]*cs+d[:,1]*sn; ly=-d[:,0]*sn+d[:,1]*cs
    qx,qy=np.abs(lx)-HL,np.abs(ly)-HW
    return (np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0)).min()-CELL_R
if len(sys.argv)>1:
    t=open(sys.argv[1]).read()
    xs=re.findall(r'position:\s*x:\s*([-\d.e]+)\s*y:\s*([-\d.e]+)',t)
    zw=re.findall(r'orientation:\s*x:\s*[-\d.e]+\s*y:\s*[-\d.e]+\s*z:\s*([-\d.e]+)\s*w:\s*([-\d.e]+)',t)
    poses=[(float(a),float(b),2*np.arctan2(float(z),float(w))) for (a,b),(z,w) in zip(xs,zw)]
else:
    Q=np.array([[-0.849,1.563],[-0.661,0.564],[0.292,0.696],[0.105,1.681]]); poses=[]
    for i in range(4):
        p,q=Q[i],Q[(i+1)%4]; th=np.arctan2(*(q-p)[::-1]); k=int(np.linalg.norm(q-p)/0.01)+1
        poses+=[(p[0]+(q[0]-p[0])*s,p[1]+(q[1]-p[1])*s,th) for s in np.linspace(0,1,k)]
        th0=np.arctan2(*(p-Q[i-1])[::-1]); d=(th-th0+np.pi)%(2*np.pi)-np.pi
        poses+=[(p[0],p[1],th0+d*s) for s in np.linspace(0,1,max(2,int(abs(d)/np.radians(1))+1))]
v=np.array([clear(*p) for p in poses])
print(f'{len(poses)} poses | min footprint-to-obstacle clearance = {v.min()*100:.1f} cm | collisions = {(v<=0).sum()}')
print('PASS' if (v>0.03).all() else 'FAIL (clearance below 3 cm or collision)')
