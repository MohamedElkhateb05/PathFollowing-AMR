#!/usr/bin/env python3
"""Audit the SolidWorks URDF export: STL units, envelopes, wheel geometry."""
import sys, struct, numpy as np, os
from math import *
def load_stl(p):
    d=open(p,'rb').read()
    if d[:5]==b'solid' and b'facet' in d[:300]:
        v=[list(map(float,l.split()[1:4])) for l in d.decode().splitlines() if l.strip().startswith('vertex')]
        return np.array(v)
    n=struct.unpack('<I',d[80:84])[0]
    a=np.frombuffer(d[84:84+n*50],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]))
    return a['v'].reshape(-1,3).astype(float)
def rpy(r,p,y):
    cr,sr,cp,sp,cy,sy=cos(r),sin(r),cos(p),sin(p),cos(y),sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
m=sys.argv[1]
C=load_stl(f'{m}/chassis.STL'); L=load_stl(f'{m}/left_wheel.STL'); R=load_stl(f'{m}/right_wheel.STL')
for n,a in [('chassis',C),('left',L),('right',R)]:
    print(n,len(a)//3,'tris  min',a.min(0).round(4),'max',a.max(0).round(4),'ext',(a.max(0)-a.min(0)).round(4))
Rj=rpy(3.1416,0,3.1416)
jl=np.array([0.38223,-0.093311,-0.2521]); jr=np.array([0.71656,0.069489,-0.24677])
ax=np.array([0.89898,-0.43776,0.014348])
Lw=L@Rj.T+jl; Rw=R@Rj.T+jr
axp=Rj@ax; print('axis in chassis frame',axp.round(5),'norm',np.linalg.norm(ax))
print('joint distance',np.linalg.norm(jr-jl).round(4),'delta',(jr-jl).round(4))
# wheel radius: distance from axis line through joint
for n,W,j in [('L',Lw,jl),('R',Rw,jr)]:
    d=W-j; t=d@axp; rad=np.linalg.norm(d-np.outer(t,axp),axis=1)
    print(n,'radius max',rad.max().round(4),'axial span',t.min().round(4),t.max().round(4), 'lowest z',W[:,2].min().round(4))
# build wheel-aligned frame: y = axis (pointing left?), z = up (chassis frame z?), x = forward
allp=np.vstack([C,Lw,Rw])
print('assembly min',allp.min(0).round(4),'max',allp.max(0).round(4))
# guess up: perpendicular to axis, roughly direction from lowest wheel contact to chassis centroid
y=axp/np.linalg.norm(axp)
# ground plane: fit through lowest points; use z of chassis frame projected perpendicular to axis
for up_guess in [np.array([0,0,1.]),np.array([0,1.,0]),np.array([1.,0,0])]:
    z=up_guess-(up_guess@y)*y
    if np.linalg.norm(z)<0.2: continue
    z/=np.linalg.norm(z); x=np.cross(y,z)
    P=allp@np.vstack([x,y,z]).T
    print('up',up_guess,'-> x ext',np.ptp(P[:,0]).round(4),'y(width) ext',np.ptp(P[:,1]).round(4),'z ext',np.ptp(P[:,2]).round(4))
# ---- wheel-aligned frame with up = chassis +z projected ⟂ axis
z=np.array([0,0,1.]); z=z-(z@y)*y; z/=np.linalg.norm(z); x=np.cross(y,z)
B=np.vstack([x,y,z])
mid=(jl+jr)/2
def tf(P): return (P-mid)@B.T
Cw,Lw2,Rw2=tf(C),tf(Lw),tf(Rw)
print('--- wheel-aligned frame (origin=axle midpoint, y=axis, z=up)')
for n,a in [('chassis',Cw),('left',Lw2),('right',Rw2)]:
    print(n,'min',a.min(0).round(4),'max',a.max(0).round(4))
print('joint L',tf(jl[None])[0].round(4),'R',tf(jr[None])[0].round(4))
# tire band: points with radius>0.028
for n,W,j in [('L',Lw,jl),('R',Rw,jr)]:
    d=W-j; rad=np.linalg.norm(d-np.outer(d@axp,axp),axis=1); T=tf(W[rad>0.029])
    print(n,'tire y range',T[:,1].min().round(4),T[:,1].max().round(4),'tire z min',T[:,2].min().round(4))
# chassis bottom points (support contacts)
zmin=Cw[:,2].min(); low=Cw[Cw[:,2]<zmin+0.003]
print('chassis lowest z',zmin.round(4),'n',len(low),'xy centroid',low[:,:2].mean(0).round(4),'x range',low[:,0].min().round(3),low[:,0].max().round(3),'y range',low[:,1].min().round(3),low[:,1].max().round(3))
# histogram of chassis width by x slices
for xs in np.linspace(Cw[:,0].min(),Cw[:,0].max(),9):
    s=Cw[np.abs(Cw[:,0]-xs)<0.02]
    if len(s): print(f'x={xs:+.3f} y[{s[:,1].min():+.3f},{s[:,1].max():+.3f}] z[{s[:,2].min():+.3f},{s[:,2].max():+.3f}]')
com=tf(np.array([[0.508367739717217,0.0700493104757773,-0.15660868466255]]))[0]; print('chassis COM wheel-frame',com.round(4))
np.save('B.npy',np.vstack([B,mid]))
