#!/usr/bin/env python3
"""Derive wheel-aligned REP-103 frame for the SolidWorks export; print xacro numbers."""
import numpy as np
from math import *
def rpy_m(r,p,y):
    cr,sr,cp,sp,cy,sy=cos(r),sin(r),cos(p),sin(p),cos(y),sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def m_rpy(R):
    p=asin(-R[2,0]); r=atan2(R[2,1],R[2,2]); y=atan2(R[1,0],R[0,0]); return np.array([r,p,y])
Rj=rpy_m(3.1416,0,3.1416); ax=np.array([0.89898,-0.43776,0.014348]); ax/=np.linalg.norm(ax)
jl=np.array([0.38223,-0.093311,-0.2521]); jr=np.array([0.71656,0.069489,-0.24677])
y=Rj@ax; z=np.array([0,0,1.]); z-= (z@y)*y; z/=np.linalg.norm(z); x=np.cross(y,z); B=np.vstack([x,y,z]); mid=(jl+jr)/2
print('B=\n',B.round(6)); print('chassis_cad in base_link: xyz',(-B@mid).round(5),'rpy',m_rpy(B).round(6))
Rw=B@Rj; print('wheel mesh rpy in aligned wheel frame',m_rpy(Rw).round(6))
print('jl_b',(B@(jl-mid)).round(5),'jr_b',(B@(jr-mid)).round(5))
for n,c,I in [('L',np.array([-0.0081893,0.0039869,-0.0001298]),np.array([[1.6151E-05,-3.1258E-06,1.0176E-07],[-3.1258E-06,1.1255E-05,-5.0992E-08],[1.0176E-07,-5.0992E-08,9.7402E-06]]))]:
    print('wheel L COM in base axes',(Rw@c).round(5)); print('I rot',(Rw@I@Rw.T).round(9))
