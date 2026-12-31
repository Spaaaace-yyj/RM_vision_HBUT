#!/usr/bin/env python3
"""Orthographic +X z-buffer render of the new_armor OBJ meshes (no MuJoCo needed)."""
import numpy as np, cv2, pathlib
D=pathlib.Path('/tmp/meshcheck')
# view: u=y, v=z, depth=x (frontmost = max x). 0.1 mm/px -> 1410 x 1410 region [-70.5,70.5] x [-65,75]
RES=0.1
u0,u1,v0,v1=-72,72,-65,76
W=int((u1-u0)/RES); H=int((v1-v0)/RES)
zbuf=np.full((H,W),-1e9,np.float32)
img=np.full((H,W,3),235,np.uint8)
def load_obj(path):
    V=[];F=[]
    for l in open(path):
        if l.startswith('v '): V.append([float(x)*1000 for x in l.split()[1:4]])
        elif l.startswith('f '): F.append([int(x.split('/')[0])-1 for x in l.split()[1:4]])
    return np.array(V),np.array(F)
def project(V):
    u=((V[:,1]-u0)/RES).astype(np.float32)
    v=((v1-V[:,2])/RES).astype(np.float32)  # image y down
    return u,v,V[:,0]
def raster(V,F,color,zbuf,img):
    u,v,d=project(V)
    for a,b,c in F:
        uu=np.array([u[a],u[b],u[c]]); vv=np.array([v[a],v[b],v[c]]); dd=np.array([d[a],d[b],d[c]])
        x0=max(int(np.floor(uu.min())),0); x1=min(int(np.ceil(uu.max())),W-1)
        y0=max(int(np.floor(vv.min())),0); y1=min(int(np.ceil(vv.max())),H-1)
        if x1<x0 or y1<y0: continue
        xs=np.arange(x0,x1+1); ys=np.arange(y0,y1+1)
        gx,gy=np.meshgrid(xs,ys)
        den=(vv[1]-vv[2])*(uu[0]-uu[2])+(uu[2]-uu[1])*(vv[0]-vv[2])
        if abs(den)<1e-9: continue
        w0=((vv[1]-vv[2])*(gx-uu[2])+(uu[2]-uu[1])*(gy-vv[2]))/den
        w1=((vv[2]-vv[0])*(gx-uu[2])+(uu[0]-uu[2])*(gy-vv[2]))/den
        w2=1-w0-w1
        m=(w0>=-1e-4)&(w1>=-1e-4)&(w2>=-1e-4)
        if not m.any(): continue
        dep=w0*dd[0]+w1*dd[1]+w2*dd[2]
        sub=zbuf[y0:y1+1,x0:x1+1]; subimg=img[y0:y1+1,x0:x1+1]
        upd=m&(dep>sub+1e-5)
        sub[upd]=dep[upd]; subimg[upd]=color
# housing, screen, leds (draw order irrelevant with z-buffer)
Vh,Fh=load_obj(D/'new_armor_housing.obj'); raster(Vh,Fh,(70,70,75),zbuf,img)
Vs,Fs=load_obj(D/'new_armor_screen.obj'); raster(Vs,Fs,(8,8,10),zbuf,img)
Vl,Fl=load_obj(D/'new_armor_leds_1.obj')
# Draw LEDs into the same z-buffer with a unique color (BGR 0,0,255 = red); only
# fragments in front of the current scene survive -> visible part of the LEDs.
raster(Vl,Fl,(0,0,255),zbuf,img)
vis=(img[:,:,0]==0)&(img[:,:,1]==0)&(img[:,:,2]==255)
ys,xs=np.where(vis)
print("LED visible pixels",vis.sum())
uu=xs*RES+u0; vv=v1-ys*RES
print("visible LED bbox (mm): y %.2f..%.2f (%.2f mm), z %.2f..%.2f (%.2f mm)"%(uu.min(),uu.max(),uu.max()-uu.min(),vv.min(),vv.max(),vv.max()-vv.min()))
# note this includes all LED region (ring+digit); ring outer edges define max
# also compute ring-only expected envelope
print("expected ring LED base envelope: 112.40 x 99.60 mm")
# save crop/resized
cv2.imwrite('/tmp/meshcheck/zbuffer_front.png',cv2.resize(img,(W//2,H//2),interpolation=cv2.INTER_AREA))
# also render with a color LED red for visual
Vh2,Fh2=Vh,Fh
