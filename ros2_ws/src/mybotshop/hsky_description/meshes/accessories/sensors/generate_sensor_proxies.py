#!/usr/bin/env python3
"""Original parametric sensor housing proxies; no vendor mesh inputs.
Dependencies: numpy, trimesh. Design dimensions in mm; export scales match HSKY.
"""
from pathlib import Path
import json
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
N = 144
TH = np.arange(N) * (2*np.pi/N)
D = np.column_stack((np.cos(TH), np.sin(TH)))


def rounded_rect(w, h, r):
    """Radial samples of a rounded rectangle centered at (0,0)."""
    low=np.zeros(N); high=np.full(N, np.hypot(w/2,h/2)+1)
    for _ in range(52):
        mid=(low+high)/2
        q=np.abs(D*mid[:,None])-np.array([w/2-r,h/2-r])
        sdf=np.linalg.norm(np.maximum(q,0),axis=1)+np.minimum(np.max(q,axis=1),0)-r
        low=np.where(sdf<=0,mid,low); high=np.where(sdf>0,mid,high)
    return D*((low+high)/2)[:,None]


def circle(r):
    return D*r


def rear_hood(profile, depth, halfwidth=8):
    """Generic rear cable envelope: union in radial space with an attached rectangle.
    The rectangle extends inward to x=-12 mm and overlaps the housing.
    """
    radial=np.linalg.norm(profile,axis=1)
    dx,dy=D.T
    with np.errstate(divide='ignore',invalid='ignore'):
        entry=np.where(dx<0, -12/dx,np.inf)
        exit_x=np.where(dx<0,-depth/dx,-np.inf)
        exit_y=np.where(np.abs(dy)>1e-12,halfwidth/np.abs(dy),np.inf)
    exit=np.minimum(exit_x,exit_y)
    # Only extend directions in which the rectangle intersects the housing.
    radial=np.where((entry<=radial)&(exit>=entry),np.maximum(radial,exit),radial)
    return D*radial[:,None]


def loft(sections):
    verts=np.concatenate([np.column_stack((xy,np.full(N,z))) for z,xy in sections])
    faces=[]
    for i in range(len(sections)-1):
        for j in range(N):
            a=i*N+j; b=i*N+(j+1)%N; c=(i+1)*N+j; d=(i+1)*N+(j+1)%N
            faces.extend(((a,b,d),(a,d,c)))
    bottom=len(verts); top=bottom+1
    verts=np.vstack([verts,[0,0,sections[0][0]],[0,0,sections[-1][0]]])
    k=(len(sections)-1)*N
    for j in range(N):
        faces.extend(((bottom,(j+1)%N,j),(top,k+j,k+(j+1)%N)))
    mesh=trimesh.Trimesh(verts,np.asarray(faces),process=True)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume>0
    return mesh


def hokuyo(cable=False):
    # Published housing envelope 50 x 50 x 70, optical region 28.7 high.
    # Section widths, fillets, shoulders and cable hood are original approximations.
    specs=[(0,40,2.0),(1.2,42.4,2.8),(3,46,3.0),(5,50,3.0),
           (7,50,3.0),(17,50,3.0),(19,50,3.0),(31,50,3.0),
           (34,48,3.0),(35,46,3.0)]
    sections=[]
    for z,w,r in specs:
        xy=rounded_rect(w,w,r)
        if cable and z in (5,7,17,19):
            xy=rear_hood(xy,39.3 if z in (7,17) else w/2)
        sections.append((z,xy))
    sections += [(36,circle(22.7)),(38,circle(22)),(62.5,circle(22)),
                 (63.7,circle(23.5)),(65,circle(24.4)),(68.5,circle(24.4)),(70,circle(23.2))]
    return loft(sections)


def phidgets():
    # Enclosure dimensions, not bare PCB. Upper face z=0 as in existing mesh.
    w,h,t=37.846,38.989,13.380
    sections=[]
    for z,delta,r in [(-t,1.3,3.1),(-t+0.9,0,3.5),(-7.3,0,3.5),
                       (-7.05,-0.45,3.3),(-6.75,-0.45,3.3),(-6.5,0,3.5),
                       (-1.0,0,3.5),(0, -1.5,3.0)]:
        # Beveled base and cover, subtle recessed perimeter seam.
        inset=abs(delta)
        sections.append((z,rounded_rect(w-inset,h-inset,r)))
    return loft(sections)


def main():
    entries = [
        ('hokuyo-ust-10lx.stl', hokuyo(), 0.1, 10.0),
        ('phidget_spatial_precision_mot0110.stl', phidgets(), 1.0, 1.0),
    ]
    report={}
    for path,mm,export_scale,mm_per_unit in entries:
        dst=ROOT/path; dst.parent.mkdir(exist_ok=True,parents=True)
        mesh=mm.copy(); mesh.apply_scale(export_scale); mesh.export(dst)
        # Reload binary STL to check the actual delivered artifact, not only memory.
        chk=trimesh.load_mesh(dst,process=True)
        assert chk.is_watertight and chk.is_winding_consistent and chk.volume>0
        assert len(chk.split())==1
        assert np.isfinite(chk.vertices).all() and (chk.area_faces>0).all()
        assert np.allclose(chk.bounds*mm_per_unit,mm.bounds,atol=1e-4)
        report[path]={'triangles':len(chk.faces),'watertight':bool(chk.is_watertight),
                      'winding_consistent':bool(chk.is_winding_consistent),'components':1,
                      'bounds_mm':np.round(chk.bounds*mm_per_unit,5).tolist(),
                      'extents_mm':np.round(chk.extents*mm_per_unit,5).tolist(),
                      'mm_per_stl_unit':mm_per_unit}
    assert np.allclose(entries[0][1].extents,[50,50,70],atol=1e-4)
    assert np.allclose(entries[1][1].extents,[37.846,38.989,13.380],atol=1e-4)
    (ROOT/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__': main()
