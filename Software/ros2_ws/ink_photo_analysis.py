#!/usr/bin/env python3
"""Offline paper-registered ink measurements. Does not generate motion commands.

Requires known paper fiducials, not alignment fitted to the ink itself.
Uses already available NumPy/Pillow; no OpenCV installation required.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image


def homography(source_px, paper_mm):
    src, dst = np.asarray(source_px, float), np.asarray(paper_mm, float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 2 or len(src) < 4:
        raise ValueError('At least four paired image/paper fiducials required')
    if not np.isfinite(src).all() or not np.isfinite(dst).all():
        raise ValueError('Nonfinite fiducials')
    def normalize(p):
        center = p.mean(axis=0)
        radius = np.mean(np.linalg.norm(p-center, axis=1))
        if radius < 1e-8:
            raise ValueError('Degenerate fiducials')
        scale = math.sqrt(2)/radius
        t = np.array([[scale,0,-scale*center[0]],[0,scale,-scale*center[1]],[0,0,1]])
        return (p-center)*scale, t
    a, ts = normalize(src)
    b, td = normalize(dst)
    design = []
    for (x,y),(u,v) in zip(a,b):
        design.extend([[-x,-y,-1,0,0,0,x*u,y*u,u],
                       [0,0,0,-x,-y,-1,x*v,y*v,v]])
    design = np.array(design)
    if np.linalg.matrix_rank(design) < 8:
        raise ValueError('Fiducials are collinear or otherwise degenerate')
    _,_,vt = np.linalg.svd(design, full_matrices=True)
    h = np.linalg.inv(td) @ vt[-1].reshape(3,3) @ ts
    if abs(np.linalg.det(h)) < 1e-15 or abs(h[2,2]) < 1e-15:
        raise ValueError('Singular homography')
    return h/h[2,2]


def project(h, points):
    q = np.c_[np.asarray(points,float), np.ones(len(points))] @ h.T
    if np.any(np.abs(q[:,2]) < 1e-10):
        raise ValueError('Fiducial projection at infinity')
    return q[:,:2]/q[:,2:]


def rectify(image, h, width_mm, height_mm, ppm):
    if not all(math.isfinite(v) and v > 0 for v in (width_mm,height_mm,ppm)):
        raise ValueError('Paper dimensions and pixels/mm must be positive')
    if width_mm*height_mm*ppm*ppm > 25_000_000:
        raise ValueError('Requested paper raster too large')
    inverse = np.linalg.inv(h) @ np.diag([1/ppm,1/ppm,1])
    inverse /= inverse[2,2]
    coefficients = tuple(inverse.flatten()[:8])
    perspective = getattr(getattr(Image, 'Transform', Image), 'PERSPECTIVE')
    bilinear = getattr(getattr(Image, 'Resampling', Image), 'BILINEAR')
    return image.convert('RGB').transform((round(width_mm*ppm),round(height_mm*ppm)),
             perspective, coefficients, bilinear, fillcolor='white')


def ink_mask(image, threshold=110):
    rgb = np.asarray(image.convert('RGB'), float)
    # Discard coloured red grid lines. Shadows and dark stains still require
    # reviewing mask.png; this is not a claim of automatic perfect extraction.
    red = (rgb[:,:,0] > rgb[:,:,1]*1.2+10) & (rgb[:,:,0] > rgb[:,:,2]*1.2+10)
    gray = rgb @ np.array([.299,.587,.114])
    return (gray < threshold) & ~red


def cross_section(mask, point_mm, tangent, ppm, radius_mm=8, sample_mm=.1):
    tangent = np.asarray(tangent,float)
    norm = np.linalg.norm(tangent)
    if norm < 1e-8:
        return {'valid':False,'reason':'zero tangent'}
    normal = np.array([-tangent[1],tangent[0]])/norm
    offsets = np.arange(-radius_mm,radius_mm+sample_mm/2,sample_mm)
    locations = (np.asarray(point_mm)[None,:]+offsets[:,None]*normal)*ppm
    pixels = np.rint(locations).astype(int)
    valid = ((pixels[:,0]>=0)&(pixels[:,0]<mask.shape[1])&
             (pixels[:,1]>=0)&(pixels[:,1]<mask.shape[0]))
    hits = np.zeros(len(offsets),bool)
    hits[valid]=mask[pixels[valid,1],pixels[valid,0]]
    starts=np.flatnonzero(hits & ~np.r_[False,hits[:-1]])
    ends=np.flatnonzero(hits & ~np.r_[hits[1:],False])
    if not len(starts):
        return {'valid':False,'reason':'no ink on normal'}
    runs=list(zip(starts,ends))
    lo,hi=min(runs,key=lambda pair: abs((offsets[pair[0]]+offsets[pair[1]])/2))
    center=(offsets[lo]+offsets[hi])/2
    if abs(center)>3 or lo==0 or hi==len(offsets)-1 or not valid[lo:hi+1].all():
        return {'valid':False,'reason':'ink too far away or clipped'}
    return {'valid':len(runs)==1,'reason':'ok' if len(runs)==1 else 'ambiguous multiple ink runs',
            'normal_offset_mm':float(center),'width_mm':float(offsets[hi]-offsets[lo]+sample_mm),
            'normal_x':float(normal[0]),'normal_y':float(normal[1])}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--photo',required=True)
    parser.add_argument('--calibration',required=True,help='JSON: image_points_px, paper_points_mm, paper_size_mm, canvas_center_on_paper_mm')
    parser.add_argument('--csv',required=True,help='Original RL waypoint CSV')
    parser.add_argument('--output',required=True)
    parser.add_argument('--pixels-per-mm',type=float,default=8)
    parser.add_argument('--black-threshold',type=int,default=110)
    parser.add_argument('--target-mask',help='Optional clean target mask already registered on identical paper raster')
    args=parser.parse_args()
    config=json.loads(Path(args.calibration).read_text(encoding='utf-8-sig'))
    h=homography(config['image_points_px'],config['paper_points_mm'])
    with Image.open(args.photo) as image:
        paper=rectify(image,h,*config['paper_size_mm'],args.pixels_per_mm)
    mask=ink_mask(paper,args.black_threshold)
    out=Path(args.output); out.mkdir(parents=True,exist_ok=True)
    paper.save(out/'rectified.png'); Image.fromarray(np.uint8(mask)*255).save(out/'mask.png')
    rows=list(csv.DictReader(Path(args.csv).open(encoding='utf-8-sig',newline='')))
    cx,cy=config['canvas_center_on_paper_mm']
    center=config.get('source_canvas_center_mm',34.56)
    results=[]
    for stroke in dict.fromkeys(r['stroke'] for r in rows):
        group=[r for r in rows if r['stroke']==stroke]
        points=[np.array([float(r['x_mm'])-center+cx,float(r['y_mm'])-center+cy]) for r in group]
        for i,(r,p) in enumerate(zip(group,points)):
            tangent=points[min(i+1,len(points)-1)]-points[max(0,i-1)]
            m=cross_section(mask,p,tangent,args.pixels_per_mm)
            # Endpoint/turn observations are useful to inspect, but not safe
            # to interpret as a brush-centre displacement for calibration.
            if i==0 or i==len(points)-1:
                m.update(valid=False,reason='endpoint footprint')
            elif np.linalg.norm(points[i]-points[i-1])>1e-8 and np.linalg.norm(points[i+1]-points[i])>1e-8:
                a=(points[i]-points[i-1]); b=(points[i+1]-points[i])
                if np.dot(a,b)/(np.linalg.norm(a)*np.linalg.norm(b))<math.cos(math.radians(30)):
                    m.update(valid=False,reason='sharp corner')
            results.append(dict(stroke=stroke,step=r['step'],depth_mm=-float(r['z_mm']),
                                paper_x_mm=p[0],paper_y_mm=p[1],**m))
    fields=['stroke','step','depth_mm','paper_x_mm','paper_y_mm','valid','reason',
            'normal_offset_mm','width_mm','normal_x','normal_y']
    with (out/'cross_sections.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields); writer.writeheader(); writer.writerows(results)
    residual=np.linalg.norm(project(h,config['image_points_px'])-np.asarray(config['paper_points_mm']),axis=1)
    report={'photo':str(Path(args.photo).resolve()),'calibration':config,
            'fiducial_fit_rms_mm':float(np.sqrt(np.mean(residual**2))),
            'fiducial_note':'Four-point exact fit is not independent accuracy validation; paper must be planar and grid dimensions known.',
            'valid_cross_sections':sum(bool(r['valid']) for r in results),'total_cross_sections':len(results),
            'limitations':['Mask needs visual review for shadows/red-grid remnants.',
                           'Cross-sections are observations, not automatically safe robot corrections.',
                           'Normal offsets relative to reference handle path are not necessarily errors: the simulation may intentionally include brush lag.',
                           'Photo identity, paper placement and actual depth mode must be recorded separately.']}
    if args.target_mask:
        with Image.open(args.target_mask) as target:
            if target.size!=paper.size:
                raise ValueError('Target must already be paper-registered at identical dimensions; no automatic stretch')
            target=np.asarray(target.convert('L'))>127
        union=np.logical_or(target,mask).sum(); intersection=np.logical_and(target,mask).sum()
        report['iou']=float(intersection/union) if union else None
        report['target_mask_convention']='white pixels are ink; no ink-based affine fit performed'
    (out/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
