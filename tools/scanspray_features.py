"""Fixture-specific section checks in mm. Input registration: scanspray_compare.py.
No scaling, nominal-size constraint, or filling of missing angular sectors.
"""
import argparse
import json
from pathlib import Path

import igl
import numpy as np
from scipy.optimize import least_squares
from ultra_holdout import observations
from fusion_curve import digest


def fit(u, w):
    a = np.column_stack([np.ones(len(w)), u])
    return least_squares(lambda p: a@p-w, np.linalg.lstsq(a,w,rcond=None)[0],
                         loss='soft_l1', f_scale=.04).x


def ring(xy):
    # Equal weight per occupied 10 degree sector, robust radial residuals.
    center = np.zeros(2)
    for _ in range(3):
        x,y = (xy-center).T
        idx = np.floor(np.arctan2(y,x)*18/np.pi).astype(int) % 36
        sectors, counts = np.unique(idx, return_counts=True)
        result = dict(n=len(xy), sectors=len(sectors), diameter=None)
        if len(sectors) < 24:
            return result
        r = np.hypot(x,y)
        polar = np.array([np.median(r[idx==i]) for i in sectors])
        angles = np.radians(10*sectors+5)
        pts = center + polar[:,None]*np.c_[np.cos(angles),np.sin(angles)]
        def residual(p):
            return np.linalg.norm(pts-p[:2],axis=1)-p[2]
        solution = least_squares(residual, [*center,np.median(r)], loss='soft_l1', f_scale=.05).x
        center = solution[:2]
    result.update(center=center.tolist(), diameter=2*solution[2],
                  p90_radial=np.quantile(abs(residual(solution)),.9))
    return result


def holes(v):
    result = []
    for cx,cy in [(-50.3,2.4),(91.6,-2.4)]:
        p = v - [cx,cy,0]
        p = p[np.hypot(*p[:,:2].T)<6]
        r = np.hypot(*p[:,:2].T)
        top = (r>3)&(p[:,2]>50)&(p[:,2]<51.2)
        if top.sum()<50:
            raise ValueError('missing top surface')
        a,b,c = fit(p[top,:2],p[top,2])
        depth = a+b*p[:,0]+c*p[:,1]-p[:,2]
        rows = []
        for lo,hi in [(.1,.2),(.2,.35),(.35,.5),(.5,.8),(.8,1.2),(1.2,2),(2,4)]:
            selected = (depth>=lo)&(depth<hi)&(r<2.8)
            row = ring(p[selected,:2])
            if row['diameter'] is not None:
                x,y = row['center']
                row['center'] = [x+cx,y+cy,a+b*x+c*y]
            rows.append(dict(depth=[lo,hi],**row))
        result.append(rows)
    return [dict(left=l,right=r,spacing=(np.linalg.norm(np.subtract(l['center'],r['center']))
                 if 'center' in l and 'center' in r else None)) for l,r in zip(*result)]


def profile(u,v):
    # t points along the ideal chamfer, s normal to it (both scaled by sqrt(2)).
    t,s = u-v,u+v
    grid = np.arange(-16,17)/10
    med = np.array([np.median(s[abs(t-i)<.05]) if np.any(abs(t-i)<.05) else np.nan for i in grid])
    ix = (abs(grid)<=.4)&np.isfinite(med)
    if ix.sum()<7 or not np.isfinite(med[[8,16,24]]).all():
        raise ValueError('insufficient chamfer coverage')
    slope = np.polyfit(grid[ix],med[ix],1)[0]
    return dict(angle=np.degrees(np.arctan2(1-slope,1+slope)), middle=med[16],
                bow=((med[8]+med[24])/2-med[16])/np.sqrt(2),
                profile=[float(x) if np.isfinite(x) else None for x in med])


def sides(v):
    widths, edges = [], {-1:[],1:[]}
    for mid in range(-55,60,10):
        x,y,h = v[abs(v[:,0]-mid)<5].T
        t = (y+.034*x)/np.hypot(1,.034)
        u = x-mid
        top = (abs(t)<10)&(h>50.2)&(h<51.2)
        if top.sum()<100:
            continue
        a,b,c = fit(np.c_[u,t][top],h[top])
        depth = a+b*u+c*t-h
        pair = []
        for sn in [-1,1]:
            side = (abs(sn*t-12.5)<.65)&(depth>2)&(depth<9)
            if side.sum()<100 or np.ptp(depth[side])<4:
                continue
            d,e,g = fit(np.c_[u,depth-5][side],sn*t[side])
            pair.append(d)
            dist = d+e*u+g*(depth-5)-sn*t
            cut = (dist>-.35)&(depth>-.35)&(depth<2)&(dist<2)
            edges[sn].append(np.array([dist[cut],depth[cut]]))
        if len(pair)==2:
            widths.append([mid,sum(pair)])
    if len(widths)<3:
        raise ValueError('too few opposing surfaces')
    x,w = np.array(widths).T
    return dict(widths=widths, median_width=np.median(w), width_range=np.ptp(w),
                trend_per_100=np.polyfit(x,w,1)[0]*100,
                edges=[profile(*np.hstack(group)) for group in edges.values()])


def inspect(v):
    v = v[(v[:,2]>35)&(abs(v[:,1])<20)]
    return dict(holes=holes(v), **sides(v))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('registration',type=Path)
    parser.add_argument('inputs',type=Path,nargs='+')
    args = parser.parse_args()
    q = json.loads(args.registration.read_text())
    for path in args.inputs:
        key = digest(path)
        if path.suffix=='.ply':
            v,_ = igl.read_triangle_mesh(str(path))
            v = (v*[1,-1,-1]-q['asc_origin'])@q['asc_basis']
        else:
            if path.suffix=='.raptor-derv' and key==q['derived_sha256']:
                v = np.vstack([p for _,p in observations(path,0)])
            elif path.suffix=='.obj' and key in [m['sha256'] for m in q['meshes']]:
                v,_ = igl.read_triangle_mesh(str(path))
            else:
                raise ValueError('unknown registration')
            v = v@q['world_rotation']+q['world_translation']
        print(json.dumps(dict(name=path.name,sha256=key,**inspect(v)),allow_nan=False),flush=True)
