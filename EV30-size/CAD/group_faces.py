"""Turn the manifold triangulation into planar boundary loops without moving vertices."""
import json
from collections import defaultdict, deque
from itertools import product
from pathlib import Path

import numpy as np


def edges(loop):
    return zip(loop, loop[1:] + loop[:1])


def newell(vertices, loop):
    points = vertices[loop]
    return np.cross(points - points[0], np.roll(points, -1, axis=0) - points[0]).sum(axis=0)


def loops_of(boundary):
    after = {}
    incoming = set()
    for a, b in boundary:
        if a in after or b in incoming or a == b:
            return []
        after[a] = b
        incoming.add(b)
    if set(after) != incoming:
        return []
    loops = []
    while after:
        start = next(iter(after))
        loop = [start]
        end = after.pop(start)
        while end != start:
            if end not in after:
                return []
            loop.append(end)
            end = after.pop(end)
        if len(loop) < 3:
            return []
        loops.append(loop)
    return loops


def point_inside(point, poly):
    x, y = point
    x1, y1 = poly.T
    x2, y2 = np.roll(poly, -1, axis=0).T
    crossings = (y1 > y) != (y2 > y)
    xs = x1[crossings] + (y-y1[crossings])*(x2[crossings]-x1[crossings])/(y2[crossings]-y1[crossings])
    return np.count_nonzero(xs>x) % 2 == 1


def distinct_loop_segments(poly, others):
    # The input primitives form an embedded triangle surface. Check proper segment
    # crossings as well to validate each boundary after projection to 2-D.
    p, q = others
    e = q-p
    for i, a in enumerate(poly):
        b = poly[(i+1) % len(poly)]
        d = b-a
        a1 = d[0]*(p[:,1]-a[1]) - d[1]*(p[:,0]-a[0])
        a2 = d[0]*(q[:,1]-a[1]) - d[1]*(q[:,0]-a[0])
        b1 = e[:,0]*(a[1]-p[:,1]) - e[:,1]*(a[0]-p[:,0])
        b2 = e[:,0]*(b[1]-p[:,1]) - e[:,1]*(b[0]-p[:,0])
        if np.any((a1*a2 < -1e-15) & (b1*b2 < -1e-15)):
            return False
    return True


def safety_checks(verts, loops, normal, expected_area):
    if not loops:
        return []
    signed = [np.dot(newell(verts, loop), normal)/2 for loop in loops]
    outer_pos = [i for i, v in enumerate(signed) if v>0]
    if len(outer_pos) != 1:
        return []
    idx = outer_pos[0]
    if any(abs(a)<1e-11 for a in signed) or not np.isclose(sum(signed),expected_area,atol=5e-6,rtol=1e-7):
        return []
    ordered = [loops[idx]] + loops[:idx] + loops[idx+1:]
    dims = [i for i in range(3) if i!=np.argmax(np.abs(normal))]
    xy = [verts[loop][:,dims] for loop in ordered]
    starts = np.concatenate(xy,axis=0)
    ends = np.concatenate([np.roll(loop,-1,axis=0) for loop in xy],axis=0)
    for i, pol in enumerate(xy):
        if i and not point_inside(pol[0],xy[0]):
            return []
        if i and any(point_inside(pol[0],other) for j,other in enumerate(xy) if j>0 and j!=i):
            return []
        if not distinct_loop_segments(pol,(starts,ends)):
            return []
    return ordered


def group(part):
    verts = np.asarray(part['vertices'],dtype=float)
    tris = part['triangles']
    a,b,c = verts[tris].transpose(1,0,2)
    double_normal = np.cross(b-a,c-a)
    area = np.linalg.norm(double_normal,axis=1)*.5
    normals = double_normal/(area[:,None]*2)
    incidence = defaultdict(list)
    for i,t in enumerate(tris):
        for s,e in edges(t):
            incidence[min(s,e),max(s,e)].append((i,s,e))
    adjacent = [[] for _ in tris]
    for incident in incidence.values():
        u,v=incident
        assert u[1:]==v[1:][::-1]
        adjacent[u[0]].append(v[0])
        adjacent[v[0]].append(u[0])
    unused = set(range(len(tris)))
    output = []
    fallback = 0
    max_err = 0.0
    for start in np.argsort(-area):
        if start not in unused:
            continue
        unused.remove(start)
        n=normals[start]
        origin=a[start]
        patch={start}
        pending=deque([start])
        while pending:
            current=pending.popleft()
            for neighbor in adjacent[current]:
                if neighbor not in unused or float(n@normals[neighbor])<1-1e-10:
                    continue
                dist=np.abs((verts[tris[neighbor]]-origin)@n).max()
                if dist>1e-6:
                    continue
                max_err=max(max_err,float(dist))
                unused.remove(neighbor)
                patch.add(neighbor)
                pending.append(neighbor)
        if len(patch)==1:
            output.append({'loops':[tris[start]]})
            continue
        unique = {}
        for j in sorted(patch):
            for s,e in edges(tris[j]):
                if (e,s) in unique:
                    del unique[e,s]
                else:
                    unique[s,e]=None
        loops=safety_checks(verts,loops_of(unique),n,area[list(patch)].sum())
        if loops:
            output.append({'loops':loops})
        else:
            fallback+=len(patch)
            output.extend({'loops':[tris[j]]} for j in sorted(patch))
    boundaries=defaultdict(list)
    volume=0
    for face in output:
        for loop in face['loops']:
            volume+= float(np.dot(verts[loop[0]],newell(verts,loop)))/6
            for s,e in edges(loop):
                boundaries[min(s,e),max(s,e)].append((s,e))
    for incid in boundaries.values():
        assert len(incid)==2 and incid[0]==incid[1][::-1], incid
    true_volume = np.einsum('ij,ij->i',a,double_normal).sum()/6
    assert np.isclose(volume,true_volume,rtol=1e-8), (volume,true_volume)
    close_pairs=0
    min_sep=float('inf')
    for start in range(0,len(verts),64):
        batch=verts[start:start+64]
        dists=np.linalg.norm(batch[:,None,:]-verts[None,:,:],axis=2)
        dists[np.arange(len(batch)), np.arange(start,start+len(batch))]=np.inf
        min_sep=min(min_sep,dists.min())
        close_pairs+=np.count_nonzero(dists<.01)
    assert not close_pairs
    print(part['name'],len(tris),'->',len(output),'faces with holes',sum(len(f['loops'])>1 for f in output),
          'triangles from fallback',fallback,'plane err',max_err,'minimum vertex spacing',min_sep,'volume',volume)
    # Remove unused vertices when internal triangulation samples disappear.
    used=sorted({v for face in output for loop in face['loops'] for v in loop})
    remap={old:new for new,old in enumerate(used)}
    return {'name':part['name'],'vertices':verts[used].tolist(),'faces':[
        {'loops':[[remap[v] for v in loop] for loop in face['loops']]} for face in output]}


if __name__=='__main__':
    base=Path(__file__).resolve().parent
    source=json.loads((base/'parts.json').read_text())
    result={'units':source['units'],'parts':[group(p) for p in source['parts']]}
    (base/'planar.json').write_text(json.dumps(result,separators=(',',':'),allow_nan=False))
