"""Quality-gated sparse contours and geometric medial paths. No case-ID rules."""
from pathlib import Path
import math,time
import numpy as np,shapely,trimesh
from scipy.spatial import Voronoi,cKDTree
from shapely.affinity import affine_transform
from shapely.geometry import Polygon,LineString,MultiLineString
from geometry_v18 import slice_polygon,contour_paths,choose_paths as baseline_paths
from path_reduction import trim_paths

QUALITY_FLOOR=.981

def feasible_metrics(m,sv):
    return m['coverage']>=max(QUALITY_FLOOR,float(sv['minimum_overall_coverage'])) and m['iou']>=max(QUALITY_FLOOR,float(sv['minimum_overall_iou']),float(sv['minimum_layer_iou'])) and m['overfill']<=float(sv['maximum_overall_overfill_ratio'])

def reduce_endpoints(poly,base_paths,base_metrics,cfg,budget):
    """Bounded quality-checked search; no target/config changes."""
    w=float(cfg['process']['bead_width_mm']);sv=cfg['shape_validation'];res=int(sv['polygon_buffer_resolution'])
    best_paths=base_paths;best_metrics=base_metrics;best_distance=0.;lo=0.;hi=4*w
    attempts=0
    for _ in range(7):
        if budget.seconds and budget.seconds-budget.elapsed<100:break
        budget.check();distance=(lo+hi)/2
        candidate=clean_paths(trim_paths(base_paths,distance));m,_=evaluate(poly,candidate,w,res);attempts+=1
        if feasible_metrics(m,sv) and reachable(candidate,cfg):
            lo=distance;best_paths=candidate;best_metrics=m;best_distance=distance
        else:hi=distance
    return route_paths(best_paths),best_metrics,best_distance,attempts

def medial_paths(poly,w,step_factor=.25,filter_sites=True):
    shape=poly.simplify(w*.001,preserve_topology=True)
    points=np.unique(np.round(shapely.get_coordinates(shapely.segmentize(shape.boundary,w*step_factor)),8),axis=0)
    diagram=Voronoi(points);v=diagram.vertices
    finite=np.asarray([i for i,r in enumerate(diagram.ridge_vertices) if len(r)==2 and min(r)>=0],dtype=int)
    if not len(finite):return []
    ids=np.asarray([diagram.ridge_vertices[i] for i in finite],dtype=int)
    if filter_sites:
        pairs=diagram.ridge_points[finite]
        select=np.linalg.norm(points[pairs[:,0]]-points[pairs[:,1]],axis=1)>=w*.5
        ids=ids[select]
    if not len(ids):return []
    used=np.unique(ids)
    good=np.zeros(len(v),bool)
    inside=shapely.contains_xy(poly,v[used,0],v[used,1])
    considered=used[inside]
    good[considered]=shapely.distance(shapely.points(v[considered]),poly.boundary)>=w/2-w*.0125
    ids=ids[good[ids].all(axis=1)]
    edges=v[ids];edges=edges[np.linalg.norm(edges[:,1]-edges[:,0],axis=1)>1e-7]
    if not len(edges):return []
    network=shapely.line_merge(MultiLineString(list(edges)))
    return [p.simplify(w*.002,preserve_topology=True) for p in shapely.get_parts(network) if p.geom_type=='LineString' and p.length>1e-6]

def evaluate(poly,paths,w,resolution=8):
    if not paths:return {'coverage':0.,'overfill':float('inf'),'iou':0.},Polygon()
    # Buffer polylines before union: avoids expensive noding of nearly duplicate lines.
    dep=shapely.union_all(shapely.buffer(np.asarray(paths,object),w/2,quad_segs=resolution))
    inter=poly.intersection(dep).area
    return {'coverage':inter/poly.area,'overfill':dep.difference(poly).area/poly.area,'iou':inter/poly.union(dep).area},dep

def clean_paths(paths):
    result=[]
    for p in paths:
        # Official loader stores XYZ as float32. Quantize before quality checks
        # and timing so short edges have the same length in both programs.
        q=np.asarray(p.coords,np.float32).astype(float)
        kept=[q[0]]
        for point in q[1:]:
            if np.linalg.norm(point-kept[-1])>.001:kept.append(point)
        q=np.asarray(kept)
        if len(q)>=2:result.append(LineString(q))
    return result

def reachable(paths,cfg):
    if not paths:return False
    a=np.vstack([np.asarray(p.coords)[:-1] for p in paths]);b=np.vstack([np.asarray(p.coords)[1:] for p in paths])
    bases=np.asarray([r['base_xyz_mm'][:2] for r in cfg['robots']],float);radii=np.asarray([r['xy_reach_radius_mm'] for r in cfg['robots']],float)
    ok=(np.linalg.norm(a[:,None,:]-bases[None,:,:],axis=2)<=radii[None,:]-.001)&(np.linalg.norm(b[:,None,:]-bases[None,:,:],axis=2)<=radii[None,:]-.001)
    return bool(ok.any(axis=1).all())

def route_paths(paths):
    """Nearest connected stroke first, with reversal/closed-loop rotation allowed."""
    if not paths:return []
    arrays=[np.asarray(p.coords,float) for p in paths]
    available=np.ones(len(arrays),bool);position=min((p[0] for p in arrays),key=lambda q:(q[0],q[1])).copy();result=[]
    endpoints=np.asarray([[p[0],p[-1]] for p in arrays]);closed=np.asarray([np.array_equal(p[0],p[-1]) for p in arrays])
    for _ in range(len(arrays)):
        d=np.linalg.norm(endpoints-position,axis=2);d[~available]=np.inf
        rotations={}
        for i in np.flatnonzero(available&closed):
            dd=np.linalg.norm(arrays[i][:-1]-position,axis=1);j=int(np.argmin(dd));rotations[i]=j
            d[i,0]=dd[j];d[i,1]=np.inf
        flat=int(np.argmin(d));i,endpoint=divmod(flat,2);p=arrays[i];j=rotations.get(i,0);reverse=endpoint==1
        if np.array_equal(p[0],p[-1]):p=np.vstack([p[j:-1],p[:j+1]])
        elif reverse:p=p[::-1]
        result.append(LineString(p));position=p[-1];available[i]=False
    return result

def track_paths(previous_poly,poly,previous_paths,w):
    """Cheap adjacent-layer similarity proposal; never accepted without shape check."""
    scale=math.sqrt(poly.area/previous_poly.area)
    if not .85<scale<1.15:return None
    old=shapely.get_coordinates(shapely.segmentize(previous_poly.boundary,w*.5))
    new=shapely.get_coordinates(shapely.segmentize(poly.boundary,w*.5))
    if len(old)>4000:old=old[np.linspace(0,len(old)-1,4000).astype(int)]
    if len(new)>6000:new=new[np.linspace(0,len(new)-1,6000).astype(int)]
    c0=np.asarray(previous_poly.centroid.coords)[0];c1=np.asarray(poly.centroid.coords)[0]
    matrix=np.eye(2)*scale;shift=c1-c0*scale
    for _ in range(2):
        current=old@matrix+shift
        # Project onto continuous boundary segments, avoiding sampling bias.
        links=shapely.shortest_line(shapely.points(current),poly.boundary)
        matched=shapely.get_coordinates(links).reshape(-1,2,2)[:,1]
        ca=current.mean(axis=0);cb=matched.mean(axis=0)
        x=current-ca;y=matched-cb
        u,_,vt=np.linalg.svd(x.T@y);rotation=u@vt
        if np.linalg.det(rotation)<0:u[:,-1]*=-1;rotation=u@vt
        factor=float(np.sum((x@rotation)*y)/np.sum(x*x))
        update=cb-ca@rotation*factor
        matrix=matrix@rotation*factor;shift=shift@rotation*factor+update
    current=old@matrix+shift
    links=shapely.shortest_line(shapely.points(current),poly.boundary)
    matched=shapely.get_coordinates(links).reshape(-1,2,2)[:,1]
    residual=matched-current;tree=cKDTree(current)
    result=[]
    for p in previous_paths:
        q=shapely.get_coordinates(shapely.segmentize(p,w*.5))@matrix+shift
        distance,indices=tree.query(q,k=min(8,len(old)))
        weights=1/np.maximum(distance,.01)**2
        correction=(residual[indices]*weights[:,:,None]).sum(axis=1)/weights.sum(axis=1)[:,None]
        result.append(LineString(q+correction).simplify(w*.002,preserve_topology=True))
    return result

def choose_paths(poly,cfg,budget):
    w=float(cfg['process']['bead_width_mm']);r=w/2;sv=cfg['shape_validation'];res=int(sv['polygon_buffer_resolution'])
    cov_req=max(QUALITY_FLOOR,float(sv['minimum_overall_coverage']));iou_req=max(QUALITY_FLOOR,float(sv['minimum_overall_iou']),float(sv['minimum_layer_iou']));over_req=float(sv['maximum_overall_overfill_ratio'])
    best=None;attempts=[];medial=None
    def test(paths,name):
        nonlocal best
        paths=clean_paths(paths)
        budget.check();length=sum(p.length for p in paths)
        if best is not None and length>=best[3]-.001:return None
        if not reachable(paths,cfg):return None
        m,dep=evaluate(poly,paths,w,res)
        attempts.append({'strategy':name,'iou':m['iou'],'coverage':m['coverage'],'length_mm':length})
        if m['coverage']>=cov_req and m['iou']>=iou_req and m['overfill']<=over_req:
            best=(paths,m,name,length)
        return dep
    thin=poly.buffer(-r*1.005,quad_segs=res).area/poly.area<.10
    if thin:
        medial=medial_paths(poly,w)
        test(medial,'medial')
        if best is None:
            medial=medial_paths(poly,w,.125,False);test(medial,'medial_fine')
    if best is None:
        sparse=contour_paths(poly,r,w,res,budget);deposited=test(sparse,'contours_1.0')
        if best is None:
            if medial is None:medial=medial_paths(poly,w)
            missing=poly.difference(deposited) if deposited is not None else poly
            if medial:
                trimmed=shapely.intersection(MultiLineString([np.asarray(p.coords) for p in medial]),missing.buffer(r*.3))
                patch=[p for p in shapely.get_parts(trimmed) if p.geom_type=='LineString' and p.length>1e-6]
                test(sparse+patch,'contours_1.0_medial_patch')
            # Keep shorter quality-feasible alternative, not merely first pass.
            test(contour_paths(poly,r,w*.95,res,budget),'contours_0.95')
            if best is None and medial:test(sparse+medial,'contours_1.0_medial_full')
        if best is None:test(contour_paths(poly,r,w*.90,res,budget),'contours_0.90')
    if best is None:
        paths,_,_=baseline_paths(poly,cfg,budget);test(paths,'v19_geometry_fallback')
    if best is None:raise RuntimeError(f'No path meets hard shape conditions: {attempts}')
    paths,m,name,length=best
    # Ordering/reversal changes travel only; buffered deposition union is unchanged.
    paths=route_paths(paths)
    return paths,m,{'strategy':name,'deposition_length_mm':length,'candidate_count':len(attempts),'thin_section':thin}

def generate_layers(stl,cfg,budget):
    mesh=trimesh.load(stl,process=True)
    if isinstance(mesh,trimesh.Scene):mesh=trimesh.util.concatenate(tuple(mesh.geometry.values()))
    p=cfg['process'];h=float(p['layer_height_mm']);base=float(p['build_plane_z_mm']);snap=float(cfg['shape_validation']['polygon_snap_tolerance_mm'])
    count=int(math.ceil((mesh.bounds[1,2]-base)/h-1e-8));offset=.5 if p['tcp_z_reference']=='center' else 1.
    layers=[];stats=[];cache={};previous=None;w=float(p['bead_width_mm']);sv=cfg['shape_validation']
    for i in range(count):
        budget.check();z=base+(i+.5)*h;poly=slice_polygon(mesh,z,snap)
        if poly.is_empty and mesh.bounds[0,2]<z<mesh.bounds[1,2]:
            for dz in [min(1e-4,h*1e-6),-min(1e-4,h*1e-6)]:
                poly=slice_polygon(mesh,z+dz,snap)
                if not poly.is_empty:break
        if poly.is_empty:continue
        key=shapely.normalize(poly).wkb;cached=key in cache
        if not cached:
            accepted=None
            if previous is not None:
                proposal=track_paths(previous[0],poly,previous[1],w)
                if proposal:
                    proposal=clean_paths(proposal)
                    # Track the untrimmed base, but evaluate the actual trimmed output.
                    distances=list(dict.fromkeys([previous[2],previous[2]*.5,0.]))
                    for distance in distances:
                        candidate=clean_paths(trim_paths(proposal,distance))
                        m,_=evaluate(poly,candidate,w,int(sv['polygon_buffer_resolution']))
                        if reachable(candidate,cfg) and feasible_metrics(m,sv):
                            accepted=(proposal,candidate,m,{'strategy':'tracked_trim','deposition_length_mm':sum(p.length for p in candidate),'candidate_count':1,'thin_section':None,'trim_distance_mm':distance},distance)
                            break
            if accepted is None:
                base_paths,base_metrics,strategy=choose_paths(poly,cfg,budget)
                paths,m,distance,attempts=reduce_endpoints(poly,base_paths,base_metrics,cfg,budget)
                strategy={**strategy,'base_deposition_length_mm':sum(p.length for p in base_paths),'deposition_length_mm':sum(p.length for p in paths),'trim_distance_mm':distance,'trim_attempts':attempts}
                accepted=(base_paths,paths,m,strategy,distance)
            cache[key]=accepted
        base_paths,paths,m,strategy,distance=cache[key];zout=base+(i+offset)*h
        previous=(poly,base_paths,distance)
        layers.append((i,zout,paths));stats.append({'layer':i,'z_mm':zout,'area_mm2':poly.area,'cache_hit':cached,**m,**strategy})
        if i%10==0 or i==count-1:
            print(f'Geometry layer {i+1}/{count}: {strategy["strategy"]}, length={strategy["deposition_length_mm"]:.1f}mm IoU={m["iou"]:.5%} elapsed={budget.elapsed:.2f}s',flush=True)
    if not layers:raise RuntimeError('No deposition paths')
    motion_bounds=mesh.bounds.copy()
    for _,_,paths in layers:
        xy=shapely.total_bounds(np.asarray(paths,object))
        motion_bounds[0,:2]=np.minimum(motion_bounds[0,:2],xy[:2]);motion_bounds[1,:2]=np.maximum(motion_bounds[1,:2],xy[2:])
    return layers,stats,motion_bounds
