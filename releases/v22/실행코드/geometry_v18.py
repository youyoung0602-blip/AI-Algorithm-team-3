"""Geometry-first, deterministic WAAM heuristic; no PPO or old scheduler imports.

Preserves the official input configuration. Collision safety uses conservative
serial robot activation and swept-arm convex-hull certificates against HOME arms.
This is a fast feasibility baseline, not a minimum-makespan guarantee.
"""
from __future__ import annotations
import argparse, csv, hashlib, json, math, os, platform, sys, time
PROCESS_START=time.perf_counter()
from pathlib import Path
import numpy as np
import shapely
from shapely.geometry import Polygon, LineString, MultiLineString, MultiPoint
import trimesh
import yaml


class Budget:
    def __init__(self, seconds):
        self.start=PROCESS_START; self.seconds=seconds
    def check(self):
        if self.seconds and time.perf_counter()-self.start>self.seconds:
            raise TimeoutError(f'Generation exceeded {self.seconds}s; no final CSV published')
    @property
    def elapsed(self): return time.perf_counter()-self.start


def slice_polygon(mesh,z,snap):
    segments=trimesh.intersections.mesh_plane(mesh,[0,0,1],[0,0,z])
    if len(segments)==0:return Polygon()
    linework=shapely.set_precision(MultiLineString(list(np.asarray(segments)[:,:,:2])),snap)
    loops=[]
    for line in shapely.get_parts(shapely.line_merge(linework)):
        coords=np.asarray(line.coords)
        if len(coords)>=4 and np.linalg.norm(coords[0]-coords[-1])<=max(snap,1e-8):
            p=Polygon(coords)
            if not p.is_valid:p=shapely.make_valid(p)
            if p.area>1e-8:loops.append(p)
    poly=Polygon()
    for p in sorted(loops,key=lambda p:(-p.area,p.bounds)):
        poly=poly.symmetric_difference(p)
    return shapely.set_precision(poly,snap)


def contour_paths(poly,inset,spacing,resolution,budget):
    paths=[]; depth=inset
    for _ in range(10000):
        budget.check()
        inner=poly.buffer(-depth,quad_segs=resolution)
        if inner.is_empty:break
        for part in shapely.get_parts(inner):
            if part.geom_type!='Polygon':continue
            paths.append(LineString(part.exterior.coords))
            paths.extend(LineString(r.coords) for r in part.interiors)
        depth+=spacing
    else:raise RuntimeError('Excessive contour depth')
    return paths


def path_metrics(poly,paths,radius,resolution):
    if not paths:return {'coverage':0.,'overfill':float('inf'),'iou':0.}
    dep=shapely.union_all(paths).buffer(radius,quad_segs=resolution)
    inter=poly.intersection(dep).area
    return {'coverage':inter/poly.area,'overfill':dep.difference(poly).area/poly.area,
            'iou':inter/poly.union(dep).area}


def choose_paths(poly,config,budget):
    w=float(config['process']['bead_width_mm']); r=w/2
    sv=config['shape_validation']; resolution=int(sv['polygon_buffer_resolution'])
    mincov=max(float(sv['minimum_overall_coverage']),.983)
    miniou=max(float(sv['minimum_layer_iou']),float(sv['minimum_overall_iou']),.983)
    maxover=float(sv['maximum_overall_overfill_ratio'])
    best=None
    # Exact half-bead inset first; slight relaxation handles nominal one-bead walls.
    # All choices depend on geometry and process widths, never the test identifier.
    for inset_factor,spacing_factor in [(1.,.75),(.995,.75),(1.,.5),(.995,.5),(.99,.5),(.985,.4)]:
        budget.check()
        paths=contour_paths(poly,r*inset_factor,w*spacing_factor,resolution,budget)
        m=path_metrics(poly,paths,r,resolution)
        if best is None or m['iou']>best[0]['iou']:best=(m,paths)
        if m['coverage']>=mincov and m['iou']>=miniou and m['overfill']<=maxover:
            return paths,m,{'inset_ratio':inset_factor,'spacing_ratio':spacing_factor}
    raise RuntimeError(f'No contour candidate meets shape requirements: best={best[0]}')


def generate_layers(stl,config,budget):
    mesh=trimesh.load(stl,process=True)
    if isinstance(mesh,trimesh.Scene):mesh=trimesh.util.concatenate(tuple(mesh.geometry.values()))
    process=config['process'];h=float(process['layer_height_mm']);base=float(process['build_plane_z_mm'])
    snap=float(config['shape_validation']['polygon_snap_tolerance_mm'])
    total=int(math.ceil((mesh.bounds[1,2]-base)/h-1e-8))
    offset=.5 if process['tcp_z_reference']=='center' else 1.
    layers=[];cache={}; statistics=[]
    for index in range(total):
        budget.check();z_compare=base+(index+.5)*h
        poly=slice_polygon(mesh,z_compare,snap)
        if poly.is_empty and mesh.bounds[0,2]<z_compare<mesh.bounds[1,2]:
            for dz in [min(1e-4,h*1e-6),-min(1e-4,h*1e-6)]:
                poly=slice_polygon(mesh,z_compare+dz,snap)
                if not poly.is_empty:break
        if poly.is_empty:continue
        key=shapely.normalize(poly).wkb
        reused=key in cache
        if not reused:cache[key]=choose_paths(poly,config,budget)
        paths,metrics,strategy=cache[key]
        z=base+(index+offset)*h
        layers.append((index,z,paths))
        statistics.append({'layer':index,'z_mm':z,'area_mm2':poly.area,**metrics,**strategy,'cache_hit':reused})
        if index%10==0 or index==total-1:
            print(f'Layer {index+1}/{total}: paths={len(paths)} IoU={metrics["iou"]:.5%} elapsed={budget.elapsed:.2f}s',flush=True)
    if not layers:raise RuntimeError('No deposition layers generated')
    return layers,statistics,mesh.bounds


def certify_static_cell(robots,xy_hull,config):
    """Prove every active TCP/arm inside a convex hull avoids all idle HOME arms.

    One moving robot at a time. Its swept arm is contained in the convex hull
    of its base, HOME and every possible TCP point; distances bound continuous
    motion, not just temporal samples. Reach is separately checked per endpoint.
    """
    cc=config['collision'];cert=[]
    for r in robots:
        points=np.vstack([xy_hull,np.asarray(r['base_xyz_mm'])[:2],np.asarray(r['home_xyz_mm'])[:2]])
        swept=MultiPoint(points).convex_hull
        tcp_hull=MultiPoint(np.vstack([xy_hull,np.asarray(r['home_xyz_mm'])[:2]])).convex_hull
        for other in robots:
            if r['id']==other['id']:continue
            arm=LineString([other['base_xyz_mm'][:2],other['home_xyz_mm'][:2]])
            arm_margin=swept.distance(arm)-float(r['arm_envelope_radius_mm'])-float(other['arm_envelope_radius_mm'])-float(cc['arm_clearance_mm'])
            tcp_margin=tcp_hull.distance(shapely.Point(other['home_xyz_mm'][:2]))-float(r['tcp_radius_mm'])-float(other['tcp_radius_mm'])
            if (cc['check_arm_envelope'] and arm_margin<=1e-4) or (cc['check_tcp_radius'] and tcp_margin<=1e-4):
                raise RuntimeError(f'Conservative cell certificate failed R{r["id"]}/R{other["id"]}: arm={arm_margin}, tcp={tcp_margin}')
            cert.append({'active':int(r['id']),'idle':int(other['id']),'arm_margin_mm':arm_margin,'tcp_margin_mm':tcp_margin})
    return cert


def safe_serial_schedule(layers,bounds,config,budget,csv_path):
    robots=sorted(config['robots'],key=lambda r:r['id'])
    # Enclose all contour points (which lie within the target's XY bounds).
    lo,hi=bounds[:,:2]
    xy_hull=np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]])
    certificate=certify_static_cell(robots,xy_hull,config)
    homes=np.array([r['home_xyz_mm'] for r in robots],float)
    bases=np.array([r['base_xyz_mm'][:2] for r in robots],float)
    reaches=np.array([r['xy_reach_radius_mm'] for r in robots],float)
    if np.any(np.linalg.norm(homes[:,:2]-bases,axis=1)>reaches):raise RuntimeError('HOME outside reach')
    tracks=[[] for _ in robots]; current=homes.copy();times=np.zeros(len(robots));dep_times=np.zeros(len(robots))
    clock=0.;active=None;segments=0
    p=config['process'];vT=float(p['travel_speed_mm_s']);vD=float(p['deposition_speed_mm_s'])
    def move(r,target,mode):
        nonlocal clock,segments
        dt=float(np.linalg.norm(target-current[r]))/(vD if mode=='D' else vT)
        if dt<=1e-10:return
        if times[r]<clock-1e-9:tracks[r].append((times[r],current[r].copy(),'W'))
        tracks[r].append((clock,current[r].copy(),mode));clock+=dt;segments+=1
        current[r]=target.copy();times[r]=clock
        if mode=='D':dep_times[r]+=dt
    for layer,z,paths in layers:
        budget.check()
        # Deterministic contour ordering within each layer; no cross-layer precedence violations.
        pending=[np.asarray(path.coords,float) for path in paths]
        for coords in pending:
            points3=np.column_stack([coords,np.full(len(coords),z)])
            distances=np.linalg.norm(coords[None,:,:]-bases[:,None,:],axis=2)
            reachable=distances<=reaches[:,None]-1e-6
            # Prefer retaining the active robot to avoid unnecessary HOME moves.
            for j in range(len(coords)-1):
                feasible=np.flatnonzero(reachable[:,j]&reachable[:,j+1])
                if not len(feasible):raise RuntimeError(f'Layer {layer}: edge outside all robot reaches')
                if active in feasible:chosen=active
                else:
                    cost=np.linalg.norm(homes[feasible]-points3[j],axis=1)/vT
                    chosen=int(feasible[np.argmin(cost+1e-4*dep_times[feasible])])
                if active is not None and active!=chosen:move(active,homes[active],'T')
                active=chosen
                move(active,points3[j],'T')
                move(active,points3[j+1],'D')
        if active is not None:move(active,homes[active],'T');active=None
    if clock<=0:raise RuntimeError('Empty schedule')
    for i in range(len(robots)):
        if times[i]<clock-1e-9:tracks[i].append((times[i],current[i].copy(),'W'))
        tracks[i].append((clock,homes[i].copy(),'W'))
    budget.check()
    temp=csv_path.with_suffix('.csv.partial')
    with temp.open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(['robot_id','time_s','x_mm','y_mm','z_mm','mode'])
        for r,rows in zip(robots,tracks):
            for t,xyz,mode in rows:
                writer.writerow([r['id'],f'{t:.9f}',*[f'{x:.9f}' for x in xyz],mode])
    budget.check();os.replace(temp,csv_path)
    return {'makespan_s':clock,'deposition_s':{r['id']:float(t) for r,t in zip(robots,dep_times)},'segments':segments,'collision_certificate':certificate,'scheduling_policy':'serial activation, other robots at HOME'}


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--job',type=Path,required=True);ap.add_argument('--budget',type=float,default=300)
    args=ap.parse_args();budget=Budget(args.budget)
    job=args.job;config=yaml.safe_load((job/'config.yaml').read_text(encoding='utf-8'))
    layers,stats,bounds=generate_layers(job/'target.stl',config,budget)
    shape_seconds=budget.elapsed
    result=safe_serial_schedule(layers,bounds,config,budget,job/'trajectory.csv')
    generation=budget.elapsed
    metadata={'generator':'heuristic_v18','generation_s':generation,'geometry_s':shape_seconds,
              'budget_s':args.budget,'within_budget':not args.budget or generation<=args.budget,
              'python':sys.version,'platform':platform.platform(),'numpy':np.__version__,'shapely':shapely.__version__,'trimesh':trimesh.__version__,
              'config_sha256':hashlib.sha256((job/'config.yaml').read_bytes()).hexdigest(),
              'stl_sha256':hashlib.sha256((job/'target.stl').read_bytes()).hexdigest(),
              'layers':stats,**result}
    (job/'generation.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf-8')
    print(f'CSV READY: generation={generation:.3f}s; makespan={result["makespan_s"]:.3f}s',flush=True)
    print('Run official Validator separately. Generation does not imply PASS.',flush=True)

if __name__=='__main__':main()
