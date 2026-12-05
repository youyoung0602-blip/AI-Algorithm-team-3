"""V20 scheduling helpers inherited from V19, for supplied deposition paths.

Every supplied path edge is retained once in its supplied direction. Continuous
serial runs avoid intermediate HOME returns. Parallel jobs start/end at HOME
and require disjoint swept-arm/TCP hulls;
otherwise the jobs are separated in time. No official thresholds are modified.
"""
from __future__ import annotations
import time
PROCESS_START=time.perf_counter()
import argparse,csv,hashlib,json,math,os,platform,sys
from pathlib import Path
import numpy as np
import shapely
from shapely.geometry import MultiPoint
import yaml
from geometry_v18 import generate_layers,certify_static_cell

class Budget:
    def __init__(self,seconds):self.seconds=seconds;self.start=PROCESS_START
    @property
    def elapsed(self):return time.perf_counter()-self.start
    def check(self):
        if self.seconds and self.elapsed>self.seconds:raise TimeoutError('Generation budget exceeded; no new final CSV published')

def edge_arrays(paths):
    coords=[np.asarray(p.coords,float) for p in paths]
    a=np.vstack([p[:-1] for p in coords]);b=np.vstack([p[1:] for p in coords])
    keep=np.linalg.norm(b-a,axis=1)>8e-10
    return a[keep],b[keep]

def spatial_jobs(paths,robots,pitch):
    a,b=edge_arrays(paths)
    bases=np.asarray([r['base_xyz_mm'][:2] for r in robots],float)
    reach=np.asarray([r['xy_reach_radius_mm'] for r in robots],float)
    allowed=(np.linalg.norm(a[:,None,:]-bases[None,:,:],axis=2)<=reach[None,:]-1e-6)&(np.linalg.norm(b[:,None,:]-bases[None,:,:],axis=2)<=reach[None,:]-1e-6)
    masks=np.sum(allowed*(1<<np.arange(len(robots)))[None,:],axis=1)
    if np.any(masks==0):raise RuntimeError('An unchanged deposition edge is outside every reach disk')
    cells=np.floor((a+b)*.5/pitch).astype(np.int64)
    groups={}
    for i,(cell,mask) in enumerate(zip(cells,masks)):
        groups.setdefault((int(cell[0]),int(cell[1]),int(mask)),[]).append(i)
    jobs=[]
    for key,ids in sorted(groups.items()):
        ids=np.asarray(ids,dtype=np.int64);aa=a[ids];bb=b[ids]
        dep=float(np.linalg.norm(bb-aa,axis=1).sum())
        travel=float(np.linalg.norm(aa[1:]-bb[:-1],axis=1).sum()) if len(ids)>1 else 0.
        jobs.append({'a':aa,'b':bb,'ids':ids,'mask':key[2],'dep_mm':dep,'internal_travel_mm':travel,'geometry':{}})
    # Exact index permutation, not merely equal total lengths.
    assigned=np.concatenate([j['ids'] for j in jobs])
    if not np.array_equal(np.sort(assigned),np.arange(len(a))):raise RuntimeError('Deposition edge identity lost')
    return jobs,len(a),float(np.linalg.norm(b-a,axis=1).sum())

def candidate_geometry(job,r,robots):
    if r in job['geometry']:return job['geometry'][r]
    robot=robots[r];points=np.vstack([job['a'],job['b'],np.asarray(robot['home_xyz_mm'])[:2]])
    tcp=MultiPoint(points).convex_hull
    arm=MultiPoint(np.vstack([points,np.asarray(robot['base_xyz_mm'])[:2]])).convex_hull
    job['geometry'][r]=(arm,tcp)
    return arm,tcp

def parallel_safe(job,r,other,robots,config):
    other_r=other['robot']
    if r==other_r:return False
    cc=config['collision'];arm,tcp=candidate_geometry(job,r,robots)
    other_arm,other_tcp=candidate_geometry(other['job'],other_r,robots)
    rr,ss=robots[r],robots[other_r]
    if cc['check_arm_envelope']:
        required=float(rr['arm_envelope_radius_mm'])+float(ss['arm_envelope_radius_mm'])+float(cc['arm_clearance_mm'])+.02
        if arm.distance(other_arm)<=required:return False
    if cc['check_tcp_radius']:
        required=float(rr['tcp_radius_mm'])+float(ss['tcp_radius_mm'])+.02
        if tcp.distance(other_tcp)<=required:return False
    return True

def plan_jobs(layers,bounds,config,budget,pitch):
    robots=sorted(config['robots'],key=lambda r:r['id'])
    lo,hi=bounds[:,:2]
    hull=np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]])
    home_certificate=certify_static_cell(robots,hull,config)
    homes=np.asarray([r['home_xyz_mm'] for r in robots],float)
    process=config['process'];vT=float(process['travel_speed_mm_s']);vD=float(process['deposition_speed_mm_s'])
    complete=[];barrier=0.;edge_count=0;length=0.;cache={};layer_info=[];pair_checks=0;parallel_pairs=0
    for layer,z,paths in layers:
        budget.check()
        key=hashlib.sha256(b''.join(p.wkb for p in paths)).digest()
        if key not in cache:cache[key]=spatial_jobs(paths,robots,pitch)
        template,nedges,dep_mm=cache[key]
        # Geometry caches can be reused across equal XY sections; timings cannot.
        jobs=sorted(template,key=lambda j:-(j['dep_mm']/vD+j['internal_travel_mm']/vT))
        reservations=[];available=np.full(len(robots),barrier);busy=np.zeros(len(robots))
        for k,job in enumerate(jobs):
            if k%16==0:budget.check()
            a0=np.r_[job['a'][0],z];bend=np.r_[job['b'][-1],z]
            choices=[]
            for r in range(len(robots)):
                if not (job['mask']&(1<<r)):continue
                duration=job['dep_mm']/vD+(job['internal_travel_mm']+np.linalg.norm(a0-homes[r])+np.linalg.norm(bend-homes[r]))/vT
                start=float(available[r]);safety={}
                for _ in range(len(reservations)+2):
                    blocked=[]
                    for i,other in enumerate(reservations):
                        if other['robot']==r or other['end']<=start+1e-8 or other['start']>=start+duration-1e-8:continue
                        if i not in safety:
                            safety[i]=parallel_safe(job,r,other,robots,config);pair_checks+=1
                        if not safety[i]:blocked.append(other['end'])
                    if not blocked:break
                    start=max(blocked)+.002
                else:raise RuntimeError('Failed to find finite collision-free reservation')
                choices.append((start+duration,float(busy[r]),r,start,duration))
            if not choices:raise RuntimeError('No robot for bundle')
            end,_,r,start,duration=min(choices)
            item={'job':job,'robot':r,'start':start,'end':end,'z':z,'layer':layer}
            parallel_pairs+=sum(s['robot']!=r and s['start']<end-1e-8 and s['end']>start+1e-8 for s in reservations)
            reservations.append(item);available[r]=end+.000002;busy[r]+=duration
        layer_end=max(s['end'] for s in reservations)
        layer_info.append({'layer':layer,'bundles':len(jobs),'start_s':barrier,'end_s':layer_end})
        barrier=layer_end+.002;complete.extend(reservations);edge_count+=nedges;length+=dep_mm
        if layer%10==0 or layer==layers[-1][0]:
            print(f'Schedule layer {layer+1}: bundles={len(jobs)} makespan={layer_end:.2f}s generation={budget.elapsed:.2f}s',flush=True)
    return complete,robots,{'planned_makespan_s':barrier-.002,'deposition_edges':edge_count,'deposition_length_mm':length,'pair_checks':pair_checks,'parallel_overlaps':parallel_pairs,'layers_schedule':layer_info,'idle_home_certificate':home_certificate}

def serial_lookahead(layers,bounds,config,budget):
    """Feasible baseline: retain a robot across layers, choose long reachable runs."""
    robots=sorted(config['robots'],key=lambda r:r['id'])
    homes=np.asarray([r['home_xyz_mm'] for r in robots],float)
    bases=np.asarray([r['base_xyz_mm'][:2] for r in robots],float)
    reach=np.asarray([r['xy_reach_radius_mm'] for r in robots],float)
    lo,hi=bounds[:,:2];hull=np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]])
    cert=certify_static_cell(robots,hull,config)
    vT=float(config['process']['travel_speed_mm_s']);vD=float(config['process']['deposition_speed_mm_s'])
    result=[];clock=0.;active=None;position=None;count=0;length=0.
    for layer,z,paths in layers:
        budget.check();a,b=edge_arrays(paths);n=len(a)
        good=(np.linalg.norm(a[:,None,:]-bases[None,:,:],axis=2)<=reach[None,:]-1e-6)&(np.linalg.norm(b[:,None,:]-bases[None,:,:],axis=2)<=reach[None,:]-1e-6)
        if np.any(~good.any(axis=1)):raise RuntimeError('Unreachable edge in serial baseline')
        stop=np.minimum.accumulate(np.where(~good,np.arange(n)[:,None],n)[::-1],axis=0)[::-1]
        lengths=np.linalg.norm(b-a,axis=1);prefix=np.r_[0.,np.cumsum(lengths)];i=0
        while i<n:
            if active is None or not good[i,active]:
                if active is not None:
                    dt=float(np.linalg.norm(position-homes[active]))/vT
                    result[-1]['return_home']=True;result[-1]['end']+=dt;clock+=dt
                candidates=np.flatnonzero(good[i])
                # Longest reachable deposition run; HOME travel breaks equal lengths.
                active=int(max(candidates,key=lambda r:(prefix[stop[i,r]]-prefix[i],-np.linalg.norm(homes[r]-np.r_[a[i],z]))))
                position=homes[active].copy()
            end=int(stop[i,active]);aa=np.column_stack([a[i:end],np.full(end-i,z)]);bb=np.column_stack([b[i:end],np.full(end-i,z)])
            inner=float(np.linalg.norm(aa[1:]-bb[:-1],axis=1).sum()) if end-i>1 else 0.
            d=float(prefix[end]-prefix[i])/vD+(float(np.linalg.norm(aa[0]-position))+inner)/vT
            result.append({'robot':active,'start':clock,'end':clock+d,'z':z,'layer':layer,'a3':aa,'b3':bb,'return_home':False})
            clock+=d;position=bb[-1].copy();i=end
        count+=n;length+=float(lengths.sum())
    dt=float(np.linalg.norm(position-homes[active]))/vT
    result[-1]['return_home']=True;result[-1]['end']+=dt;clock+=dt
    return result,robots,{'planned_makespan_s':clock,'deposition_edges':count,'deposition_length_mm':length,'parallel_overlaps':0,'pair_checks':0,'idle_home_certificate':cert}

def export_schedule(jobs,robots,config,path,budget,expected_edges):
    vT=float(config['process']['travel_speed_mm_s']);vD=float(config['process']['deposition_speed_mm_s'])
    homes=np.asarray([r['home_xyz_mm'] for r in robots],float)
    records=[];counts=0;dep=np.zeros(len(robots));travel=np.zeros(len(robots));finishes=[]
    for r,robot in enumerate(robots):
        rows=[];last=0.;position=homes[r].copy()
        for item in sorted((x for x in jobs if x['robot']==r),key=lambda x:x['start']):
            start=item['start']
            if start<last-1e-5:raise RuntimeError('Robot schedule overlap')
            if start>last+1e-9:rows.append((last,position.copy(),'W'))
            clock=max(start,last)
            def move(target,mode):
                nonlocal position,clock,counts
                distance=float(np.linalg.norm(target-position))
                if distance <= (1e-6 if mode=='T' else 8e-10):return
                rows.append((clock,position.copy(),mode))
                dt=distance/(vD if mode=='D' else vT);clock+=dt;position=target.copy()
                if mode=='D':dep[r]+=dt;counts+=1
                else:travel[r]+=dt
            if 'a3' in item:aa,bb=item['a3'],item['b3']
            else:
                job=item['job'];z=item['z']
                aa=np.column_stack([job['a'],np.full(len(job['a']),z)])
                bb=np.column_stack([job['b'],np.full(len(job['b']),z)])
            for a,b in zip(aa,bb):move(a,'T');move(b,'D')
            if item.get('return_home',True):move(homes[r],'T')
            if abs(clock-item['end'])>1e-4:raise RuntimeError('Reservation/export duration mismatch')
            last=clock
        records.append(rows);finishes.append(last)
    if counts!=expected_edges:raise RuntimeError(f'Export lost a deposition edge: {counts}/{expected_edges}')
    makespan=max(finishes)
    for r,rows in enumerate(records):
        if finishes[r]<makespan-1e-9:rows.append((finishes[r],homes[r],'W'))
        rows.append((makespan,homes[r],'W'))
    budget.check();temporary=path.with_suffix('.csv.partial')
    with temporary.open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(['robot_id','time_s','x_mm','y_mm','z_mm','mode'])
        for robot,rows in zip(robots,records):
            for t,xyz,mode in rows:writer.writerow([robot['id'],f'{t:.9f}',*[f'{x:.9f}' for x in xyz],mode])
    budget.check();os.replace(temporary,path)
    return {'makespan_s':makespan,'deposition_s':dict(zip([str(r['id']) for r in robots],dep.tolist())),'travel_s':dict(zip([str(r['id']) for r in robots],travel.tolist())),'emitted_deposition_edges':counts}
