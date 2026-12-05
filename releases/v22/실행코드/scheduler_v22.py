"""Continuous per-robot layer routes and conservative time-dependent collision proofs.

The input deposition edges are retained. Only assignment, travel and waits change.
Distance Lipschitz bounds certify whole time intervals, not sparse samples alone.
"""
from pathlib import Path
from dataclasses import dataclass
import copy,csv,hashlib,math,os,sys,time
import numpy as np
from shapely.geometry import MultiPoint
from scheduler_v20 import spatial_jobs
from geometry_v18 import certify_static_cell
sys.path.insert(0,str(Path(__file__).parent/'WAAM_Validator-main/src'))
from waam_validator.collision.geometry2d import check_arm_envelope_xy_batch

class PlanningDeadline(RuntimeError):pass

@dataclass
class Route:
    points:np.ndarray
    times:np.ndarray
    modes:np.ndarray
    phase_times:np.ndarray
    phase_speeds:np.ndarray
    dep_s:float
    travel_s:float
    dep_edges:int
    arm:object
    tcp:object
    @property
    def duration(self):return float(self.times[-1])
    def at(self,t):
        t=np.asarray(t,float)
        if self.duration==0:return np.broadcast_to(self.points[0,:2],(len(t),2)).copy()
        t=np.clip(t,0,self.duration)
        i=np.clip(np.searchsorted(self.times,t,side='right')-1,0,len(self.modes)-1)
        fraction=(t-self.times[i])/(self.times[i+1]-self.times[i])
        return self.points[i,:2]+fraction[:,None]*(self.points[i+1,:2]-self.points[i,:2])
    def speeds_at(self,t):
        t=np.asarray(t,float);result=np.zeros(len(t))
        if self.duration==0:return result
        active=(t>=0)&(t<self.duration)
        i=np.clip(np.searchsorted(self.phase_times,t[active],side='right')-1,0,len(self.phase_speeds)-1)
        result[active]=self.phase_speeds[i]
        return result

def make_route(start,a,b,finish,robot,config):
    """Vectorized D/T route construction; tiny zero-like transfers are collapsed."""
    a=np.asarray(a,float).reshape(-1,3);b=np.asarray(b,float).reshape(-1,3)
    n=len(a)
    points=np.empty((2*n+2,3));points[0]=start;points[-1]=finish
    points[1:-1:2]=a;points[2:-1:2]=b
    modes=np.ones(2*n+1,dtype=np.uint8);modes[1::2]=0 # 0=D, 1=T
    lengths=np.linalg.norm(np.diff(points,axis=0),axis=1)
    keep=(lengths>1e-6)|(modes==0)
    points=np.vstack([points[:-1][keep],points[-1]])
    modes=modes[keep]
    if not len(modes):
        times=np.array([0.]);phase_times=np.array([0.]);phase_speeds=np.array([]);dep=travel=0.
    else:
        lengths=np.linalg.norm(np.diff(points,axis=0),axis=1)
        speeds=np.where(modes==0,float(config['process']['deposition_speed_mm_s']),float(config['process']['travel_speed_mm_s']))
        dt=lengths/speeds
        if np.any(dt<=0):raise RuntimeError('Non-positive route interval')
        times=np.r_[0.,np.cumsum(dt)]
        changes=np.r_[0,np.flatnonzero(modes[1:]!=modes[:-1])+1,len(modes)]
        phase_times=times[changes]
        xy_speed=np.linalg.norm(np.diff(points[:,:2],axis=0),axis=1)/dt
        phase_speeds=np.maximum.reduceat(xy_speed,changes[:-1])+1e-8
        dep=float(dt[modes==0].sum());travel=float(dt[modes==1].sum())
    tcp=MultiPoint(points[:,:2]).convex_hull
    arm=MultiPoint(np.vstack([points[:,:2],np.asarray(robot['base_xyz_mm'])[:2]])).convex_hull
    return Route(points,times,modes,phase_times,phase_speeds,dep,travel,n,arm,tcp)

class IntervalSafety:
    def __init__(self,robots,config,deadline):
        self.robots=robots;self.config=config;self.deadline=deadline;self.samples=0;self.calls=0
        self.margin=.15
    def check_deadline(self):
        if time.perf_counter()>self.deadline:raise PlanningDeadline('Time-dependent planner reached its reserved deadline')
    def safe(self,a,offset_a,r,b,offset_b,s):
        self.check_deadline();self.calls+=1
        cc=self.config['collision'];ra=self.robots[r];rb=self.robots[s]
        arm_req=float(ra['arm_envelope_radius_mm'])+float(rb['arm_envelope_radius_mm'])+float(cc['arm_clearance_mm'])
        tcp_req=float(ra['tcp_radius_mm'])+float(rb['tcp_radius_mm'])
        broad=(not cc['check_arm_envelope'] or a.arm.distance(b.arm)>arm_req+self.margin) and (not cc['check_tcp_radius'] or a.tcp.distance(b.tcp)>tcp_req+self.margin)
        if broad:return True
        horizon=max(offset_a+a.duration,offset_b+b.duration)
        if horizon<=0:return True
        boundaries=np.unique(np.clip(np.r_[0.,horizon,a.phase_times+offset_a,b.phase_times+offset_b],0,horizon))
        left=boundaries[:-1];right=boundaries[1:];middle=(left+right)/2
        speed=a.speeds_at(middle-offset_a)+b.speeds_at(middle-offset_b)
        step=np.minimum(8.,60./np.maximum(speed,1e-6))
        pieces=np.maximum(1,np.ceil((right-left)/step).astype(int))
        chunks=[np.linspace(lo,hi,n+1) for lo,hi,n in zip(left,right,pieces) if hi-lo>1e-10]
        if not chunks:return True
        lo=np.concatenate([x[:-1] for x in chunks]);hi=np.concatenate([x[1:] for x in chunks])
        for depth in range(16):
            self.check_deadline();mid=(lo+hi)/2
            pa=a.at(mid-offset_a);pb=b.at(mid-offset_b)
            slack=np.full(len(mid),np.inf)
            if cc['check_arm_envelope']:
                result=check_arm_envelope_xy_batch(np.asarray(ra['base_xyz_mm'])[:2],pa,float(ra['arm_envelope_radius_mm']),
                    np.asarray(rb['base_xyz_mm'])[:2],pb,float(rb['arm_envelope_radius_mm']),float(cc['arm_clearance_mm']),float(cc['geometry_epsilon_mm']),bool(cc['touching_is_collision']))
                slack=np.minimum(slack,result.centerline_distance_mm-arm_req)
            if cc['check_tcp_radius']:slack=np.minimum(slack,np.linalg.norm(pa-pb,axis=1)-tcp_req)
            self.samples+=len(mid)
            if np.any(slack<=self.margin):return False
            vmax=a.speeds_at(mid-offset_a)+b.speeds_at(mid-offset_b)
            uncertain=slack-vmax*(hi-lo)/2<=self.margin
            if not np.any(uncertain):return True
            if depth==15 or np.any((hi-lo)[uncertain]<1e-5):return False
            old_lo=lo[uncertain];old_hi=hi[uncertain];old_mid=mid[uncertain]
            lo=np.r_[old_lo,old_mid];hi=np.r_[old_mid,old_hi]
        return False

def choose_parking(bounds,robots,config):
    lo,hi=bounds[:,:2];hull=np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]])
    center=np.asarray(config['workspace']['center_xy_mm'],float)
    homes=np.asarray([r['home_xyz_mm'] for r in robots],float)
    radius=float(np.linalg.norm(hull-center,axis=1).max())
    for fraction in [.6,.7,.8,.9,1.]:
        parking=homes.copy();vectors=homes[:,:2]-center;norm=np.linalg.norm(vectors,axis=1)
        target=np.minimum(norm,np.maximum(norm*fraction,radius+280.))
        parking[:,:2]=center+vectors*(target/norm)[:,None]
        parking=parking.astype(np.float32).astype(float)
        bases=np.asarray([r['base_xyz_mm'][:2] for r in robots],float)
        reaches=np.asarray([r['xy_reach_radius_mm'] for r in robots],float)
        if np.any(np.linalg.norm(parking[:,:2]-bases,axis=1)>reaches-.001):continue
        modified=copy.deepcopy(robots)
        for i,r in enumerate(modified):r['home_xyz_mm']=parking[i].tolist()
        try:certificate=certify_static_cell(modified,hull,config)
        except RuntimeError:continue
        cc=config['collision']
        if any((cc['check_arm_envelope'] and c['arm_margin_mm']<=.15) or (cc['check_tcp_radius'] and c['tcp_margin_mm']<=.15) for c in certificate):continue
        # Include HOME transitions in a continuous swept-hull certificate.
        valid=True;cc=config['collision']
        for r in range(len(robots)):
            for s in range(r):
                ar=MultiPoint(np.vstack([homes[r,:2],parking[r,:2],robots[r]['base_xyz_mm'][:2]])).convex_hull
                ass=MultiPoint(np.vstack([homes[s,:2],parking[s,:2],robots[s]['base_xyz_mm'][:2]])).convex_hull
                tr=MultiPoint([homes[r,:2],parking[r,:2]]).convex_hull;ts=MultiPoint([homes[s,:2],parking[s,:2]]).convex_hull
                arm_req=float(robots[r]['arm_envelope_radius_mm'])+float(robots[s]['arm_envelope_radius_mm'])+float(cc['arm_clearance_mm'])+.15
                tcp_req=float(robots[r]['tcp_radius_mm'])+float(robots[s]['tcp_radius_mm'])+.15
                if cc['check_arm_envelope'] and ar.distance(ass)<=arm_req:valid=False
                if cc['check_tcp_radius'] and tr.distance(ts)<=tcp_req:valid=False
        if valid:return parking,certificate,fraction
    raise RuntimeError('No globally safe parking points found')

def assign_and_route(jobs,robots,parking,config):
    bases=np.asarray([r['base_xyz_mm'][:2] for r in robots],float)
    assigned=[[] for _ in robots];loads=np.zeros(len(robots));vD=float(config['process']['deposition_speed_mm_s'])
    for job in sorted(jobs,key=lambda j:-j['dep_mm']):
        allowed=[r for r in range(len(robots)) if job['mask']&(1<<r)]
        centroid=(job['a'].mean(axis=0)+job['b'].mean(axis=0))/2
        # Angular ownership is preferred; load breaks near-equal spatial scores.
        distances=np.linalg.norm(centroid-bases,axis=1)
        r=min(allowed,key=lambda r:float(distances[r])+loads[r]*.35)
        assigned[r].append(job);loads[r]+=job['dep_mm']/vD
    result=[]
    for r,pending in enumerate(assigned):
        ordered=[];position=parking[r,:2]
        while pending:
            k=min(range(len(pending)),key=lambda i:float(np.linalg.norm(pending[i]['a'][0]-position)))
            job=pending.pop(k);ordered.append(job);position=job['b'][-1]
        result.append(ordered)
    return result

def departure_offsets(routes,safety,warm):
    durations=np.asarray([r.duration for r in routes]);period=max(float(durations.max()),1.)
    orders=[list(np.argsort(-durations))]
    best=None
    for order in orders:
        offsets=np.zeros(len(routes));scheduled=[]
        for r in order:
            candidates=[0.,float(warm[r])]+[period*f for f in [.025,.05,.1,.15,.2,.3,.4,.6,.8,1.]]
            candidates += [offsets[s]+routes[s].duration+.002 for s in scheduled]
            candidates.append(max((offsets[s]+routes[s].duration for s in scheduled),default=0.)+.002)
            chosen=None
            for start in sorted(set(round(max(0.,x),8) for x in candidates)):
                if all(safety.safe(routes[r],start,r,routes[s],offsets[s],s) for s in scheduled):chosen=start;break
            if chosen is None:raise RuntimeError('Unable to schedule a route despite safe idle parking')
            offsets[r]=chosen;scheduled.append(r)
        end=float(np.max(offsets+durations))
        if best is None or end<best[0]:best=(end,offsets)
    return best

def plan_continuous(layers,bounds,config,budget,pitch=192.,max_seconds=60.):
    deadline=time.perf_counter()+max_seconds
    robots=sorted(config['robots'],key=lambda r:r['id']);homes=np.asarray([r['home_xyz_mm'] for r in robots],float)
    parks,certificate,fraction=choose_parking(bounds,robots,config)
    safety=IntervalSafety(robots,config,deadline)
    tracks=[[] for _ in robots];clock=0.;z=layers[0][1];current=parks.copy();current[:,2]=z
    initial=[]
    for r in range(len(robots)):
        route=make_route(homes[r],[],[],current[r],robots[r],config);tracks[r].append((0.,route));initial.append(route.duration)
    clock=max(initial);warm=np.zeros(len(robots));edges=0;length=0.;layer_stats=[];cache={}
    for layer,z,paths in layers:
        budget.check();safety.check_deadline()
        key=hashlib.sha256(b''.join(p.wkb for p in paths)).digest()
        if key not in cache:
            jobs,n,dep_mm=spatial_jobs(paths,robots,pitch)
            groups=assign_and_route(jobs,robots,parks,config)
            cache[key]=(groups,n,dep_mm)
        groups,n,dep_mm=cache[key];routes=[]
        for r,group in enumerate(groups):
            end=parks[r].copy();end[2]=z
            if group:
                a=np.vstack([j['a'] for j in group]);b=np.vstack([j['b'] for j in group])
                aa=np.column_stack([a,np.full(len(a),z)]);bb=np.column_stack([b,np.full(len(b),z)])
            else:aa=bb=np.empty((0,3))
            routes.append(make_route(current[r],aa,bb,end,robots[r],config));current[r]=end
        duration,offsets=departure_offsets(routes,safety,warm)
        for r,route in enumerate(routes):tracks[r].append((clock+float(offsets[r]),route))
        layer_stats.append({'layer':layer,'start_s':clock,'end_s':clock+duration,'offsets_s':offsets.tolist(),'durations_s':[r.duration for r in routes]})
        clock+=duration+.002;warm=offsets;edges+=n;length+=dep_mm
        if layer%10==0 or layer==layers[-1][0]:print(f'V22 layer {layer+1}: makespan={clock:.2f}s planner_samples={safety.samples} generation={budget.elapsed:.2f}s',flush=True)
    final=[]
    for r in range(len(robots)):
        route=make_route(current[r],[],[],homes[r],robots[r],config);tracks[r].append((clock,route));final.append(route.duration)
    makespan=clock+max(final)
    emitted=sum(route.dep_edges for track in tracks for _,route in track)
    if emitted!=edges:raise RuntimeError('A deposition edge was lost during continuous planning')
    return tracks,robots,{'planned_makespan_s':makespan,'deposition_edges':edges,'deposition_length_mm':length,
        'parking_xyz_mm':parks.tolist(),'parking_fraction':fraction,'idle_parking_certificate':certificate,
        'continuous_pair_checks':safety.calls,'continuous_samples':safety.samples,'layers_schedule':layer_stats,
        'planner_seconds':max_seconds-(deadline-time.perf_counter()),'preserves_input_deposition_edges':True}

def export_continuous(tracks,robots,config,path,budget,expected_edges):
    makespan=max((start+route.duration for track in tracks for start,route in track),default=0.)
    records=[];dep={};travel={};count=0
    for r,track in enumerate(tracks):
        rows=[];last=0.;position=np.asarray(robots[r]['home_xyz_mm'],float)
        for start,route in track:
            if start<last-1e-5:raise RuntimeError('Continuous routes overlap on one robot')
            if np.linalg.norm(position-route.points[0])>1e-5:raise RuntimeError('Discontinuous route position')
            if start>last+1e-9:rows.append((last,position.copy(),'W'))
            for i,mode in enumerate(route.modes):rows.append((start+float(route.times[i]),route.points[i],'D' if mode==0 else 'T'))
            last=start+route.duration;position=route.points[-1];count+=route.dep_edges
        if last<makespan-1e-9:rows.append((last,position.copy(),'W'))
        rows.append((makespan,position.copy(),'W'));records.append(rows)
        dep[str(robots[r]['id'])]=sum(route.dep_s for _,route in track)
        travel[str(robots[r]['id'])]=sum(route.travel_s for _,route in track)
    if count!=expected_edges:raise RuntimeError('Continuous export lost a deposition edge')
    budget.check();temporary=path.with_suffix('.csv.partial')
    with temporary.open('w',encoding='utf-8',newline='') as f:
        writer=csv.writer(f);writer.writerow(['robot_id','time_s','x_mm','y_mm','z_mm','mode'])
        for robot,rows in zip(robots,records):
            for t,xyz,mode in rows:writer.writerow([robot['id'],f'{t:.12f}',*[f'{x:.9f}' for x in xyz],mode])
    budget.check();os.replace(temporary,path)
    return {'makespan_s':makespan,'deposition_s':dep,'travel_s':travel,'emitted_deposition_edges':count}
