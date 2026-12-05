from __future__ import annotations
import time
PROCESS_START=time.perf_counter()
from pathlib import Path
import argparse,hashlib,json,platform,sys
import numpy as np,shapely,yaml,scipy
from geometry_v21 import generate_layers
from scheduler_v20 import serial_lookahead,plan_jobs,export_schedule
from scheduler_v22 import plan_continuous,export_continuous,PlanningDeadline

class Budget:
    def __init__(self,seconds):self.seconds=seconds;self.start=PROCESS_START
    @property
    def elapsed(self):return time.perf_counter()-self.start
    def check(self):
        if self.seconds and self.elapsed>self.seconds:raise TimeoutError('Generation exceeded wall-time budget; no final CSV published')

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--job',type=Path,required=True);ap.add_argument('--budget',type=float,default=300)
    args=ap.parse_args();budget=Budget(args.budget);job=args.job
    config=yaml.safe_load((job/'config.yaml').read_text(encoding='utf-8'))
    layers,stats,bounds=generate_layers(job/'target.stl',config,budget);geometry_s=budget.elapsed
    jobs,robots,info=serial_lookahead(layers,bounds,config,budget);chosen='v21_serial';kind='legacy'
    candidates=[{'mode':chosen,'makespan_s':info['planned_makespan_s']}]
    if not args.budget or args.budget-budget.elapsed>60:
        other,rr,meta=plan_jobs(layers,bounds,config,budget,192.)
        candidates.append({'mode':'v21_grid_192','makespan_s':meta['planned_makespan_s']})
        if meta['planned_makespan_s']<info['planned_makespan_s']:jobs,robots,info,chosen=other,rr,meta,'v21_grid_192'
    remaining=args.budget-budget.elapsed if args.budget else 1000.
    cap=min(65.,remaining-max(35.,info['deposition_edges']*.000045))
    planner_note=None
    if cap>5:
        try:
            tracks,rr,meta=plan_continuous(layers,bounds,config,budget,192.,cap)
            candidates.append({'mode':'continuous_grid_192','makespan_s':meta['planned_makespan_s'],'planner_seconds':meta['planner_seconds']})
            if meta['planned_makespan_s']<info['planned_makespan_s']:jobs,robots,info,chosen,kind=tracks,rr,meta,'continuous_grid_192','continuous'
        except (PlanningDeadline,RuntimeError) as exc:
            planner_note=str(exc);print('V22 candidate not selected:',planner_note,flush=True)
    # Keep extra baseline variants only while the export reserve remains available.
    for pitch in [96.,384.]:
        if args.budget and args.budget-budget.elapsed<max(45.,info['deposition_edges']*.00005):break
        other,rr,meta=plan_jobs(layers,bounds,config,budget,pitch)
        mode=f'v21_grid_{pitch:g}';candidates.append({'mode':mode,'makespan_s':meta['planned_makespan_s']})
        if meta['planned_makespan_s']<info['planned_makespan_s']:jobs,robots,info,chosen,kind=other,rr,meta,mode,'legacy'
    exporter=export_continuous if kind=='continuous' else export_schedule
    exported=exporter(jobs,robots,config,job/'trajectory.csv',budget,info['deposition_edges'])
    result={'generator':'heuristic_v22','generation_s':budget.elapsed,'geometry_s':geometry_s,'budget_s':args.budget,
        'selected_schedule':chosen,'schedule_candidates':candidates,'continuous_planner_note':planner_note,
        'geometry_policy':'Unmodified V21 geometry generator; new assignments/travel/waits only','internal_quality_floor':.981,
        'config_sha256':hashlib.sha256((job/'config.yaml').read_bytes()).hexdigest(),'stl_sha256':hashlib.sha256((job/'target.stl').read_bytes()).hexdigest(),
        'python':sys.version,'platform':platform.platform(),'numpy':np.__version__,'shapely':shapely.__version__,'scipy':scipy.__version__,
        'layers':stats,**info,**exported}
    (job/'generation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)),encoding='utf-8')
    print(f'CSV READY: generation={result["generation_s"]:.3f}s makespan={exported["makespan_s"]:.3f}s strategy={chosen}',flush=True)
    print('Run official Validator separately; generation does not imply PASS.',flush=True)

if __name__=='__main__':main()
