"""Run complete six-case generation and independent official validation.

No source/config edits; generator and validator durations measured separately.
The validator source is deliberately a supplied unchanged repository checkout.
"""
from pathlib import Path
import argparse,hashlib,json,os,shutil,subprocess,sys,time

def main():
    root=Path(__file__).parent
    ap=argparse.ArgumentParser();ap.add_argument('--validator',type=Path,default=root/'WAAM_Validator-main')
    ap.add_argument('--out',type=Path,default=root/'runs_all');ap.add_argument('--cases',default='01,02,03,04,05,06')
    ap.add_argument('--budget',type=float,default=300);args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy();env['PYTHONPATH']=str(args.validator.resolve()/'src');env['PYTHONIOENCODING']='utf-8';env['PYTHONDONTWRITEBYTECODE']='1'
    rows=[]
    for case in args.cases.split(','):
        job=args.out/case;job.mkdir(exist_ok=True)
        for name in ['target.stl','config.yaml']:shutil.copy2(args.validator/'tests'/case/name,job/name)
        print(f'=== {case}: GENERATION ===',flush=True)
        started=time.perf_counter()
        with (job/'generation.log').open('w',encoding='utf-8') as log:
            proc=subprocess.Popen([sys.executable,'-B','-X','utf8',str(root/'heuristic_v18.py'),'--job',str(job),'--budget',str(args.budget)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8',env=env)
            for line in proc.stdout:log.write(line);log.flush();print(line,end='',flush=True)
            code=proc.wait()
        seconds=time.perf_counter()-started
        row={'case':case,'generation_exit':code,'generation_wall_s':seconds,'budget_s':args.budget,'within_budget':seconds<=args.budget if args.budget else None}
        if code==0:
            row['generation']=json.loads((job/'generation.json').read_text(encoding='utf-8'))
            print(f'=== {case}: OFFICIAL VALIDATOR (outside generation budget) ===',flush=True)
            started=time.perf_counter()
            p=subprocess.run([sys.executable,'-B','-X','utf8','-m','waam_validator.cli','run',str(job)],env=env,capture_output=True,text=True,encoding='utf-8')
            row.update(validator_exit=p.returncode,validator_wall_s=time.perf_counter()-started)
            (job/'validator.log').write_text(p.stdout+p.stderr,encoding='utf-8');print(p.stdout+p.stderr,flush=True)
            summaries=sorted((job/'output').glob('*/summary.json'))
            if summaries:row['summary']=json.loads(summaries[-1].read_text(encoding='utf-8'))
        rows.append(row)
        (args.out/'RESULTS.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    print('ALL CASES FINISHED',flush=True)
    return 0 if all(r.get('summary',{}).get('status')=='PASS' and r['within_budget'] for r in rows) else 1

if __name__=='__main__':
    # Keep Windows awake only while this run is active; restore on exit.
    # Colab/Linux does not use this and all time measurements remain wall time.
    awake=None
    if sys.platform=='win32':
        try:
            import ctypes
            awake=ctypes.windll.kernel32.SetThreadExecutionState
            awake(0x80000001)
        except Exception:awake=None
    try:
        raise SystemExit(main())
    finally:
        if awake is not None:awake(0x80000000)
