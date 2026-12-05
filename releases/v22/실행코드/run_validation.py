from pathlib import Path
import argparse,json,os,shutil,subprocess,sys,time

def stream(command,env,log):
    with log.open('w',encoding='utf-8') as f:
        p=subprocess.Popen(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8')
        for line in p.stdout:f.write(line);f.flush();print(line,end='',flush=True)
        return p.wait()

def main():
    root=Path(__file__).parent;ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True);ap.add_argument('--cases',default='01,02,03,04,05,06');ap.add_argument('--budget',type=float,default=300)
    ap.add_argument('--validator',type=Path,default=root/'WAAM_Validator-main');ap.add_argument('--generation-only',action='store_true')
    args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy();env.update(PYTHONPATH=str(args.validator.resolve()/'src'),PYTHONIOENCODING='utf-8',PYTHONDONTWRITEBYTECODE='1')
    results=[]
    for case in args.cases.split(','):
        job=args.out/case;job.mkdir(exist_ok=False)
        for name in ['target.stl','config.yaml']:shutil.copy2(args.validator/'tests'/case/name,job/name)
        print(f'=== {case}: GENERATION ===',flush=True);start=time.perf_counter()
        code=stream([sys.executable,'-B','-X','utf8',str(root/'heuristic_v22.py'),'--job',str(job),'--budget',str(args.budget)],env,job/'generation.log')
        elapsed=time.perf_counter()-start
        row={'case':case,'generation_exit':code,'generation_wall_s':elapsed,'within_budget':elapsed<=args.budget if args.budget else None}
        if code==0:
            row['generation']=json.loads((job/'generation.json').read_text(encoding='utf-8'))
            if not args.generation_only:
                print(f'=== {case}: OFFICIAL VALIDATOR (outside generation budget) ===',flush=True);start=time.perf_counter()
                row['validator_exit']=stream([sys.executable,'-B','-X','utf8',str(root/'validate_official.py'),str(job)],env,job/'validator.log')
                row['validator_wall_s']=time.perf_counter()-start
                reports=sorted((job/'output').glob('*/summary.json'))
                if reports:row['summary']=json.loads(reports[-1].read_text(encoding='utf-8'))
        results.append(row);(args.out/'RESULTS.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
    return 0 if all(r['generation_exit']==0 and r['within_budget'] and (args.generation_only or r.get('summary',{}).get('status')=='PASS') for r in results) else 1

if __name__=='__main__':
    awake=None
    if sys.platform=='win32':
        try:
            import ctypes
            awake=ctypes.windll.kernel32.SetThreadExecutionState;awake(0x80000001)
        except Exception:awake=None
    try:raise SystemExit(main())
    finally:
        if awake is not None:awake(0x80000000)
