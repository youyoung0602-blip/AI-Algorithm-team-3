"""Stdlib timing/report helper; the V20 algorithm and official Validator are unchanged."""
from pathlib import Path
from datetime import datetime
from zoneinfo import ZoneInfo
import csv,hashlib,html,importlib.metadata,importlib.util,json,os,platform,shutil,subprocess,sys,time

LIMIT_SECONDS=300.0

def stamp():return datetime.now(ZoneInfo('Asia/Seoul')).isoformat(timespec='seconds')
def digest(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def write_json(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')
def environment():
    cpu='unknown';mem='unknown'
    if Path('/proc/cpuinfo').exists():
        cpu=next((x.split(':',1)[1].strip() for x in Path('/proc/cpuinfo').read_text().splitlines() if x.startswith('model name')),'unknown')
    if Path('/proc/meminfo').exists():
        mem=next((x for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemTotal:')),'unknown')
    versions={}
    for name in ['numpy','shapely','trimesh','scipy','PyYAML','polars']:
        try:versions[name]=importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:versions[name]='not installed'
    try:colab_available=importlib.util.find_spec('google.colab') is not None
    except ModuleNotFoundError:colab_available=False
    return {'is_colab':bool(colab_available and Path('/content').exists()),
            'python':sys.version,'platform':platform.platform(),'cpu_model':cpu,'logical_cpus':os.cpu_count(),
            'cpu_affinity_count':len(os.sched_getaffinity(0)) if hasattr(os,'sched_getaffinity') else None,
            'memory':mem,'packages':versions}

def timed_process(command,cwd,env,log_path,limit=LIMIT_SECONDS):
    """Wall time includes process startup, imports, generation and output writing."""
    started=stamp();start=time.perf_counter();timeout=False;error=None;returncode=None
    with Path(log_path).open('w',encoding='utf-8') as log:
        try:
            proc=subprocess.Popen(command,cwd=str(cwd),env=env,stdout=log,stderr=subprocess.STDOUT)
            try:returncode=proc.wait(timeout=max(.001,limit-(time.perf_counter()-start)))
            except subprocess.TimeoutExpired:
                timeout=True;proc.kill();returncode=proc.wait()
        except OSError as exc:error=str(exc)
    elapsed=time.perf_counter()-start
    return {'started_at_kst':started,'finished_at_kst':stamp(),'generation_wall_s':elapsed,
            'generation_minutes':elapsed/60,'limit_s':limit,'within_5min':not timeout and elapsed<=limit,
            'generation_exit':returncode,'timeout':timeout,'launch_error':error}

def save_report(job,report):
    write_json(Path(job)/'evaluation.json',report)
    (Path(job)/'calculation_time.html').write_text(render_report(report),encoding='utf-8')

def generate(work,inputs,output_root,label):
    work=Path(work).resolve();inputs=Path(inputs).resolve();output_root=Path(output_root).resolve()
    job=output_root/label;job.mkdir(parents=True,exist_ok=False)
    for name in ['target.stl','config.yaml']:shutil.copy2(inputs/name,job/name)
    env=os.environ.copy();env.update(PYTHONIOENCODING='utf-8',PYTHONDONTWRITEBYTECODE='1')
    hardware=environment();write_json(job/'COLAB_HARDWARE.json',hardware)
    report={'algorithm':'heuristic_v22','model':label,'measurement_scope':'Generator process start to exit, including imports, paths, scheduling and CSV writing. Installation, upload/input copying and official validation excluded.',
            'runtime':hardware,'input_sha256':{n:digest(job/n) for n in ['target.stl','config.yaml']},
            'algorithm_sha256':{n:digest(work/n) for n in ['heuristic_v22.py','geometry_v21.py','scheduler_v20.py','geometry_v18.py','path_reduction.py','scheduler_v22.py']},
            'validator_status':'NOT_RUN','validation_wall_s':None,'official_makespan_s':None,'evaluation_pass':None}
    timing=timed_process([sys.executable,'-B','-X','utf8',str(work/'heuristic_v22.py'),'--job',str(job),'--budget',str(int(LIMIT_SECONDS))],work,env,job/'generation.log')
    report.update(timing)
    report['csv_generated']=(job/'trajectory.csv').is_file()
    report['generation_ok']=report['generation_exit']==0 and report['within_5min'] and report['csv_generated']
    if report['csv_generated']:report['trajectory_sha256']=digest(job/'trajectory.csv')
    if (job/'generation.json').exists():
        try:
            metadata=json.loads((job/'generation.json').read_text(encoding='utf-8'))
            report['planned_makespan_s']=metadata.get('makespan_s')
            report['selected_schedule']=metadata.get('selected_schedule')
        except json.JSONDecodeError:report['metadata_note']='Metadata incomplete; see generation log.'
    if not report['generation_ok']:report['evaluation_pass']=False
    save_report(job,report)
    return job,report

def validate(work,job,report):
    work=Path(work).resolve();job=Path(job).resolve()
    if not report['generation_ok']:
        report['validation_note']='Generation failed or exceeded 300 seconds; no successful evaluation claimed.'
        save_report(job,report);return report
    env=os.environ.copy();env.update(PYTHONPATH=str(work/'WAAM_Validator-main/src'),PYTHONIOENCODING='utf-8',PYTHONDONTWRITEBYTECODE='1')
    start=time.perf_counter()
    with (job/'validator.log').open('w',encoding='utf-8') as log:
        result=subprocess.run([sys.executable,'-B','-X','utf8',str(work/'validate_official.py'),str(job)],cwd=work,env=env,stdout=log,stderr=subprocess.STDOUT)
    report['validation_wall_s']=time.perf_counter()-start;report['validator_exit']=result.returncode
    summaries=sorted((job/'output').glob('*/summary.json'))
    if summaries:
        summary=json.loads(summaries[-1].read_text(encoding='utf-8'));shape=summary.get('shape') or {}
        report['validator_status']=summary.get('status','ERROR');report['official_makespan_s']=summary.get('schedule',{}).get('makespan_s')
        report['coverage']=shape.get('coverage');report['iou']=shape.get('iou');report['overfill_ratio']=shape.get('overfill_ratio')
        report['failed_layers']=shape.get('failed_layer_count');report['collisions']=(summary.get('collision') or {}).get('collision_event_count')
        layer_path=summaries[-1].parent/'layer_metrics.csv'
        minimum=None
        if layer_path.exists():
            with layer_path.open(encoding='utf-8-sig',newline='') as f:
                layer_values=[float(r['iou']) for r in csv.DictReader(f) if float(r['target_area_mm2'])>0]
            if layer_values:minimum=min(layer_values)
        report['min_layer_iou']=minimum
        report['quality_98_ok']=all([isinstance(shape.get('coverage'),(int,float)) and shape['coverage']>=.98,
            isinstance(shape.get('iou'),(int,float)) and shape['iou']>=.98,
            minimum is not None and minimum>=.98,
            isinstance(shape.get('overfill_ratio'),(int,float)) and shape['overfill_ratio']<=.03,
            shape.get('failed_layer_count',-1)==0,report['collisions']==0,(summary.get('reach') or {}).get('passed') is True])
        report['evaluation_pass']=report['generation_ok'] and result.returncode==0 and report['validator_status']=='PASS' and report['quality_98_ok']
        report['failure_reasons']=summary.get('failure_reasons',[])
    else:
        report['validator_status']='ERROR';report['evaluation_pass']=False
    save_report(job,report);return report

def render_report(r):
    esc=lambda x:html.escape(str(x))
    number=lambda x,d=2:'미측정' if x is None else f'{x:,.{d}f}'
    passed=r.get('evaluation_pass');color='#127448' if passed is True else '#b42318' if passed is False else '#8a5a00'
    status='전체 조건 충족' if passed is True else '실패 / 조건 미충족' if passed is False else 'CSV 생성 완료 · 공식 검증 전'
    limit='충족' if r['generation_ok'] else '시간 초과' if not r['within_5min'] else '생성 실패'
    runtime='Google Colab 실측' if r['runtime']['is_colab'] else '로컬 시험 · Colab 실측 아님'
    makespan=r.get('official_makespan_s');planned=r.get('planned_makespan_s')
    detail='공식 검증 전: 예정 Makespan '+number(planned)+'초' if makespan is None else '공식 Makespan '+number(makespan)+'초'
    pct=lambda x:'미검증' if x is None else f'{100*x:.4f}%'
    cpu=esc(r['runtime']['cpu_model'])
    return f'''<!doctype html><meta charset="utf-8"><section style="font-family:Arial,sans-serif;max-width:1000px;border:2px solid {color};border-radius:14px;padding:22px;background:#fff;color:#172b4d">
<div style="font-size:14px">{runtime} · 대표 알고리즘 v22 · 모델 {esc(r['model'])}</div>
<h2 style="margin:10px 0;color:{color}">{status}</h2>
<div style="display:flex;flex-wrap:wrap;gap:14px">
<div style="background:#eef4ff;border-radius:10px;padding:16px;min-width:260px"><b>계산 시간 (CSV 생성)</b><div style="font-size:34px;font-weight:bold">{number(r['generation_wall_s'])} 초</div><div style="font-size:21px">{number(r['generation_minutes'],4)} 분 / 5분</div><b>300초 기준: {limit}</b></div>
<div style="background:#f1f5f9;border-radius:10px;padding:16px;min-width:260px"><b>Makespan (공식 Validator)</b><div style="font-size:34px;font-weight:bold">{number(None if makespan is None else makespan/60,4)} 분</div><div>{detail}</div><b>Validator: {esc(r['validator_status'])}</b></div></div>
<table style="width:100%;border-collapse:collapse;margin-top:18px"><tr><th>Coverage ≥98%</th><th>IoU ≥98%</th><th>최저 층 IoU ≥98%</th><th>Overfill ≤3%</th><th>충돌</th></tr><tr style="text-align:center"><td>{pct(r.get('coverage'))}</td><td>{pct(r.get('iou'))}</td><td>{pct(r.get('min_layer_iou'))}</td><td>{pct(r.get('overfill_ratio'))}</td><td>{esc(r.get('collisions','미검증'))}</td></tr></table>
<p style="margin-bottom:0;font-size:13px">공식 검증 시간: {number(r.get('validation_wall_s'))}초 · 생성 타이머에서 제외<br>시작: {esc(r['started_at_kst'])}<br>종료: {esc(r['finished_at_kst'])}<br>CPU: {cpu} · 논리 CPU: {esc(r['runtime']['logical_cpus'])}<br>설치·업로드·입력 복사는 측정 전 수행. 생성 프로세스 시작부터 종료까지 경과 시간을 측정.</p></section>'''
