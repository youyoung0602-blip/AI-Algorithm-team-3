"""Public official validation API with progress; does not change validation logic."""
from pathlib import Path
import sys
from waam_validator.pipeline import run_validation
from waam_validator.reporting.writers import render_console_summary

last={'stage':None,'percent':-1}
def progress(event):
    pct=int(event.stage_progress*100)//5*5
    if event.stage!=last['stage'] or pct>last['percent']:
        print(f'Official {event.stage}: {event.stage_progress:.1%} | {event.message}',flush=True)
        last.update(stage=event.stage,percent=pct)

result=run_validation(Path(sys.argv[1]),progress_callback=progress)
print(render_console_summary(result),flush=True)
raise SystemExit(0 if result.status=='PASS' else 1)
