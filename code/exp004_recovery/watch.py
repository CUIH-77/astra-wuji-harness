"""Bound a stalled response. Only signal this batch's matching app-server child."""
from protocol import *
from run import stamp,log
import subprocess,os,signal
def processes():
    result={}
    for row in subprocess.check_output(['ps','-ax','-o','pid=,ppid=,command='],text=True).splitlines():
        a=row.strip().split(None,2)
        if len(a)==3:result[int(a[0])]=(int(a[1]),a[2])
    return result
while len(list(BASE.glob('*/result.json')))<27:
    procs=processes()
    for key,*_ in jobs():
        run=BASE/key
        if not run.exists() or (run/'result.json').exists():continue
        inputs=sorted(run.glob('s???/input.json'))
        if not inputs:continue
        obs=inputs[-1]
        if time.time()-obs.stat().st_mtime<300 or (obs.parent/'response.txt').exists():continue
        for pid,(ppid,cmd) in procs.items():
            if 'codex app-server --stdio -c features.shell_tool=false' not in cmd:continue
            if not procs.get(ppid,(None,''))[1].endswith(str(HERE/'run.py')+' '+key):continue
            if processes().get(pid)!=(ppid,cmd) or (obs.parent/'response.txt').exists():continue
            log(BASE/'timeouts.jsonl',dict(time=stamp(),key=key,step=obs.parent.name,pid=pid))
            try:os.kill(pid,signal.SIGTERM)
            except ProcessLookupError:pass
    time.sleep(15)
