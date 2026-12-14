from protocol import *
from run import stamp,log
import subprocess as sp,threading,concurrent.futures as cf,fcntl
def worker(job):
    key=job[0]
    folder=BASE/key
    for attempt in range(8):
        if (folder/'result.json').exists():return
        with (BASE/(key+'.log')).open('a') as out:
            r=sp.run([sys.executable,'-B',str(HERE/'run.py'),key],stdout=out,stderr=sp.STDOUT)
        if r.returncode==0:break
        log(BASE/'errors.jsonl',dict(time=stamp(),key=key,attempt=attempt,exit=r.returncode))
        time.sleep(min(300,10*2**attempt))
    if (folder/'result.json').exists():
        with (BASE/(key+'.log')).open('a') as out:
            sp.run([sys.executable,'-B',str(HERE/'replay.py'),key],stdout=out,stderr=sp.STDOUT)
if __name__=='__main__':
    with (BASE/'run.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with cf.ThreadPoolExecutor(max_workers=3) as pool:
            futures=[pool.submit(worker,j) for j in jobs()]
            while futures:
                if (HERE/'report.py').exists():sp.run([sys.executable,'-B',str(HERE/'report.py')])
                done,waiting=cf.wait(futures,timeout=45,return_when=cf.FIRST_COMPLETED)
                for f in done:f.result()
                futures=list(waiting)
        if (HERE/'report.py').exists():sp.run([sys.executable,'-B',str(HERE/'report.py')])
