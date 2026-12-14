from protocol import *
from model import Model
import traceback,datetime,os
def stamp():return datetime.datetime.now().astimezone().isoformat()
def read(f):return json.loads(f.read_text())
def log(f,x):
    with f.open('a') as out:out.write(encode(x)+'\n')
def parse(raw):
    text=raw.strip()
    if text.startswith('```') and text.endswith('```'):
        text=text.split('\n',1)[-1].rsplit('```',1)[0]
    def unique(pairs):
        if len(pairs)!=len(dict(pairs)):raise ValueError()
        return dict(pairs)
    try:return json.loads(text,object_pairs_hook=unique,parse_constant=lambda s:None)
    except Exception:return None
def recover(s,run):
    rows=[]
    for file in sorted(run.glob('s???/record.json')):
        row=read(file)
        info,_,_=s.step(row['action'])
        with np.load(file.parent/'path.npz') as a:
            np.testing.assert_array_equal(s.state(),a['state'])
        assert info['outcome']==row['outcome']
        rows.append(row)
    return rows

def one(key,task,phase,seed):
    run=BASE/key
    run.mkdir(exist_ok=True)
    if (run/'result.json').exists():return
    config=read(BASE/'batch.json')
    for file,sha in config['sources'].items():
        assert digest(ROOT/file)==sha,file
    s=Sim(task,phase,seed)
    prompt0=prompt(task,phase)
    if not (run/'scene.xml').exists():
        (run/'scene.xml').write_text(s.xml)
        (run/'prompt.txt').write_text(prompt0)
        np.save(run/'reset.npy',s.state())
    assert s.xml==(run/'scene.xml').read_text()
    rows=recover(s,run)
    m=None
    try:
        if not rows or rows[-1]['outcome']=='pending':
            m=Model()
        startfile=run/'start.json'
        if not startfile.exists():save(startfile,dict(time=now(),date=stamp(),model=m.name))
        origin=read(startfile)['time']
        if rows:log(run/'interruptions.jsonl',dict(restart=stamp(),prior=len(rows),gap=now()-origin-rows[-1]['elapsed']))
        startnow=now()
        first=True
        while len(rows)<LIMIT and (not rows or rows[-1]['outcome']=='pending'):
            k=len(rows)+1
            f=run/f's{k:03}'
            if f.exists():f.rename(run/('interrupted_'+f.name+'_'+str(time.time_ns())))
            f.mkdir()
            t0=now()
            obs,ims=s.observe(first)
            public=dict(step=k,remaining_including_this=LIMIT+1-k,feedback=rows[-1]['public'] if rows else 'reset',state=obs)
            save(f/'input.json',public)
            for name,b in zip(CAMS,ims):(f/(name+'.jpg')).write_bytes(b)
            message=encode(public)
            if first:
                history=[dict(action=r['action'],feedback=r['public']) for r in rows]
                message=prompt0+'\n'+('Recovered public history:'+encode(history)+'\n' if history else '')+message
            if first:log(run/'threads.jsonl',dict(step=k,thread=m.thread,model=m.name))
            t1=now()
            raw=m.act(message,ims)
            t2=now()
            (f/'response.txt').write_text(raw)
            action=parse(raw)
            info,arrays,events=s.step(action)
            t3=now()
            save(f/'private.json',events)
            np.savez_compressed(f/'path.npz',state=s.state(),**arrays)
            if k==LIMIT and info['outcome']=='pending':info['outcome']='budget'
            feedback={i:info[i] for i in ['status','reason','duration'] if i in info}
            save(f/'receipt.json',feedback)
            t4=now()
            rec=dict(step=k,action=action,public=feedback,**info,elapsed=t4-origin,
                     observation=t1-t0,roundtrip=t2-t1,persist=t4-t3,
                     monotonic=[t0,t1,t2,t3-info['execution'],t3,t4],date=stamp())
            save(f/'record.json',rec)
            rows.append(rec)
            first=False
            print(stamp(),key,k,info['status'],info.get('reason',''),info['outcome'],round(rec['elapsed'],1),flush=True)
        last=rows[-1]
        total=last['elapsed']
        sim=sum(r['duration'] for r in rows)
        physics=sum(r['physics'] for r in rows)
        outcome=last['outcome'] if last['outcome']!='pending' else 'budget'
        save(run/'result.json',dict(key=key,task=task,phase=phase,seed=seed,model=read(startfile)['model'],
            outcome=outcome,success=outcome=='success',steps=len(rows),elapsed=total,
            realtime=total-physics+sim,physics=physics,sim=sim,
            **{name:sum(r[name] for r in rows) for name in ['roundtrip','check','observation','execution','persist']}))
    finally:
        if m:m.close()
        s.close()
if __name__=='__main__':
    key=sys.argv[1]
    one(*next(j for j in jobs() if j[0]==key))
