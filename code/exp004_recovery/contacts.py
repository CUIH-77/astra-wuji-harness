"""Post-run contact audit. Does not produce any action or change trial outcomes."""
from protocol import *
from run import read
from report import csvout
def diagnose(run,t,p,seed):
    s=Sim(t,p,seed)
    judge=s.judge
    original=judge.tick
    rows=[]
    first=None
    w=np.zeros(6)
    def tick(m,d):
        nonlocal first
        original(m,d)
        for idx,c in enumerate(d.contact):
            i,j=m.geom_bodyid[c.geom]
            if j in judge.parts:i,j=j,i
            if i not in judge.parts or j not in judge.robot['left']:continue
            mj.mj_contactForce(m,d,idx,w)
            if first is None:first=d.time
            rows.append(dict(key=run.name,step=step,t=float(d.time),object=m.body(i).name,link=m.body(j).name,
                         normal_N=float(w[0]),penetration_mm=float(-c.dist*1000)))
    judge.tick=tick
    for f in sorted(run.glob('s???/record.json')):
        r=read(f);step=r['step']
        info,_,_=s.step(r['action'])
        with np.load(f.parent/'path.npz') as orig:np.testing.assert_array_equal(s.state(),orig['state'])
    meta=dict(key=run.name,first=first,samples=len(set(round(r['t'],5) for r in rows)),parts=sorted(set(r['link'] for r in rows)),objects=sorted(set(r['object'] for r in rows)),peak_N=max((r['normal_N'] for r in rows),default=0.),source=digest(Path(__file__)))
    save(run/'left_audit.json',meta)
    csvout(run/'left_contact.csv',rows)
    print(meta,flush=True)
for key,t,p,seed in jobs():
    r=BASE/key
    if (r/'result.json').exists() and read(r/'result.json')['outcome']=='left_contact' and not (r/'left_audit.json').exists():diagnose(r,t,p,seed)
