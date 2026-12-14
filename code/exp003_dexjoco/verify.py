"""Terminal integrity tests. Synthetic records check the scoring rules only."""
from hanoi import *

def verify(run):
    meta=json.loads((run/'private/scene.json').read_text())
    m,d,sha=scene(meta['seed'])
    assert sha==meta['sha']
    trace,denial=simulate(m,d,[],lambda *x:None)
    assert denial is None and len(trace)==50
    assert evaluate(trace,None)['outcome']=='incomplete'
    assert not any(r['left'] or r['right'] or r['post_touch'] for r in trace)
    drift=max(np.linalg.norm(r['xyz']-trace[0]['xyz'],axis=1).max() for r in trace)
    assert drift<.004
    rec=dict(trace[0],speed=[0]*3)
    xyz=np.tile(rec['posts'][2],(3,1))
    xyz[:,2]=rec['deck']+np.array([2.5,1.5,.5])*.0495
    good=dict(rec,xyz=xyz)
    assert not evaluate([good]*38,None)['passed']
    assert evaluate([good]*39,None)['passed']
    for field in ('left','right'):
        assert not evaluate([dict(good,**{field:True})]*50,None)['passed']
    assert evaluate([dict(good,xyz=xyz[::-1])]*10,None)['outcome']=='order_2'
    assert not evaluate([dict(good,speed=[.4,0,0])]*50,None)['passed']
    tests=[]
    for folder in [run,run/'retry']:
        if not folder.exists():continue
        m,d,_=scene(meta['seed'])
        raw=(folder/'answer.json').read_bytes()
        assert raw==(folder/'private/response.json').read_bytes()
        rows,reject=simulate(m,d,parse(raw,m),lambda *args:None)
        report=evaluate(rows,reject)
        assert report==json.loads((folder/'private/report.json').read_text())
        assert json.loads(json.dumps(rows,default=lambda x:x.tolist()))==json.loads((folder/'private/trace.json').read_text())
        tests.append(len(rows))
    dest=run/'verification'
    dest.mkdir()
    save(dest/'checks.json',dict(source=digest(Path(__file__)),executor=digest(HERE),idle_max_drift_mm=drift*1000,
           replay_samples=tests,scoring_checks=True))
    print(run.name,tests,drift*1000)

if __name__=='__main__':
    verify(OUT/sys.argv[1])
