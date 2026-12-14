"""Offline diagnosis of the first guard hit; never returned to a controller."""
from hanoi import *
import hanoi as env

def inspect(run):
    report=json.loads((run/'private/report.json').read_text())
    if report['outcome']!='preflight':return
    m,d,_=scene(json.loads((run/'private/scene.json').read_text())['seed'])
    actions=parse((run/'answer.json').read_bytes(),m)
    original=mj.mj_forward
    hits=[]
    def record(model,data):
        original(model,data)
        if model is m:return
        for c in data.contact:
            if c.dist<-.00001:
                hits.append(dict(bodies=[model.body(model.geom_bodyid[g]).name for g in c.geom],
                                 penetration_mm=-1000*c.dist))
    mj.mj_forward=record
    try:
        _,denial=simulate(m,d,actions,lambda *args:None)
    finally:
        mj.mj_forward=original
    assert hits and denial==report['rejection']
    save(run/'private/guard_hit.json',dict(source=digest(Path(__file__)),first=hits[0]))
    print(run,hits[0])

for key in sys.argv[1:]:
    inspect(OUT/key)
