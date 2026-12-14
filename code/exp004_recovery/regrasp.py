"""Post-hoc loss of elevated hand contact, never provided as feedback."""
from report import *
def find(run,t,p,seed):
    s=Sim(t,p,seed)
    m,d=s.m,s.d
    arms=s.judge.robot['left']|s.judge.robot['right']
    objs={'hammer':['hammer_body'],'bucket':['boxed_food_0','bucket'],'hanoi':[H.DISKS[1],H.DISKS[0]]}[t]
    parts={n:H.belongs(m,n) for n in objs}
    start={n:float(d.body(n).xpos[2]) for n in objs}
    held=set()
    openloss={}
    losses=[]
    for file in sorted(run.glob('s???/record.json')):
        r=read(file)
        if r['status']!='executed':continue
        with np.load(file.parent/'path.npz') as data:
            pose=data['frames'][-1]
        d.qpos[:]=pose[:m.nq]
        d.mocap_pos[:]=pose[m.nq:].reshape(-1,3)
        mj.mj_forward(m,d)
        touching=set()
        for c in d.contact:
            i,j=m.geom_bodyid[c.geom]
            if i in arms:touching.add(j)
            if j in arms:touching.add(i)
        for obj in objs:
            contact=bool(touching&parts[obj])
            x=d.body(obj).xpos
            h=x[2]-start[obj]
            if contact and h>.03:
                held.add(obj)
                if obj in openloss:
                    loss=openloss.pop(obj)
                    loss.update(regained_step=r['step'],steps=r['step']-loss['lost_step'],elapsed_s=round(r['elapsed']-loss['lost_time'],2))
            if obj not in held or contact:continue
            correct=False
            if t=='bucket' and obj=='boxed_food_0':
                correct=bucket_inside(d.site_xpos[s.judge.sites],d.xipos[m.body(obj).id])
            if t=='hanoi':
                correct=(np.linalg.norm(x[:2]-d.site(H.POSTS[2]).xpos[:2])<=.04 and
                         abs(x[2]-(.11025 if obj==H.DISKS[1] else .15975))<=.012)
            if correct or r['outcome']=='success':held.remove(obj);continue
            if h<.02:
                loss=dict(key=run.name,object=obj,lost_step=r['step'],lost_time=r['elapsed'],regained_step=None,steps=None,elapsed_s=None)
                openloss[obj]=loss
                losses.append(loss)
                held.remove(obj)
    s.close()
    return losses
events=[]
for key,t,p,seed in jobs():
    run=BASE/key
    if (run/'verification.json').exists():
        output=run/'offline_regrasp.json'
        if not output.exists() or read(output)['source']!=digest(Path(__file__)):
            save(output,dict(source=digest(Path(__file__)),events=find(run,t,p,seed)))
        events+=read(output)['events']
csvout(BASE/'regrasp.csv',events)
print(len(events),'drops',sum(bool(r['steps']) for r in events),'regained')
