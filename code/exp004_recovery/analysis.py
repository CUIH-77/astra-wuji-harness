"""Offline task milestones, paired cost and recovery. Reads only sealed episodes."""
from report import *
import xml.etree.ElementTree as ET
def physical(run,e):
    t=e['task']
    key=e['key']
    stats={'key':key}
    measurements=[]
    for rec in sorted(run.glob('s???/record.json')):
        r=read(rec)
        vals=read(rec.parent/'private.json')
        if not vals:continue
        x={'step':r['step'],'elapsed':r['elapsed']}
        if t=='hammer':
            with np.load(rec.parent/'path.npz') as path:
                # The only free joint in the hammer scene precedes no other joint.
                z=path['frames'][:,54]
            x['tool']=float(z[-1])
            x['depth']=max(v.get('depth',0.) for v in vals)
        if t=='bucket':
            valid=[v for v in vals if 'inside' in v]
            if not valid:continue
            x['inside']=valid[-1]['inside']
            x['inside_any']=any(v['inside'] for v in valid)
            x['lift']=max([v['lift'] for v in valid if v['inside']]+[0.])
            x['food']=valid[-1]['food'][2]
        if t=='hanoi':
            valid=[v for v in vals if 'xyz' in v]
            if not valid:continue
            a=np.array([v['xyz'] for v in valid])
            x['red']=a[-1,1,2]
            x['yellow']=a[-1,0,2]
            x['red_peak']=a[:,1,2].max()
            x['yellow_peak']=a[:,0,2].max()
            x['placed']=bool(np.linalg.norm(a[-1,1,:2]-a[-1,2,:2])<=.04 and abs(x['red']-.11025)<=.012 and abs(a[-1,2,1]+.208)<.04)
            x['full']=max(v['static'] for v in valid)
        measurements.append(x)
    losses=[]
    def loss(name,flag):
        active=False
        lost=None
        for r in measurements:
            reached=flag(r)
            if active and not reached:
                lost=dict(key=key,milestone=name,lost_step=r['step'],lost_time=r['elapsed'],reached_again=None,steps=None,seconds=None)
                losses.append(lost)
            if reached and lost:
                lost.update(reached_again=r['step'],steps=r['step']-lost['lost_step'],seconds=round(r['elapsed']-lost['lost_time'],2))
                lost=None
            active=reached
    def peak(k):
        return round(1000*max([x[k] for x in measurements]+[0]),2)
    if t=='bucket':
        stats.update(inside_any=any(x['inside_any'] for x in measurements),inside_steps=sum(x['inside'] for x in measurements),peak_loaded_lift_mm=peak('lift'))
        loss('food_inside',lambda x:x['inside'])
    if t=='hammer':
        stats.update(peak_tool_center_z_mm=peak('tool'),nail_mm=peak('depth'))
        loss('hammer_center_over_130mm',lambda x:x['tool']>.13)
    if t=='hanoi':
        stats.update(red_peak_z_mm=peak('red_peak'),yellow_peak_z_mm=peak('yellow_peak'),
                     red_at_target_steps=sum(x['placed'] for x in measurements),assembled=any(x['full']>0 for x in measurements))
        loss('red_on_blue_geometry',lambda x:x['placed'])
    return stats,losses
def analyze():
    stats=[];losses=[];rows={}
    for key,t,p,seed in jobs():
        run=BASE/key
        if not (run/'result.json').exists():continue
        e=read(run/'result.json')
        cache=run/'offline_metrics.json'
        if cache.exists() and read(cache)['code']==digest(Path(__file__)):
            data=read(cache)
        else:
            info,ls=physical(run,e)
            data=dict(stats=info,losses=ls,code=digest(Path(__file__)))
            save(cache,data)
        stats.append(data['stats']);losses.extend(data['losses'])
        rows[t,seed,p]=e
    csvout(BASE/'milestones.csv',stats)
    csvout(BASE/'progress_recovery.csv',losses)
    paired=[]
    cfg=read(BASE/'batch.json')
    for t in TASKS:
        for a,b in [(1,2),(2,3),(1,3)]:
            keys=[s for s in cfg['seeds'][t] if (t,s,a) in rows and (t,s,b) in rows]
            pairs=[(rows[t,s,a],rows[t,s,b]) for s in keys]
            both=[(i,j) for i,j in pairs if i['success'] and j['success']]
            paired.append(dict(task=t,comparison=f'P{b}-P{a}',pairs=len(pairs),both_success=len(both),
                 success_count_delta=sum(int(j['success'])-int(i['success']) for i,j in pairs),
                 steps_delta_on_both=val([j['steps']-i['steps'] for i,j in both]),
                 elapsed_delta_on_both=val([j['elapsed']-i['elapsed'] for i,j in both])))
    csvout(BASE/'paired.csv',paired)
    print(len(rows),'completed',len(losses),'losses',sum(x['steps'] is not None for x in losses),'recovered')
if __name__=='__main__':analyze()
