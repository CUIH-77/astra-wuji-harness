"""DexJoCo-X Hanoi task layer on the fixed-camera dual YAM workcell."""
from pathlib import Path
import hashlib, json, secrets, sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from PIL import Image

HERE=Path(__file__).resolve()
ROOT=HERE.parents[2]
sys.path.insert(0,str(ROOT/'code/exp002_blind'))
from main import wc, save, digest, ids, frame, provenance, SIDES, FINGERS, CAMS
import main as core

OUT=ROOT/'results'/HERE.parent.name
XML=ROOT.parent/'agentic_active_vision/code/exp009_wuji_contact_skills/dependencies/dexjoco/simulator/dexjoco/sim/envs/xmls/benchmark7_v3_single_hand_hanoi_inspire_scene_wuji.xml'
WOOD=XML.parent/'table_arena/textures/light-wood.png'
DISKS=['hanoi_disk_'+s for s in ('small','medium','large')]
POSTS=['hanoi_post_'+s+'_site' for s in 'abc']
DT=.002

def scene(seed):
    cfg=wc.load_workcell_config()
    m0,d0,_=wc.build_workcell_model(cfg,False)
    cam=d0.cam('main')
    root=wc.scene_tree(cfg,include_preview_objects=False)
    world=root.find('worldbody')
    world.remove(world.find("body[@name='main_arm']"))
    world.remove(world.find("camera[@name='third_person']"))
    for parent in (root.find('actuator'),root.find('contact')):
        for node in list(parent):
            if node.get('name',node.get('body1','')).startswith('main_'):
                parent.remove(node)
    wc.add(world,'camera',name='main',pos=cam.xpos,
           xyaxes=cam.xmat.reshape(3,3).T[:2].flatten(),fovy=m0.cam('main').fovy[0])
    task=ET.parse(XML).getroot()
    for asset in task.findall('asset/*'):
        if asset.get('name','').startswith('hanoi_'):
            if asset.get('file'):
                asset.set('file',str((XML.parent/asset.get('file')).resolve()))
            root.find('asset').append(asset)
    board=task.find("worldbody/body[@name='hanoi_base']")
    x=np.random.default_rng(seed).uniform(.305,.355)
    board.set('pos',wc.vec([x,0,0]))
    world.append(board)
    for name,post in zip(DISKS,POSTS):
        body=task.find(f"worldbody/body[@name='{name}']")
        site=board.find(f"site[@name='{post}']")
        y=float(site.get('pos').split()[1])
        body.set('pos',wc.vec([x,y,.036+.02475]))
        world.append(body)
    xml=ET.tostring(root,encoding='unicode')
    m=mj.MjModel.from_xml_string(xml)
    d=mj.MjData(m)
    for side in SIDES:
        for j,angle in enumerate(cfg['home_deg'][side],1):
            if j==2: angle-=24  # clear the 216 mm pegs at reset
            name=f'{side}_joint{j}'
            d.joint(name).qpos[0]=d.actuator(name).ctrl[0]=np.radians(angle)
    mj.mj_forward(m,d)
    assert (m.nu,m.ncam,m.nq)==(52,3,73) and m.cam_bodyid[m.cam('main').id]==0
    assert m.opt.timestep==DT and all(m.body_gravcomp[m.body(n).id]==0 for n in DISKS)
    return m,d,hashlib.sha256(xml.encode()).hexdigest()

def observe(m,d,out):
    out.mkdir()
    state = {'task':'Right hand only. Transfer red onto blue, then yellow onto red on blue peg. Release. Table z=0 m, board deck 36 mm, post tops 216 mm, post diameter 16 mm. Yellow, red, blue square rings width 50,66,100 mm, height 49.5 mm each.',
             'format':'JSON side (left/right), xyz_m (world mount), rotvec_rad (absolute world from mount), hand_rad (20 absolute servo targets)',
             'cameras':{}, 'robot':{}}
    state['format']='List of world-frame absolute right mount and finger commands, see instructions.'
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    with mj.Renderer(m,480,640) as renderer:
        for name in CAMS:
            renderer.update_scene(d,camera=name,scene_option=opt)
            Image.fromarray(renderer.render()).save(out/(name+'.png'))
            c = d.cam(name)
            state['cameras'][name] = dict(origin_m=c.xpos, R_world_from_right_up_back=c.xmat.reshape(3,3),
                focal_px=240/np.tan(np.radians(m.cam(name).fovy[0]/2)), principal_px=[319.5,239.5])
    for side in SIDES:
        act = ids(m,side)
        j = m.actuator_trnid[act,0]
        p,r = frame(d,side)
        tips = [r.T@(d.body(side[0]+'_'+f+'_tip_sensor_frame').xpos-p) for f in FINGERS]
        state['robot'][side] = dict(xyz_m=p,rotvec_rad=Rotation.from_matrix(r).as_rotvec(),
            axes_local_at_reset=(d.xaxis[j[6:]]@r),anchors_local_m_at_reset=(d.xanchor[j[6:]]-p)@r,
            tip_frames_local_m=tips, joint_names=[m.joint(i).name for i in j],
            q_rad=d.qpos[m.jnt_qposadr[j]], ranges_rad=m.actuator_ctrlrange[act])
    save(out/'observation.json',state)


def reset(run):
    run.mkdir(parents=True)
    private=run/'private'
    private.mkdir()
    seed=secrets.randbits(63)
    m,d,sha=scene(seed)
    assert not any(c.dist < -1e-5 for c in d.contact)
    save(private/'scene.json',dict(seed=seed,sha=sha,environment=provenance(),
          assets={p.name:digest(p) for p in [XML,WOOD]},generator=digest(HERE)))
    (private/'generator.py').write_bytes(HERE.read_bytes())
    observe(m,d,run/'public')
    save(private/'public_hash.json',{p.name:digest(p) for p in (run/'public').iterdir()})

if __name__=='__main__' and sys.argv[1]=='new':
    reset(OUT/sys.argv[2])

def belongs(m,root):
    bodies={m.body(root).id}
    for b in range(1,m.nbody):
        if m.body_parentid[b] in bodies:
            bodies.add(b)
    return bodies


class Judge:
    """Terminal scoring, evaluated only on the private trace at 20 Hz."""
    def __init__(self):
        self.stable=self.released=self.bad=0
        self.last=''
        self.left=False

    def update(self,record):
        pos=np.array(record['xyz'])
        posts=np.array(record['posts'])
        distance=np.linalg.norm(pos[:,None,:2]-posts[None,:,:2],axis=-1)
        group=np.where(distance.min(axis=1)<=.04,distance.argmin(axis=1),-1)
        static=np.array(record['speed'])<=.35
        z0=record['deck']
        towers=[]
        violation=''
        for j in range(3):
            tower=sorted(np.flatnonzero(group==j).tolist(),key=lambda i:pos[i,2])
            towers.append(tower)
            if tower!=sorted(tower,reverse=True) and static[tower].all():
                if all(abs(pos[i,2]-z0-(k+.5)*.0495)<=.012 for k,i in enumerate(tower)):
                    violation=f'order_{j}'
                    break
        if not violation and static.all() and np.any((group<0)&(pos[:,2]<=z0+.06)):
            violation='off_post'
        self.bad=(self.bad+1 if violation==self.last else 1) if violation else 0
        self.last=violation
        self.left |= record['left']
        goal=(towers==[[],[],[2,1,0]] and static.all() and
              np.all(abs(pos[:,2]-z0-np.array([2.5,1.5,.5])*.0495)<=.012))
        self.stable=self.stable+1 if goal else 0
        self.released=self.released+1 if self.stable>=20 and not record['right'] else 0
        if self.left: return 'left_contact'
        if self.bad>=10: return violation
        if self.released>=20: return 'success'
        return 'pending'


def audit(m,d,disks,left,right,waypoint):
    pairs=[tuple(m.geom_bodyid[c.geom]) for c in d.contact]
    task=set(disks)|{m.body('hanoi_base').id}
    def touches(a,b):
        return any((i in a and j in b) or (j in a and i in b) for i,j in pairs)
    return dict(t=float(d.time),step=waypoint,xyz=d.xpos[disks].copy(),
                posts=[d.site(n).xpos.copy() for n in POSTS],
                deck=float(d.body('hanoi_base').xpos[2]+.036),
                speed=[float(np.linalg.norm(d.joint(n+'_joint').qvel)) for n in DISKS],
                right=touches(right,disks),left=touches(left,task),
                red_touch=touches(right,{disks[1]}),post_touch=touches(right,{m.body('hanoi_base').id}))


def parse(raw,m):
    def unique(items):
        if len(items)!=len(dict(items)):
            raise ValueError('duplicate key')
        return dict(items)
    ans=json.loads(raw,object_pairs_hook=unique)
    if set(ans)!={'steps','hands'} or not 1<=len(ans['steps'])<=48:
        raise ValueError('schema')
    actions=[]
    for sec,p,r,key in ans['steps']:
        if not .5<=sec<=5 or abs(sec*20-round(sec*20))>1e-6:
            raise ValueError('time')
        a=core.parse(json.dumps(dict(side='right',xyz_m=p,rotvec_rad=r,hand_rad=ans['hands'][key])),m)
        actions.append((sec,a))
    if sum(x[0] for x in actions)>96.00001:
        raise ValueError('horizon')
    return actions


def segment(m,guard,gd,act,prev,sec,a):
    j=m.actuator_trnid[act[:6],0]
    qa=m.jnt_qposadr[j]
    lo,hi=m.jnt_range[j].T
    rot=Rotation.from_rotvec(a['rotvec_rad'])
    def residual(q):
        gd.qpos[qa]=q
        mj.mj_kinematics(guard,gd)
        p,r=frame(gd,'right')
        return np.r_[10*(p-a['xyz_m']),(rot*Rotation.from_matrix(r).inv()).as_rotvec()]
    q=least_squares(residual,prev[2],bounds=(lo,hi),max_nfev=150).x
    e=residual(q)
    if np.linalg.norm(e[:3])>.015 or np.linalg.norm(e[3:])>np.pi/180:
        raise ValueError('IK')
    end=('move',sec,q,a['hand_rad'])
    for _,arm,hand in core.samples([prev,end],.01):
        gd.qpos[m.jnt_qposadr[m.actuator_trnid[act,0]]]=np.r_[arm,hand]
        mj.mj_forward(guard,gd)
        if any(c.dist<-.00001 for c in gd.contact):
            raise ValueError('preflight')
    return end


def simulate(m,d,actions,render):
    import copy
    # Task bodies excluded from guard; no task measurements in the joint controller.
    guard=copy.copy(m)
    for name in ['hanoi_base',*DISKS]:
        b=guard.body(name).id
        mask=guard.geom_bodyid==b
        guard.geom_contype[mask]=guard.geom_conaffinity[mask]=0
    gd=mj.MjData(guard)
    robot=m.jnt_qposadr[m.actuator_trnid[:,0]]
    gd.qpos[robot]=d.qpos[robot]
    arms=np.concatenate([ids(m,s)[:6] for s in SIDES])
    va=m.jnt_dofadr[m.actuator_trnid[arms,0]]
    act=ids(m,'right')
    ref=d.ctrl.copy()
    left,right=[belongs(m,s+'_arm') for s in SIDES]
    disks=[m.body(n).id for n in DISKS]
    trace=[]
    prev=('start',0,ref[act[:6]],ref[act[6:]])
    rejection=None
    tick=0
    render(m,d)
    for k,item in enumerate([*actions,None],1):
        try:
            end=segment(m,guard,gd,act,prev,*item) if item else ('hold',2.5,*prev[2:])
        except ValueError as exc:
            rejection=dict(step=k,reason=str(exc))
            break
        for _,q,h in core.samples([prev,end],DT):
            ref[act]=np.r_[q,h]
            d.ctrl[:]=ref
            d.ctrl[arms]+=(d.qfrc_bias[va]-d.qfrc_gravcomp[va])/m.actuator_gainprm[arms,0]
            mj.mj_step(m,d)
            tick+=1
            if tick%25==0:
                clone=copy.copy(d)
                mj.mj_forward(m,clone)
                trace.append(audit(m,clone,disks,left,right,k))
                if tick%100==0: render(m,clone)
        prev=end
    if any(w.number for w in d.warning) or not np.isfinite(d.qpos).all():
        raise RuntimeError('unstable dynamics')
    return trace,rejection


def evaluate(trace,rejection):
    judge=Judge()
    result='pending'
    used=[]
    for row in trace:
        used.append(row)
        result=judge.update(row)
        if result!='pending': break
    if result=='pending':result=rejection['reason'] if rejection else 'incomplete'
    return dict(outcome=result,passed=result=='success',samples=len(used),
                rejection=rejection,stable=judge.stable,released=judge.released,
                red_contact_s=sum(r['red_touch'] for r in used)/20,
                fixture_contact_s=sum(r['post_touch'] for r in used)/20,
                red_rise_mm=max([0.]+[1000*(r['xyz'][1][2]-.06075) for r in used]))


def submit(run):
    import imageio.v2 as imageio
    private=run/'private'
    meta=json.loads((private/'scene.json').read_text())
    assert provenance()==meta['environment']
    assert {p.name:digest(p) for p in (run/'public').iterdir()}==json.loads((private/'public_hash.json').read_text())
    m,d,sha=scene(meta['seed'])
    assert sha==meta['sha'] and meta['assets']=={p.name:digest(p) for p in [XML,WOOD]}
    raw=(run/'answer.json').read_bytes()
    with (private/'response.json').open('xb') as f:f.write(raw)
    (private/'executor.py').write_bytes(HERE.read_bytes())
    obs=json.loads((run/'public/observation.json').read_text())
    extra=digest(ROOT/'experiment'/HERE.parent.name/'axes.md') if 'axes_local_at_reset' in obs['robot']['right'] else None
    save(private/'execution.json',dict(sha256=digest(HERE),axes_prompt=extra,prompt=digest(ROOT/'experiment'/HERE.parent.name/'prompt.md'),
                                      answer=digest(run/'answer.json')))
    try:
        actions=parse(raw,m)
    except (KeyError,TypeError,ValueError,OverflowError) as exc:
        save(private/'report.json',dict(outcome='invalid',passed=False,error=str(exc)))
        return
    opt=mj.MjvOption()
    opt.geomgroup[3]=0
    with mj.Renderer(m,360,480) as renderer,imageio.get_writer(str(run/'replay.mp4'),fps=5,codec='libx264',macro_block_size=1) as writer:
        def render(m,d):
            images=[]
            for cam in CAMS:
                renderer.update_scene(d,camera=cam,scene_option=opt)
                images.append(renderer.render().copy())
            writer.append_data(np.hstack(images))
        trace,rejection=simulate(m,d,actions,render)
    report=evaluate(trace,rejection)
    save(private/'trace.json',trace)
    save(private/'report.json',report)
    print(report)

if __name__=='__main__' and sys.argv[1]=='submit':
    submit(OUT/sys.argv[2])

def retry(run):
    import shutil
    prev=json.loads((run/'private/report.json').read_text())
    if prev.get('samples')!=0 or prev.get('outcome') not in ('preflight','IK'):
        raise ValueError('only a rejected first command may be resubmitted')
    dest=run/'retry'
    dest.mkdir()
    (dest/'private').mkdir()
    for key in ('scene.json','public_hash.json','generator.py'):
        shutil.copy2(run/'private'/key,dest/'private'/key)
    shutil.copytree(run/'public',dest/'public')
    shutil.copy2(run/'retry.json',dest/'answer.json')
    save(dest/'feedback.json',dict(step=1,status='rejected',executed=False))
    submit(dest)

if __name__=='__main__' and sys.argv[1]=='retry':
    retry(OUT/sys.argv[2])
