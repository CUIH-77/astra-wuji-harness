import sys, json, secrets, hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
SRC=Path(__file__).resolve()
ROOT=SRC.parents[2]
import main as core
from main import wc, save, digest, ids, frame, R, SIDES, FINGERS, CAMS, Image
OUT=ROOT/'results'/SRC.parent.name
# Dimensions specified independently of any task state, SI half sizes.
OBJECTS=[
 ('box',[.018,.018,.018],'36 mm cube'),
 ('cylinder',[.021,.040],'upright cylinder diameter 42 mm height 80 mm'),
 ('box',[.032,.019,.03],'rectangular box 64 x 38 mm footprint, height 60 mm')]
def scene(seed,i):
    cfg = wc.load_workcell_config()
    # Calibrate against the unloaded camera carrier at the specified home.
    m0, d0, _ = wc.build_workcell_model(cfg, False)
    cam = d0.cam('main')
    rng = np.random.default_rng(seed)
    kind,size,_=OBJECTS[i//2]
    cfg['preview_objects'] = [dict(name='block', type=kind,
        pos=[rng.uniform(.30,.36), (-1)**i*rng.uniform(.085,.13), size[-1]],
        yaw_deg=rng.uniform(-15,15), size=size, mass=.05, rgba=[.89,.26,.08,1])]
    root = wc.scene_tree(cfg)
    world = root.find('worldbody')
    world.remove(world.find("body[@name='main_arm']"))
    world.remove(world.find("camera[@name='third_person']"))
    for parent in (root.find('actuator'), root.find('contact')):
        for node in list(parent):
            if node.get('name', node.get('body1','')).startswith('main_'):
                parent.remove(node)
    wc.add(world, 'camera', name='main', pos=cam.xpos,
           xyaxes=cam.xmat.reshape(3,3).T[:2].flatten(), fovy=m0.cam('main').fovy[0])
    xml = ET.tostring(root, encoding='unicode')
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    for side in SIDES:
        for i, angle in enumerate(cfg['home_deg'][side],1):
            name = f'{side}_joint{i}'
            d.joint(name).qpos[0] = d.actuator(name).ctrl[0] = np.radians(angle)
    mj.mj_forward(m,d)
    assert m.nu == 52 and m.ncam == 3 and m.cam_bodyid[m.cam('main').id] == 0
    return m,d,hashlib.sha256(xml.encode()).hexdigest()


def observe(m,d,out,i,feedback=None):
    out.mkdir()
    state = {'task':'Grasp and lift orange '+OBJECTS[i//2][2]+' (50 g), table z=0.',
             'format':'JSON side (left/right), xyz_m (world mount), rotvec_rad (absolute world from mount), hand_rad (20 absolute servo targets)',
             'cameras':{}, 'robot':{}}
    if feedback is not None: state['feedback']=feedback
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
        state['robot'][side] = dict(xyz_m=p,rotvec_rad=R.from_matrix(r).as_rotvec(),
            tip_frames_local_m=tips, joint_names=[m.joint(i).name for i in j],
            q_rad=d.qpos[m.jnt_qposadr[j]], ranges_rad=m.actuator_ctrlrange[act])
    save(out/'observation.json',state)


def generate(run):
    run.mkdir(parents=True)
    (run/'private').mkdir()
    (run/'public').mkdir()
    (run/'answers').mkdir()
    save(run/'private/environment.json',core.provenance())
    (run/'private/generator.py').write_bytes(SRC.read_bytes())
    for i in range(6):
        seed=secrets.randbits(63)
        m,d,sha=scene(seed,i)
        p=run/'public'/str(i)
        observe(m,d,p,i)
        save(run/'private'/f'{i}.json',dict(seed=seed,sha=sha,inputs={x.name:digest(x) for x in p.iterdir()}))

if __name__=='__main__' and sys.argv[1]=='new':
    generate(OUT/sys.argv[2])

def parse(raw,m,mode):
    def unique(items):
        if len(dict(items))!=len(items):
            raise ValueError('duplicate')
        return dict(items)
    a=json.loads(raw,object_pairs_hook=unique)
    if not isinstance(a,dict):
        raise ValueError('schema')
    if mode=='46':
        if 'pre_rad' not in a:
            raise ValueError('missing pre')
        pre=a.pop('pre_rad')
        a=core.parse(json.dumps(a),m)
        alt={k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in a.items()}
        return a,core.parse(json.dumps(dict(alt,hand_rad=pre)),m)['hand_rad']
    return core.parse(raw,m),None


def load_scene(run,i):
    meta=json.loads((run/'private'/f'{i}.json').read_text())
    assert meta['inputs']=={x.name:digest(x) for x in (run/'public'/str(i)).iterdir()}
    assert core.provenance()==json.loads((run/'private/environment.json').read_text())
    m,d,sha=scene(meta['seed'],i)
    assert meta['sha']==sha
    return m,d


def public_force(m,d,side):
    sensors={m.body(side[0]+'_'+f+'_'+suffix).id:i for i,f in enumerate(FINGERS)
             for suffix in ('distal','tip_sensor_frame')}
    wrist=m.body(side[0]+'_wrist').id
    own={wrist}
    for b in range(wrist+1,m.nbody):
        if m.body_parentid[b] in own:
            own.add(b)
    v=np.zeros(5)
    w=np.zeros(6)
    for k,c in enumerate(d.contact):
        b1,b2=m.geom_bodyid[c.geom]
        if b1 in own and b2 in own:
            continue
        for b in (b1,b2):
            if b in sensors:
                mj.mj_contactForce(m,d,k,w)
                v[sensors[b]]+=max(w[0],0)
    return v


def correction(m,d,a,path):
    # The first three phases are replayed exactly. Only the remaining commands change.
    side=a['side']
    act=ids(m,side)
    j=m.actuator_trnid[act[:6],0]
    qa=m.jnt_qposadr[j]
    lo,hi=m.jnt_range[j].T
    g=mj.MjData(m)
    new=path[:4]
    q=new[-1][2]
    for name,seconds,z in [('adjust',1.,0),('lift',1.6,.10),('hold',1.5,.10)]:
        def residual(x):
            g.qpos[qa]=x
            mj.mj_kinematics(m,g)
            p,r=frame(g,side)
            return np.r_[10*(p-a['xyz_m']-[0,0,z]),
                         (R.from_rotvec(a['rotvec_rad'])*R.from_matrix(r).inv()).as_rotvec()]
        q=core.least_squares(residual,q,bounds=(lo,hi),max_nfev=150).x
        e=residual(q)
        if np.linalg.norm(e[:3])>.015 or np.linalg.norm(e[3:])>np.pi/180:
            raise ValueError('IK '+name)
        new.append((name,seconds,q,a['hand_rad']))
    core.guard(m,d,act,new)
    return new

def execute(m,d,a,out,path,i,feedback=None):
    side = a['side']
    act = ids(m,side)
    arms = np.concatenate([ids(m,s)[:6] for s in SIDES])
    va = m.jnt_dofadr[m.actuator_trnid[arms,0]]
    ref = d.ctrl.copy()
    target = m.geom('block_geom').id
    tips = {m.body(side[0]+'_'+f+'_'+suffix).id:i for i,f in enumerate(FINGERS)
            for suffix in ('distal','tip_sensor_frame')}
    trace = []
    ends = {}
    w = np.zeros(6)
    # Audit is write-only during this fixed trajectory.
    for phase,q,h in core.samples(path,m.opt.timestep):
        if phase=='lift' and feedback is not None and not feedback.exists():
            # Clone for synchronized public observation without changing the rollout.
            import copy
            clone=copy.copy(d)
            mj.mj_forward(m,clone)
            observe(m,clone,feedback,i,dict(status='closed',side=side,
                        fingertip_force_N=public_force(m,clone,side)))
        ref[act] = np.r_[q,h]
        d.ctrl[:] = ref
        d.ctrl[arms] += (d.qfrc_bias[va]-d.qfrc_gravcomp[va])/m.actuator_gainprm[arms,0]
        mj.mj_step(m,d)
        forces = np.zeros(5)
        external = 0.
        pen = 0.
        for contact_id,c in enumerate(d.contact):
            if target in c.geom:
                other = c.geom[1] if c.geom[0]==target else c.geom[0]
                mj.mj_contactForce(m,d,contact_id,w)
                b = m.geom_bodyid[other]
                if b in tips:
                    forces[tips[b]] += max(w[0],0)
                elif b==0:
                    external += max(w[0],0)
            else:
                pen = max(pen,-c.dist)
        p,r = frame(d,side)
        trace.append([d.time,*d.body('block').xpos,*forces,external,pen,*p,
                      (R.from_matrix(r)*R.from_rotvec(a['rotvec_rad']).inv()).magnitude(),
                      *d.qpos[m.jnt_qposadr[m.actuator_trnid[act[6:],0]]]])
        ends[phase] = len(trace)
    t = np.array(trace)
    np.savez_compressed(out/'audit.npz',trace=t)
    if not np.isfinite(t).all() or any(warning.number for warning in d.warning):
        raise ValueError('unstable physics')
    close = t[ends.get('adjust',ends['close'])-1]
    hold = t[ends['lift']:]
    rise = t[:,3]-t[0,3]
    opposed = (hold[:,4]>.05)&(hold[:,5:9].max(axis=1)>.05)
    return dict(status='executed',phase_ends=ends,
        mount_error_mm=1000*np.linalg.norm(close[11:14]-a['xyz_m']),
        rotation_error_deg=np.degrees(close[14]),
        finger_mae_rad=np.mean(abs(close[15:]-a['hand_rad'])),
        peak_tip_N=t[:,4:9].max(axis=0), dual_contact_s=float(.002*np.sum((t[:,4]>.05)&(t[:,5:9].max(axis=1)>.05))), close_tip_N=close[4:9],
        peak_rise_mm=1000*rise.max(), hold_min_rise_mm=1000*rise[-len(hold):].min(),
        hold_thumb_and_other_fraction=opposed.mean(), max_nonblock_penetration_mm=t[:,10].max()*1000,
        passed=bool(np.all(opposed)&np.all(hold[:,9]<1e-4)&np.all(rise[-len(hold):]>=.05)&(t[:,10].max()<.001)))


def trial(run,base,i,mode,feedback=None):
    m,d=load_scene(run,i)
    out=base/f'{i}_{mode}'
    out.mkdir()
    answer=run/'answers'/f'{i}_{mode}.json'
    raw=answer.read_bytes()
    (out/'raw.json').write_bytes(raw)
    try:
        if mode=='fix':
            initial=run/'private/first'/f'{i}_46'
            status=json.loads((run/'feedback'/str(i)/'observation.json').read_text())['feedback']['status']
            if status=='closed':
                first,pre=parse((initial/'raw.json').read_bytes(),m,'46')
                a,_=parse(raw,m,'26')
                if a['side']!=first['side']:
                    raise ValueError('changed side')
                path=correction(m,d,a,core.plan(m,d,first,pre))
            else:
                a,pre=parse(raw,m,'46')
                path=core.plan(m,d,a,pre)
        else:
            a,pre=parse(raw,m,mode)
            path=core.plan(m,d,a,pre)
        core.guard(m,d,ids(m,a['side']),path)
        report=execute(m,d,a,out,path,i,feedback)
    except (ValueError,OverflowError) as err:
        report=dict(status='rejected',reason=str(err),passed=False)
        if feedback is not None and not feedback.exists():
            observe(m,d,feedback,i,dict(status='rejected'))
    save(out/'report.json',report)


def batch(run,stage):
    base=run/'private'/stage
    modes=['26','46'] if stage=='first' else ['fix']
    assert all((run/'answers'/f'{i}_{mode}.json').is_file() for i in range(6) for mode in modes)
    base.mkdir()
    if stage=='first':
        (run/'feedback').mkdir()
    else:
        assert digest(SRC)==digest(run/'private/first/executor.py')
        for i in range(6):
            assert {x.name:digest(x) for x in (run/'feedback'/str(i)).iterdir()}==json.loads((run/'private/first'/f'{i}_46/feedback_hash.json').read_text())
    (base/'executor.py').write_bytes(SRC.read_bytes())
    save(base/'manifest.json',{p.name:digest(p) for p in (run/'answers').iterdir()})
    for i in range(6):
        for mode in modes:
            fb=run/'feedback'/str(i) if mode=='46' else None
            trial(run,base,i,mode,fb)
            if fb:
                save(base/f'{i}_46/feedback_hash.json',{x.name:digest(x) for x in fb.iterdir()})


if __name__=='__main__' and sys.argv[1] in ('first','fix'):
    batch(OUT/sys.argv[2],sys.argv[1])
