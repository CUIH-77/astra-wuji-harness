"""One submission per random scene. Only public/ crosses the policy boundary."""
import hashlib
import json
import platform
import secrets
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
import scipy
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

SRC = Path(__file__).resolve()
ROOT = SRC.parents[2]
DEX = ROOT.parent / 'dex_agenticvision'
sys.path.insert(0, str(DEX))
from dex_agenticvision.sim import workcell as wc

OUT = ROOT / 'results' / SRC.parent.name
SIDES = ('left', 'right')
CAMS = ('main', 'left_wrist', 'right_wrist')
FINGERS = ('thumb', 'index_finger', 'middle_finger', 'ring_finger', 'pinky')


def save(path, obj):
    with path.open('x') as f:
        json.dump(obj, f, indent=2, allow_nan=False, default=lambda v: v.tolist())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def provenance():
    files = [SRC,Path(wc.__file__),Path(wc.__file__).with_name("workcell_config.json"),
             wc.YAM_XML,*[wc.WUJI_MJCF_DIR/(s+"_with_cover.xml") for s in SIDES]]
    return dict(python=platform.python_version(),platform=platform.platform(),
                mujoco=mj.__version__,numpy=np.__version__,scipy=scipy.__version__,
                hashes={p.name:digest(p) for p in files})


def scene(seed):
    cfg = wc.load_workcell_config()
    # Calibrate against the unloaded camera carrier at the specified home.
    m0, d0, _ = wc.build_workcell_model(cfg, False)
    cam = d0.cam('main')
    rng = np.random.default_rng(seed)
    cfg['preview_objects'] = [dict(name='block', type='box',
        pos=[rng.uniform(.30,.36), rng.uniform(-.14,-.07), .025],
        yaw_deg=rng.uniform(-15,15), size=[.025]*3, mass=.05, rgba=[.89,.26,.08,1])]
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


def ids(m,side):
    a = [f'{side}_joint{i}' for i in range(1,7)]
    h = [f'{side[0]}_{f}J{i}' for f in ('TH','FF','MF','RF','LF') for i in range(4)]
    return np.array([m.actuator(n).id for n in a+h])


def frame(d,side):
    b = d.body(side[0]+'_mount')
    return b.xpos.copy(), b.xmat.reshape(3,3).copy()


def observe(m,d,out):
    out.mkdir()
    state = {'task':'Grasp the orange 50 mm cube on horizontal z=0 and lift. Choose one arm.',
             'format':'JSON side (left/right), xyz_m (world mount), rotvec_rad (absolute world from mount), hand_rad (20 absolute servo targets)',
             'cameras':{}, 'robot':{}}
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


def create(run):
    run.mkdir(parents=True)
    private = run/'private'
    private.mkdir()
    save(private/'environment.json',provenance())
    seed = secrets.randbits(63)
    m,d,sha = scene(seed)
    save(private/'scene.json',dict(seed=seed,sha256=sha))
    observe(m,d,run/'public')
    save(private/'inputs.json',{p.name:digest(p) for p in (run/'public').iterdir()})


def parse(raw,m):
    def unique(items):
        if len(dict(items)) != len(items):
            raise ValueError('duplicate key')
        return dict(items)
    a = json.loads(raw,object_pairs_hook=unique)
    if not isinstance(a,dict) or set(a) != {'side','xyz_m','rotvec_rad','hand_rad'} or a['side'] not in SIDES:
        raise ValueError('schema')
    for k,n in [('xyz_m',3),('rotvec_rad',3),('hand_rad',20)]:
        x = a[k]
        if not isinstance(x,list) or len(x)!=n or any(type(v) not in (int,float) for v in x):
            raise ValueError(k)
        a[k] = np.array(x,float)
        if not np.isfinite(a[k]).all():
            raise ValueError(k)
    limits = m.actuator_ctrlrange[ids(m,a['side'])[6:]]
    if np.any(abs(a['xyz_m'])>2) or np.linalg.norm(a['rotvec_rad'])>np.pi+1e-8:
        raise ValueError('pose range')
    if np.any(a['hand_rad']<limits[:,0]) or np.any(a['hand_rad']>limits[:,1]):
        raise ValueError('hand limits')
    return a


def plan(m,d,a,pre=None):
    # Robot FK only. New data, no simulated contact or task state in IK.
    side = a['side']
    g = mj.MjData(m)
    act = ids(m,side)
    joints = m.actuator_trnid[act[:6],0]
    qa = m.jnt_qposadr[joints]
    lo,hi = m.jnt_range[joints].T
    q = d.qpos[qa].copy()
    rot = R.from_rotvec(a['rotvec_rad'])
    path = [('start',0,q,np.zeros(20))]
    for name,seconds,dz,hand in [('approach',2,.07,False),('down',1.4,0,False),
                                  ('close',1.5,0,True),('lift',1.6,.10,True),('hold',1.5,.10,True)]:
        target = a['xyz_m']+[0,0,dz]
        def residual(x):
            g.qpos[qa] = x
            mj.mj_kinematics(m,g)
            p,r = frame(g,side)
            return np.r_[10*(p-target),(rot*R.from_matrix(r).inv()).as_rotvec()]
        q = least_squares(residual,q,bounds=(lo,hi),max_nfev=150).x
        e = residual(q)
        if np.linalg.norm(e[:3])>.015 or np.linalg.norm(e[3:])>np.pi/180:
            raise ValueError('IK '+name)
        path.append((name,seconds,q,a['hand_rad'] if hand else (np.zeros(20) if pre is None else pre)))
    return path


def samples(path,dt):
    for (_,_,q0,h0),(name,seconds,q1,h1) in zip(path,path[1:]):
        n = round(seconds/dt)
        for k in range(1,n+1):
            u = k/n
            w = u*u*(3-2*u)
            yield name,q0+w*(q1-q0),h0+w*(h1-h0)


def guard(m,d,act,path):
    import copy
    gm = copy.copy(m)
    block = gm.geom('block_geom').id
    gm.geom_contype[block] = gm.geom_conaffinity[block] = 0
    gd = mj.MjData(gm)
    allq = gm.jnt_qposadr[gm.actuator_trnid[:,0]]
    gd.qpos[allq] = d.qpos[allq]
    for _,q,h in samples(path,.02):
        gd.qpos[allq[act]] = np.r_[q,h]
        mj.mj_forward(gm,gd)
        for c in gd.contact:
            if block not in c.geom and c.dist < -1e-5:
                raise ValueError('preflight')


def execute(m,d,a,out,pre=None):
    side = a['side']
    act = ids(m,side)
    path = plan(m,d,a,pre)
    guard(m,d,act,path)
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
    for phase,q,h in samples(path,m.opt.timestep):
        ref[act] = np.r_[q,h]
        d.ctrl[:] = ref
        d.ctrl[arms] += (d.qfrc_bias[va]-d.qfrc_gravcomp[va])/m.actuator_gainprm[arms,0]
        mj.mj_step(m,d)
        forces = np.zeros(5)
        external = 0.
        pen = 0.
        for i,c in enumerate(d.contact):
            if target in c.geom:
                other = c.geom[1] if c.geom[0]==target else c.geom[0]
                mj.mj_contactForce(m,d,i,w)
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
    close = t[ends['close']-1]
    hold = t[ends['lift']:]
    rise = t[:,3]-t[0,3]
    opposed = (hold[:,4]>.05)&(hold[:,5:9].max(axis=1)>.05)
    return dict(status='executed',phase_ends=ends,
        mount_error_mm=1000*np.linalg.norm(close[11:14]-a['xyz_m']),
        rotation_error_deg=np.degrees(close[14]),
        finger_mae_rad=np.mean(abs(close[15:]-a['hand_rad'])),
        peak_tip_N=t[:,4:9].max(axis=0), close_tip_N=close[4:9],
        peak_rise_mm=1000*rise.max(), hold_min_rise_mm=1000*rise[-len(hold):].min(),
        hold_thumb_and_other_fraction=opposed.mean(), max_nonblock_penetration_mm=t[:,10].max()*1000,
        passed=bool(np.all(opposed)&np.all(hold[:,9]<1e-4)&np.all(rise[-len(hold):]>=.05)&(t[:,10].max()<.001)))


def submit(run,file):
    private = run/'private'
    if json.loads((private/'environment.json').read_text()) != provenance():
        raise RuntimeError('environment changed')
    meta = json.loads((private/'scene.json').read_text())
    m,d,sha = scene(meta['seed'])
    if sha != meta['sha256']:
        raise RuntimeError('scene mismatch')
    if {p.name:digest(p) for p in (run/'public').iterdir()} != json.loads((private/'inputs.json').read_text()):
        raise RuntimeError('observations changed')
    raw = file.read_bytes()
    with (run/'answer.json').open('xb') as f:
        f.write(raw)
    try:
        report = execute(m,d,parse(raw,m),private)
    except (ValueError,OverflowError) as err:
        report = dict(status='rejected',reason=str(err),passed=False)
    save(private/'report.json',report)
    print(json.dumps(report,default=lambda v:v.tolist()))


if __name__ == '__main__':
    import re
    mode,tag,*args = sys.argv[1:]
    if not re.fullmatch('[a-zA-Z0-9_-]+',tag):
        raise ValueError('invalid tag')
    run = OUT/tag
    if mode=='new' and not args:
        create(run)
    elif mode=='submit' and len(args)==1:
        submit(run,Path(args[0]))
    else:
        raise SystemExit('./run new ID | ./run submit ID ANSWER.json')
