from tasks import *
import io,time
from PIL import Image
from scipy.optimize import least_squares
now=time.monotonic
def conv(x):
    if isinstance(x,(set,tuple)):return list(x)
    return x.tolist()
def encode(o):return json.dumps(o,default=conv,ensure_ascii=False,allow_nan=False,separators=(',',':'))
def save(path,o):
    tmp=path.with_name(path.name+'.part')
    tmp.write_text(encode(o));tmp.replace(path)
def vec(x,n):
    if type(x)!=list or len(x)!=n or any(type(v) not in (float,int) for v in x):raise ValueError('expected '+str(n)+' numbers')
    y=np.asarray(x,float)
    if not np.isfinite(y).all():raise ValueError('nonfinite')
    return y

class Sim:
    def __init__(self,task,phase,seed):
        self.task,self.phase,self.seed=task,phase,seed
        self.m,self.d,self.xml=scene(task,seed)
        m,d=self.m,self.d
        self.judge=Judge(m,d,task,phase)
        self.guard=copy.copy(m)
        g=self.guard
        for body in self.judge.parts:
            mask=g.geom_bodyid==body
            g.geom_contype[mask]=g.geom_conaffinity[mask]=0
        self.gd=mj.MjData(g)
        self.act={s:ids(m,s) for s in SIDES}
        self.arms=np.concatenate([x[:6] for x in self.act.values()])
        self.va=m.jnt_dofadr[m.actuator_trnid[self.arms,0]]
        self.qa=m.jnt_qposadr[m.actuator_trnid[:,0]]
        self.ref=d.ctrl.copy()
        self.renderer=None
        self.opt=mj.MjvOption()
        self.opt.geomgroup[3]=0
    def close(self):
        if self.renderer:self.renderer.close()
    def data(self):
        a=copy.copy(self.d)
        mj.mj_forward(self.m,a)
        return a
    def pictures(self,d):
        if not self.renderer:self.renderer=mj.Renderer(self.m,360,480)
        result=[]
        for c in CAMS:
            self.renderer.update_scene(d,camera=c,scene_option=self.opt)
            buf=io.BytesIO()
            Image.fromarray(self.renderer.render()).save(buf,format='JPEG',quality=91)
            result.append(buf.getvalue())
        return result
    def observe(self,initial):
        m=self.m
        d=self.data()
        obs=dict(cameras={})
        for name in CAMS:
            cam=d.cam(name)
            obs['cameras'][name]=dict(p=cam.xpos.round(6),R=cam.xmat.reshape(3,3).round(6),
                                     f=round(180/np.tan(np.radians(m.cam(name).fovy[0]/2)),4))
        for s,a in self.act.items():
            p,r=frame(d,s)
            j=m.actuator_trnid[a,0]
            o=dict(p=p.round(6),r=Rot.from_matrix(r).as_rotvec().round(6),
                   q=d.qpos[self.qa[a]].round(5),hand_cmd=self.ref[a[6:]].round(5),
                   tip_N=public_force(m,d,s).round(4),
                   tips_world=np.array([d.body(s[0]+'_'+f+'_tip_sensor_frame').xpos for f in FINGERS]).round(5))
            if initial:
                o.update(joints=[m.joint(i).name for i in j],limits=m.actuator_ctrlrange[a],
                         finger_axes_local=(d.xaxis[j[6:]]@r).round(6),
                         finger_anchors_local=((d.xanchor[j[6:]]-p)@r).round(6))
            obs[s]=o
        return obs,self.pictures(d)
    def target(self,s,b,target):
        if not isinstance(b,dict) or not b or set(b)-{'p','r','h'}:raise ValueError(s+' require p/r/h')
        m=self.m
        a=self.act[s]
        j=m.actuator_trnid[a[:6],0]
        qa=m.jnt_qposadr[j]
        if 'h' in b:
            h=vec(b['h'],20)
            lim=m.actuator_ctrlrange[a[6:]]
            bad=np.where((h<lim[:,0])|(h>lim[:,1]))[0]
            if len(bad):raise ValueError(s+' hand limit zero-based index '+str(bad.tolist()))
            target[a[6:]]=h
        if 'p' not in b and 'r' not in b:return
        self.gd.qpos[self.qa]=self.ref
        mj.mj_kinematics(self.guard,self.gd)
        pp,rr=frame(self.gd,s)
        p=vec(b['p'],3) if 'p' in b else pp
        r=Rot.from_rotvec(vec(b['r'],3)) if 'r' in b else Rot.from_matrix(rr)
        if np.linalg.norm(p)>2:raise ValueError(s+' invalid meters')
        def residual(q):
            self.gd.qpos[qa]=q
            mj.mj_kinematics(self.guard,self.gd)
            x,R=frame(self.gd,s)
            return np.r_[10*(x-p),(r*Rot.from_matrix(R).inv()).as_rotvec()]
        q=least_squares(residual,self.ref[a[:6]],bounds=m.jnt_range[j].T,max_nfev=140).x
        err=residual(q)
        if np.linalg.norm(err[:3])>.015 or np.linalg.norm(err[3:])>np.pi/180:
            raise ValueError(s+' IK unreachable for requested mount pose')
        target[a[:6]]=q
    def validate(self,action):
        if type(action)!=dict or set(action)-{'left','right','seconds','purpose','stop'}:raise ValueError('action schema')
        if action.get('stop') is True:return None,None
        if self.phase==1 and 'left' in action:raise ValueError('left disabled')
        t=action.get('seconds')
        if type(t) not in (float,int) or not .5<=t<=3 or abs(t*20-round(t*20))>1e-6:raise ValueError('seconds range or grid')
        dest=self.ref.copy()
        for s in SIDES:
            if s in action:self.target(s,action[s],dest)
        n=round(t/DT)
        u=np.arange(1,n+1)[:,None]/n
        path=self.ref+u*u*(3-2*u)*(dest-self.ref)
        g,gd=self.guard,self.gd
        for k in range(4,n,5):
            gd.qpos[self.qa]=path[k]
            mj.mj_forward(g,gd)
            for c in gd.contact:
                if c.dist>=-1e-5:continue
                i,j=g.geom_bodyid[c.geom]
                names=[g.body(i).name,g.body(j).name]
                if all(any(b in ids for ids in self.judge.robot.values()) for b in (i,j)):
                    stage=['early','middle','late'][min(2,3*k//n)]
                    raise ValueError('robot collision '+stage+' '+' / '.join(names))
                raise ValueError('static preflight rejected')
        return path,dest
    def step(self,action):
        begin=now()
        m,d=self.m,self.d
        info=dict(status='executed',outcome='pending',sim_start=float(d.time),physics=0.,touched_before=sorted(self.judge.touched))
        try:
            path,dest=self.validate(action)
            if path is None:info.update(status='stop',outcome='stopped')
        except (ValueError,TypeError,OverflowError) as e:
            path=None
            info.update(status='rejected',reason=str(e)[:180])
        info['check']=now()-begin
        trace=[]
        controls=[]
        poses=[]
        events=[]
        self.judge.touched.clear()
        if path is not None:
            for k,row in enumerate(path,1):
                d.ctrl[:]=row
                d.ctrl[self.arms]+=(d.qfrc_bias[self.va]-d.qfrc_gravcomp[self.va])/m.actuator_gainprm[self.arms,0]
                controls.append(d.ctrl.copy())
                st=now()
                mj.mj_step(m,d)
                info['physics']+=now()-st
                self.judge.tick(m,d)
                if k%25==0:
                    self.judge.impact(m,d)
                    cur=self.data()
                    verdict,audit=self.judge.sample(m,cur)
                    events.append(audit)
                    poses.append(np.r_[cur.qpos,cur.mocap_pos.ravel()])
                    if verdict!='pending':
                        info['outcome']=verdict
                        break
            self.ref=dest
            if any(w.number for w in d.warning) or not np.isfinite(d.qpos).all():raise RuntimeError('physics warning')
        info.update(sim_end=float(d.time),duration=round(d.time-info['sim_start'],6),touched=sorted(self.judge.touched),execution=now()-begin-info['check'])
        return info,dict(ctrl=np.array(controls),frames=np.array(poses),ref=self.ref.copy()),events
    def state(self):
        flag=mj.mjtState.mjSTATE_INTEGRATION
        v=np.empty(mj.mj_stateSize(self.m,flag))
        mj.mj_getState(self.m,self.d,v,flag)
        return v
