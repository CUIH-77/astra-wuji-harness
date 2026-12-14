from pathlib import Path
import sys, json, hashlib, copy, xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path[:0]=[str(HERE.parent/x) for x in ['exp003_dexjoco','exp002_blind']]
import hanoi as H
from blind import public_force
from main import ids,frame,wc,CAMS,SIDES,FINGERS,digest,provenance
DT=.002
TASKS=['hanoi','bucket','hammer']
NAMES={'hanoi':['hanoi_base',*H.DISKS],'bucket':['bucket','boxed_food_0'],'hammer':['hammer_body','wood','nail']}
SOURCES={'hanoi':H.XML,'bucket':H.XML.parent/'benchmark7_v3_pick_bucket_wuji.xml','hammer':H.XML.parent/'benchmark7_v3_hammer_nail_wuji.xml'}

def scene(task,seed):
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
    source=ET.parse(SOURCES[task]).getroot()
    if task=='bucket':root.find('default').append(source.find("default/default[@class='bucket']"))
    bodies={n:source.find(f"worldbody/body[@name='{n}']") for n in NAMES[task]}
    assets={(e.tag,e.get('name')):e for e in source.findall('asset/*')}
    seen=set()
    def attach(e):
        for kind in ['mesh','material','texture']:
            if not e.get(kind):continue
            key=(kind,e.get(kind))
            if key in seen:continue
            seen.add(key)
            a=assets[key]
            attach(a)
            if a.get('file'):a.set('file',str((H.XML.parent/a.get('file')).resolve()))
            root.find('asset').append(a)
    for b in bodies.values():
        for geom in b.iter('geom'):attach(geom)
        world.append(b)
    rng=np.random.default_rng(seed)
    u=rng.uniform
    def place(name,x,y,z,yaw=0):
        b=bodies[name]
        b.set('pos',wc.vec([x,y,z]))
        if yaw:
            orig=Rot.from_quat(np.fromstring(b.get('quat','1 0 0 0'),sep=' '),scalar_first=True)
            b.set('quat',wc.vec((Rot.from_euler('z',yaw,degrees=True)*orig).as_quat(scalar_first=True)))
    if task=='hanoi':
        x=u(.305,.355)
        place('hanoi_base',x,0,0)
        for n,y in zip(H.DISKS,[.208,0,-.208]):place(n,x,y,.06075)
    elif task=='bucket':
        place('bucket',u(.316,.355),u(.088,.12),.08,u(-10,10))
        place('boxed_food_0',u(.26,.35),u(-.205,-.145),.038,u(-10,10))
        # No hand command can actuate the passive hinge.
    else:
        place('wood',.307,.145,-.87)
        place('nail',u(.265,.356),u(.047,.146),.16)
        place('hammer_body',u(.246,.309),u(-.25,-.189),.099,u(-10,10))
    xml=ET.tostring(root,encoding='unicode')
    m=mj.MjModel.from_xml_string(xml)
    d=mj.MjData(m)
    for side in SIDES:
        for j,v in enumerate(cfg['home_deg'][side],1):
            name=f'{side}_joint{j}'
            d.joint(name).qpos[0]=d.actuator(name).ctrl[0]=np.radians(v-(24 if j==2 else 0))
    mj.mj_forward(m,d)
    assert m.nu==52 and m.ncam==3 and m.opt.timestep==DT
    return m,d,xml

def bucket_inside(ref,food):
    return bool(((food>=ref.min(0))&(food<=ref.max(0))).all())

class Judge:
    def __init__(self,m,d,task,phase):
        self.task=task
        self.phase=phase
        self.robot={s:H.belongs(m,s+'_arm') for s in SIDES}
        self.parts=set().union(*(H.belongs(m,n) for n in NAMES[task]))
        self.depth=0.
        self.streak=0
        self.disks=[]
        self.vz=[]
        self.left_used=False
        self.touched=set()
        if task=='bucket':
            self.sites=[m.site(f'bucket_ref_{i}').id for i in range(8)]
            self.z0=d.site_xpos[self.sites[::2],2].copy()
        if task=='hanoi':
            self.disks=[m.body(n).id for n in H.DISKS]
            self.h=H.Judge()
        if task=='hammer':
            self.head={m.geom(n).id for n in ('head','neck','claw','face')}
            self.nail={m.geom(n).id for n in ('nail_head','nail_shaft')}
            self.z=float(d.geom('face').xpos[2])
            self.z0=float(d.mocap_pos[0,2])
    def tick(self,m,d):
        if self.task=='hammer':
            z=float(d.geom('face').xpos[2])
            self.vz=(self.vz+[(z-self.z)/DT])[-12:]
            self.z=z
        for c in d.contact:
            i,j=m.geom_bodyid[c.geom]
            if i in self.parts or j in self.parts:
                for s,robot in self.robot.items():
                    if i in robot or j in robot:
                        self.touched.add(s)
                        if s=='left' and self.phase==1:self.left_used=True
    def impact(self,m,d):
        if self.task!='hammer':return
        hit=any((a in self.head and b in self.nail) or (b in self.head and a in self.nail)
                for a,b in (c.geom for c in d.contact))
        speed=-min(self.vz,default=0.)
        if hit and speed>.02:
            self.depth=min(.0726,self.depth+.008*min(3.,speed/.02))
            d.mocap_pos[0,2]=self.z0-self.depth
            mj.mj_forward(m,d)
    def sample(self,m,d):
        if self.left_used:return 'left_contact',{}
        if self.task=='hanoi':
            a=H.audit(m,d,self.disks,self.robot['left'],self.robot['right'],0)
            if self.phase!=1:
                pairs=[m.geom_bodyid[c.geom] for c in d.contact]
                a['right']|=any((i in self.disks and j in self.robot['left']) or
                               (j in self.disks and i in self.robot['left']) for i,j in pairs)
                a['left']=False
            verdict=self.h.update(a)
            if verdict=='off_post' and all(p[2]>-.01 for p in a['xyz']):verdict='pending'
            return verdict,dict(xyz=a['xyz'],static=self.h.stable,released=self.h.released)
        if self.task=='bucket':
            ref=d.site_xpos[self.sites]
            food=d.xipos[m.body('boxed_food_0').id]
            inside=bucket_inside(ref,food)
            lift=float(min(ref[::2,2]-self.z0))
            return ('success' if inside and lift>=.15 else 'pending'),dict(inside=inside,lift=lift,food=food.copy())
        self.streak=self.streak+1 if self.depth>=.04 else 0
        return ('success' if self.streak>=10 else 'pending'),dict(depth=self.depth,hit_samples=self.streak)
