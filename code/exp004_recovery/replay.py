"""Deterministically reconstruct every accepted/rejected path from the same reset."""
from protocol import *
from run import read,stamp
import imageio.v2 as io
import hashlib,os

def verify(run,s,video=True):
    assert (run/'scene.xml').read_text()==s.xml
    np.testing.assert_array_equal(np.load(run/'reset.npy'),s.state())
    render=mj.Renderer(s.m,240,320) if video else None
    writer=io.get_writer(str(run/'pending.mp4'),fps=5,codec='libx264',macro_block_size=1) if video else None
    nframes=0
    def frameout():
        nonlocal nframes
        if not video:return
        cur=s.data()
        pics=[]
        for c in CAMS:
            render.update_scene(cur,camera=c,scene_option=s.opt)
            pics.append(render.render().copy())
        writer.append_data(np.hstack(pics))
        nframes+=1
    verified=[]
    try:
        frameout()
        for rec in sorted(run.glob('s???/record.json')):
            row=read(rec)
            info,a,ev=s.step(row['action'])
            assert info['status']==row['status'] and info.get('reason')==row.get('reason')
            assert row['outcome']==info['outcome'] or (row['outcome']=='budget' and info['outcome']=='pending' and row['step']==LIMIT)
            assert encode(ev)==(rec.parent/'private.json').read_text()
            path=rec.parent/'path.npz'
            with np.load(path) as orig:
                for k,v in dict(a,state=s.state()).items():np.testing.assert_array_equal(v,orig[k])
            start=nframes
            if video:
                # Display the recorded physical states. Rejections hold the last pose for one frame.
                if len(a['frames']):
                    end=s.state()
                    frames=a['frames']
                    for snap in list(frames[3:-1:4])+[frames[-1]]:
                        s.d.qpos[:]=snap[:s.m.nq]
                        s.d.mocap_pos[:]=snap[s.m.nq:].reshape(-1,3)
                        frameout()
                    mj.mj_setState(s.m,s.d,end,mj.mjtState.mjSTATE_INTEGRATION)
                else:frameout()
            verified.append(dict(step=row['step'],sha256=digest(path),ctrl_ticks=len(a['ctrl']),video_frame=start,end_exclusive=nframes))
    finally:
        if writer:writer.close()
        if render:render.close()
        s.close()
    if video:
        with io.get_reader(run/'pending.mp4') as src:
            assert src.count_frames()==nframes
        os.replace(run/'pending.mp4',run/'replay.mp4')
    save(run/'verification.json',dict(date=stamp(),steps=verified,frames=nframes,verifier=digest(Path(__file__))))
if __name__=='__main__':
    key=sys.argv[1]
    _,t,p,seed=next(j for j in jobs() if j[0]==key)
    verify(BASE/key,Sim(t,p,seed))
