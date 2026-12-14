from protocol import *
from model import Model
def test():
    for task in TASKS:
        for phase in [1,2,3]:
            s=Sim(task,phase,500+phase)
            m,d=s.m,s.d
            assert not any(c.dist<-.00001 for c in d.contact)
            assert not s.judge.touched
            before=s.state()
            assert s.step(dict(seconds=1,right=dict(h=[7]*20)))[0]['status']=='rejected'
            np.testing.assert_array_equal(before,s.state())
            p,r=frame(d,'right')
            action=dict(seconds=.6,right=dict(p=(p+[0,0,.01]).tolist()))
            if phase!=1:action['left']=dict(h=[0]*20)
            elif phase==1:assert s.step(dict(seconds=1,left=dict(h=[0]*20)))[0]['status']=='rejected'
            record,arr,_=s.step(action)
            assert record['status']=='executed' and record['outcome']=='pending',record
            assert not record['touched']
            b=Sim(task,phase,500+phase)
            b.step(action)
            np.testing.assert_array_equal(s.state(),b.state())
            if task=='hammer':
                b.judge.depth=.04
                assert [b.judge.sample(b.m,b.d)[0] for _ in range(10)]==['pending']*9+['success']
            if task=='bucket':
                assert bucket_inside(np.array([[0,0,0],[1,1,1]]),np.array([.5]*3))
                assert not bucket_inside(np.array([[0,0,0],[1,1,1]]),np.array([1.1]*3))
            if task=='hanoi':
                z=.036;post=np.array([[0,.208,.216],[0,0,.216],[0,-.208,.216]])
                a=dict(posts=post,xyz=np.array([[0,-.208,z+.0495*i] for i in [2.5,1.5,.5]]),deck=z,left=False,right=False,speed=[0]*3)
                assert [b.judge.h.update(a) for _ in range(39)]==['pending']*38+['success']
            b.close()
            s.close()
        print(task,'passed',flush=True)
if __name__=='__main__':test()
