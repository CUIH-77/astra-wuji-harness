"""Final cross-condition integrity checks; no policy access or actuation."""
from report import *
import re
def audit():
    checks=[]
    groups={}
    for key,t,p,seed in jobs():
        r=BASE/key
        if not (r/'verification.json').exists():continue
        result=read(r/'result.json')
        assert result['model']==MODEL and result['phase']==p and result['seed']==seed
        assert (r/'prompt.txt').read_text()==prompt(t,p)
        hashes=tuple(digest(r/f) for f in ['scene.xml','reset.npy','s001/input.json','s001/main.jpg','s001/left_wrist.jpg','s001/right_wrist.jpg'])
        assert groups.setdefault((t,seed),hashes)==hashes
        v=read(r/'verification.json')
        assert len(v['steps'])==result['steps']<=LIMIT
        prev=0
        segments=0
        ticks=0
        for k,step in enumerate(v['steps'],1):
            f=r/f's{k:03}'
            assert digest(f/'path.npz')==step['sha256']
            row=read(f/'record.json')
            assert row['step']==k and row['elapsed']>=prev
            assert row['monotonic']==sorted(row['monotonic'])
            assert round(row['duration']/DT)==step['ctrl_ticks']
            assert read(f/'receipt.json')==row['public']
            assert all((f/j).exists() for j in ['response.txt','main.jpg','left_wrist.jpg','right_wrist.jpg','private.json'])
            public=read(f/'input.json')
            assert set(public)=={'feedback','step','remaining_including_this','state'}
            assert not {'objects','depth','audit','success','truth'}&public['state'].keys()
            if k>1:assert public['feedback']==prior
            prior=row['public']
            if row['status']=='rejected':
                assert step['ctrl_ticks']==0
                segments+=1
            if p==1 and row['status']=='executed':assert 'left' not in row['action']
            prev=row['elapsed']; ticks+=step['ctrl_ticks']
        assert abs(ticks*.002-result['sim'])<1e-5 and abs(prev-result['elapsed'])<1e-5
        assert abs(result['elapsed']+result['sim']-result['physics']-result['realtime'])<1e-6
        gaps=[json.loads(line) for line in (r/'interruptions.jsonl').read_text().splitlines()] if (r/'interruptions.jsonl').exists() else []
        gap=sum(a['gap'] for a in gaps)
        checks.append(dict(key=key,pair_fingerprint=hashlib.sha256(encode(hashes).encode()).hexdigest(),decisions=result['steps'],
           rejected=segments,ticks=ticks,restarts=len(gaps),restart_gap_s=round(gap,4),
           elapsed_s=round(prev,4),excluding_recovery_s=round(prev-gap,4),video_sha256=digest(r/'replay.mp4')))
    csvout(BASE/'audit.csv',checks)
    bad=[]
    for f in BASE.rglob('*.html'):
        for link in re.findall(r'(?:href|src)="([^"]+)"',f.read_text()):
            if not link.startswith('#') and not (f.parent/link).exists():bad.append((str(f),link))
    assert not bad,bad[:3]
    outcome=dict(verified=len(checks),distinct_scenes=len(groups),steps=sum(i['decisions'] for i in checks),
         rejected=sum(i['rejected'] for i in checks),ticks=sum(i['ticks'] for i in checks),
         restarts=sum(i['restarts'] for i in checks),restart_seconds=sum(i['restart_gap_s'] for i in checks),
         all_local_html_links=True,source=digest(Path(__file__)),date=stamp())
    print(outcome)
    save(BASE/'audit.json',outcome)
if __name__=='__main__':audit()
