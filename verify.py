"""Verify the published data and generate a local, offline replay index."""
import csv, json, hashlib, statistics
from pathlib import Path

root = Path(__file__).resolve().parent/'docs'
def rows(name):
    with (root/'data'/f'{name}.csv').open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))

def build():
    runs = {}
    audit = {r['key']:r for r in rows('audit')}
    for row in rows('episodes'):
        key = row['key']
        video = root/'video'/f'{key}.mp4'
        assert hashlib.sha256(video.read_bytes()).hexdigest() == audit[key]['video_sha256'], key
        runs[key] = dict(outcome=row['outcome'], elapsed=round(float(row['elapsed']),2), steps=[])
    for step, frame in zip(sorted(rows('steps'),key=lambda r:r['key']),rows('timeline'),strict=True):
        key = step['key']
        track = runs[key]['steps']
        assert key == frame['key'] and int(step['step']) == int(frame['step']) == len(track)+1
        assert int(frame['video_frame']) == (track[-1][1] if track else 1)
        track.append([int(frame['video_frame']),int(frame['end_exclusive']),step['status'],
                      step['reason'],round(float(step['elapsed']),2),int(frame['ctrl_ticks'])])
    assert len(runs)==27 and sum(len(r['steps']) for r in runs.values())==1704
    for key,r in runs.items():
        assert len(r['steps'])==int(audit[key]['decisions'])
        assert sum(s[-1] for s in r['steps'])==int(audit[key]['ticks'])
    for group in rows('summary'):
        keys = [f"{group['task']}_{i}_P{group['phase']}" for i in (1,2,3)]
        wins = [runs[k] for k in keys if runs[k]['outcome']=='success']
        assert len(wins)==int(group['wins'])
        if wins:
            assert abs(statistics.mean(len(r['steps']) for r in wins)-float(group['success_steps']))<.006
            assert abs(statistics.mean(r['elapsed'] for r in wins)-float(group['success_time']))<.011
    (root/'runs.js').write_text('const runs='+json.dumps(runs,separators=(',',':'))+';\n')
    print('Verified 27 videos, 1704 steps and 9 summary groups')

if __name__=='__main__':
    build()
