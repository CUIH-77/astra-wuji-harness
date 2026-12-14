"""Terminal verification. No output here is provided to a policy."""
from blind import *
import tempfile
import csv

run=OUT/sys.argv[1]
dest=run/'verification'
dest.mkdir()
save(dest/'sources.json',{f.name:digest(f) for f in [SRC,Path(__file__),run/'instructions.md',run/'correction.md']})
rows=[]
replayed=0
prefixes=0
labels=['36 mm cube','42 x 80 mm cylinder','64 x 38 x 60 mm box']
for i in range(6):
    status=json.loads((run/'feedback'/str(i)/'observation.json').read_text())['feedback']['status']
    for mode in ('26','46','fix'):
        name=f'{i}_{mode}'
        stage='fix' if mode=='fix' else 'first'
        base=run/'private'/stage
        path=base/name
        assert digest(path/'raw.json')==json.loads((base/'manifest.json').read_text())[name+'.json']==digest(run/'answers'/(name+'.json'))
        report=json.loads((path/'report.json').read_text())
        with tempfile.TemporaryDirectory() as tmp:
            trial(run,Path(tmp),i,mode)
            duplicate=Path(tmp)/name
            assert (path/'report.json').read_bytes()==(duplicate/'report.json').read_bytes()
            if report['status']=='executed':
                np.testing.assert_array_equal(np.load(path/'audit.npz')['trace'],np.load(duplicate/'audit.npz')['trace'])
                if mode=='fix' and status=='closed':
                    first=np.load(run/'private/first'/f'{i}_46/audit.npz')['trace']
                    # Column 14 is relative to the requested orientation, which changes in the correction.
                    np.testing.assert_array_equal(np.delete(first[:2450],14,axis=1),
                        np.delete(np.load(path/'audit.npz')['trace'][:2450],14,axis=1))
                    prefixes+=1
            replayed+=1
        side=json.loads((run/'answers'/f"{i}_{mode}.json").read_text())['side']
        row=dict(scene=i,shape=labels[i//2],mode=mode,side=side,feedback=status if mode=='fix' else '',
                 result=report.get('reason',report['status']),passed=report['passed'])
        fields=['mount_error_mm','rotation_error_deg','dual_contact_s','peak_rise_mm','hold_min_rise_mm','hold_thumb_and_other_fraction']
        row.update({k:round(float(report[k]),5) if k in report else '' for k in fields})
        if report['status']=='executed':
            t=np.load(path/'audit.npz')['trace']
            row.update(any_tip=bool(t[:,4:9].max()>.05),thumb_peak_N=round(float(t[:,4].max()),4),
                others_peak_N=round(float(t[:,5:9].max()),4),max_horizontal_mm=round(float(np.linalg.norm(t[:,1:3]-t[0,1:3],axis=1).max()*1000),2))
        rows.append(row)
        print(*row.values(),flush=True)
with (dest/'summary.csv').open('x') as f:
    writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
    writer.writeheader()
    writer.writerows(rows)
save(dest/'checks.json',dict(replayed=replayed,verified_closed_prefixes=prefixes))
