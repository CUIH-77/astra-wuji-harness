"""Live exploration summary and per-decision replay links. Never used by policy."""
from protocol import *
from run import read,stamp
from statistics import mean,median
from collections import Counter
import csv,html,io
from itertools import groupby
esc=html.escape
zh=dict(hanoi='汉诺塔',bucket='提桶',hammer='敲钉子')
labels={'success':'成功','stopped':'主动停止','budget':'步数耗尽','pending':'进行中','left_contact':'左手接触','off_post':'盘掉落'}
def val(xs,fn=mean):
    return round(fn(xs),2) if xs else None
def show(v):
    return '—' if v is None else str(v)
def write(p,s):
    tmp=p.with_name(p.name+'.tmp')
    tmp.write_text(s);tmp.replace(p)
def table(head,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+show(c)+'</td>' for c in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def csvout(p,rows):
    if not rows:return
    out=io.StringIO()
    w=csv.DictWriter(out,list(dict.fromkeys(k for r in rows for k in r)))
    w.writeheader();w.writerows(rows)
    write(p,'\ufeff'+out.getvalue())
def page(title,body):
    return """<!doctype html><html lang="zh"><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>"""+title+"""</title>
<style>body{font:15px/1.6 system-ui;background:#f6f7f9;color:#132a3b;max-width:1250px;margin:3% auto;padding:0 18px}h1{letter-spacing:-.03em}b,a{color:#096657}p{max-width:990px}.scroll{overflow-x:auto}table{font-variant-numeric:tabular-nums;border-collapse:collapse;width:100%;white-space:nowrap;background:white}td,th{padding:8px 10px;border-bottom:1px solid #dce4ea;text-align:right}th{background:#193245;color:#fff}td:first-child,th:first-child{text-align:left}tr:hover{background:#e1f3f4}video{width:100%}img{width:33.33%}small{color:#54627a}.bad{color:#a14c20}a{font-weight:600;text-decoration:none}a:hover{text-decoration:underline}</style><h1>"""+title+'</h1>'+body+'</html>'
def classify(row):
    reason=row.get('reason','')
    if 'IK' in reason:return 'IK'
    if 'robot collision' in reason:
        bodies = reason.split()[-3::2]
        return 'inter_arm' if any(b.startswith(('l_', 'left_')) for b in bodies) and any(b.startswith(('r_', 'right_')) for b in bodies) else 'self'
    if 'static' in reason:return 'static'
    if 'limit' in reason:return 'limits'
    return 'format'
def timeline(run,rows):
    result=[]
    i=0
    while i<len(rows):
        if rows[i]['status']!='rejected':
            i+=1;continue
        j=i
        while j<len(rows) and rows[j]['status']=='rejected':j+=1
        end=rows[j] if j<len(rows) and rows[j]['status']=='executed' else None
        result.append(dict(key=run.name,start=i+1,last=j,rejections=j-i,category=classify(rows[i]),
                    executed=end['step'] if end else None,steps=j-i if end else None,
                    seconds=round(end['elapsed']-rows[i]['elapsed'],3) if end else None))
        i=j
    return result
def render(run,rows,entry):
    verified=(run/'verification.json').exists()
    checks=read(run/'verification.json')['steps'] if verified else []
    key=run.name
    body='<a href="../index.html">← 返回总表</a> · <a href="prompt.txt">任务提示</a> · <a href="scene.xml">本机场景</a> · <a href="reset.npy">初始状态</a>'
    body+=f'<p>{labels.get(entry["outcome"],entry["outcome"])} · {len(rows)} 步 · 真实耗时 {entry["elapsed"]:.1f} 秒 · 仿真推进 {entry["sim"]:.2f} 秒</p>'
    if verified:
        body+='<video id="v" controls muted preload="metadata" src="replay.mp4"></video><a href="verification.json">逐步复核通过</a> · <a href="replay.mp4">视频</a>'
    body+='<p>左至右为主相机、左腕、右腕。点步号查看该步决策前输入，点播放跳到该段。拒绝保留静止帧。录像供查看，实际用时以表为准。</p><div id="images">'+''.join(f'<img id="{c}" src="s001/{c}.jpg">' for c in CAMS)+'</div>'
    body+='<script>function obs(path){for(let n of ["main","left_wrist","right_wrist"])document.getElementById(n).src=path+"/"+n+".jpg"}function play(t){let v=document.getElementById("v");v.currentTime=t;v.play();v.scrollIntoView()}</script>'
    tr=[]
    for i,r in enumerate(rows):
        k=i+1;p=f's{k:03}'
        action=r['action'] if isinstance(r['action'],dict) else {}
        arms=''.join(s[0].upper() for s in SIDES if s in action)
        why=esc(r.get('reason',r['status']))
        jump=f"""<a href="#images" onclick="obs('{p}')">{k}</a>"""
        watch=f'<button onclick="play({checks[i]["video_frame"]/5})">播放</button>' if i<len(checks) else ''
        tr.append([jump,watch,arms,esc(str(action.get('purpose',''))),why,round(r['roundtrip'],2),r['duration'],round(r['elapsed'],2),
             ' · '.join(f'<a href="{p}/{a}">{b}</a>' for a,b in [('input.json','输入'),('response.txt','输出'),('record.json','回执'),('path.npz','轨迹'),('private.json','审计')])])
    body+=table(['步','片段','侧','模型标签','结果','往返 s','仿真 s','累计 s','记录'],tr)
    write(run/'index.html',page(zh[entry['task']]+' · '+key,body))
def main():
    episodes=[];segments=[];grid=[];links=[];active=[];verified=0;allrows=[]
    for key,t,p,seed in jobs():
        run=BASE/key
        rows=[read(f) for f in sorted(run.glob('s???/record.json'))]
        if not (run/'result.json').exists():
            if run.exists():active.append(key+' · '+str(len(rows))+' 步')
            continue
        e=read(run/'result.json')
        assert len(rows)==e['steps']
        v=(run/'verification.json').exists()
        verified+=int(v)
        seg=timeline(run,rows)
        segments.extend(seg)
        errs=Counter(classify(r) for r in rows if r['status']=='rejected')
        complete=[r for r in rows if r['status']=='executed']
        arms=[tuple(s for s in SIDES if s in r['action']) for r in complete]
        switched=[x[0] for x in arms if len(x)==1]
        observed=sum(r['action'].get('purpose')=='observe' and any(isinstance(r['action'].get(s),dict) and ('p' in r['action'][s] or 'r' in r['action'][s]) for s in SIDES) for r in complete)
        e.update(verified=v,refusals=sum(errs.values()),executed=len(complete),segments=len(seg),recovered=sum(i['steps'] is not None for i in seg),
                 within5=sum(0<(i['steps'] or 0)<=5 for i in seg),observed=observed,arm_targets=sum(map(len,arms)),
                 simultaneous=arms.count(SIDES),both_moved=len(set(sum(arms,())))==2,
                 both_contact=len(set(s for r in rows for s in r['touched']))==2,
                 side_switches=sum(x!=y for x,y in zip(switched,switched[1:])),
                 first_recovery_s=seg[0]['seconds'] if seg else None,
                 restarts=len((run/'interruptions.jsonl').read_text().splitlines()) if (run/'interruptions.jsonl').exists() else 0)
        for cat in ['IK','inter_arm','self','static','limits','format']:e[cat]=errs[cat]
        episodes.append(e)
        render(run,rows,e)
        for r in rows:allrows.append(dict(key=key,**{a:r.get(a) for a in ['step','date','elapsed','observation','roundtrip','check','physics','execution','persist','duration','status','reason','outcome']}))
        links.append([f'<a href="{key}/index.html">{key}</a>',zh[t],labels.get(e['outcome'],e['outcome']),e['steps'],e['executed'],e['refusals'],
                      e['observed'],e['simultaneous'],round(e['elapsed'],1),round(e['roundtrip'],1),round(e['sim'],2),'通过' if v else '待验证'])
    for t in TASKS:
        for p in [1,2,3]:
            a=[e for e in episodes if e['task']==t and e['phase']==p]
            ok=[e for e in a if e['success']]
            bad=[e for e in a if not e['success']]
            ab=[e for e in a if e['refusals']]
            ss=[i for i in segments if i['key'] in {e['key'] for e in a}]
            item=dict(task=t,phase=p,completed=len(a),wins=len(ok),success_steps=val([e['steps'] for e in ok]),
                success_median_steps=val([e['steps'] for e in ok],median),success_time=val([e['elapsed'] for e in ok]),
                success_median_time=val([e['elapsed'] for e in ok],median),success_realtime=val([e['realtime'] for e in ok]),
                failure_time=val([e['elapsed'] for e in bad]),penalized_steps=val([e['steps'] if e['success'] else LIMIT for e in a]),
                rejected_episodes=len(ab),wins_after_rejection=sum(e['success'] for e in ab),
                segments=len(ss),resumed=sum(i['steps'] is not None for i in ss),within5=sum(0<(i['steps'] or 0)<=5 for i in ss),
                recovery_seconds=val([i['seconds'] for i in ss if i['seconds'] is not None]),
                both_moved=sum(e['both_moved'] for e in a),both_contact=sum(e['both_contact'] for e in a))
            for n in (30,60,90,120):item['win_by_'+str(n)]=sum(e['steps']<=n for e in ok)
            for field in ['steps','elapsed','realtime','roundtrip','observation','check','physics','sim','refusals','observed','simultaneous','side_switches','arm_targets']:
                item['mean_'+field]=val([e[field] for e in a])
            grid.append(item)
    for path,rows in [('summary',grid),('episodes',episodes),('recoveries',segments),('steps',allrows)]:csvout(BASE/(path+'.csv'),rows)
    head=['任务','组','通过/完成','成功均步','成功均秒','实际均步','实际均秒','决策往返 s','仿真 s','拒绝均次','5 步恢复']
    trs=[[zh[g['task']],'P'+str(g['phase']),str(g['wins'])+'/'+str(g['completed']) if g['completed'] else '待完成',
        *[g[f] for f in ['success_steps','success_time','mean_steps','mean_elapsed','mean_roundtrip','mean_sim','mean_refusals']],
        str(g['within5'])+'/'+str(g['segments']) if g['segments'] else '—'] for g in grid]
    title=f'EXP004 · {len(episodes)}/27 回合完成 · {verified} 已复核'
    body='<p>'+stamp()+' · gpt-6.3-astra / medium · 双 YAM × Wuji 2.2</p>'
    body+='<p>P1 仅右手 · P2 允许双手 · P3 额外提示视角互补与自由调度。实际均值含失败；成功均值只统计完成任务的回合。5 步恢复指连续拒绝后重新执行了动作，不代表任务成功。</p>'
    if active:body+='<p>尚无终局记录　'+' ／ '.join(active)+'</p>'
    body+=table(head,trs)+'<p>'+' · '.join(f'<a href="{n}.csv">{l}</a>' for n,l in [('summary','九格汇总'),('episodes','回合明细'),('steps','逐步计时'),('recoveries','拒绝恢复')] if (BASE/(n+'.csv')).exists())+'</p>'
    body+='<h2>回合回放</h2>'+table(['回合','任务','结果','总步','执行','拒绝','观察','同步','总秒','往返 s','仿真 s','重放'],links)
    write(BASE/'index.html',page(title,body))
    write(BASE/'summary.md','# '+title+'\n\n'+'|'+ '|'.join(head)+'|\n|'+'---|'*len(head)+'\n'+'\n'.join('|'+'|'.join(map(show,t))+'|' for t in trs)+'\n')
    print(title,active,flush=True)
if __name__=='__main__':main()
