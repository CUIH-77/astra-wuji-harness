from report import *
from collections import defaultdict
def loadcsv(file):
    with (BASE/file).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def fmt(x):
    return '—' if x is None else f'{x:.1f}'
def avg(a,k):
    return fmt(val([r[k] for r in a]))
def total(a,k):
    return sum(e[k] for e in a)
def runs():
    records=[]
    for key,t,p,seed in jobs():
        d=BASE/key
        if not (d/'verification.json').exists():continue
        r=read(d/'result.json')
        g=read(d/'offline_metrics.json')
        r.update(g['stats'])
        r['regrasp']=read(d/'offline_regrasp.json')['events']
        r['gap']=sum(json.loads(l)['gap'] for l in (d/'interruptions.jsonl').read_text().splitlines()) if (d/'interruptions.jsonl').exists() else 0.
        rows=[read(f) for f in sorted(d.glob('s???/record.json'))]
        r['rec']=timeline(d,rows)
        r['format']=sum(x['status']=='rejected' and classify(x)=='format' for x in rows)
        r['refusals']=sum(x['status']=='rejected' for x in rows)
        r['observe']=sum(x['status']=='executed' and x['action'].get('purpose')=='observe' and any(k in x['action'].get(side,{}) for side in SIDES for k in ('p','r')) for x in rows)
        r['sync']=sum(x['status']=='executed' and all(side in x['action'] for side in SIDES) for x in rows)
        r['both']=all(any(x['status']=='executed' and side in x['action'] for x in rows) for side in SIDES)
        records.append(r)
    return records
def main():
    rs=runs()
    assert len(rs)==27 and read(BASE/'audit.json')['verified']==27
    htmlout=[]
    def header(s):htmlout.append('<h2>'+s+'</h2>')
    def note(s):htmlout.append('<p>'+s+'</p>')
    def link(u,n):return f'<a href="{u}">{n}</a>'
    note('2026-12-14 · 新加坡时间　/　gpt-6.3-astra · medium　/　双 YAM × 双 Wuji 2.2　/　每回合最多 120 步')
    note('　·　'.join(link(a,b) for a,b in [('index.html','27 场回放'),('summary.csv','九格数据'),('episodes.csv','逐场明细'),('steps.csv','逐步计时'),('paired.csv','配对比较'),('audit.csv','重放校验')]))
    groups=[[r for r in rs if r['phase']==p] for p in [1,2,3]]
    modes=['仅右手','双手自由协作','双手 + 视角提示']
    cards=[]
    for p,a in enumerate(groups,1):
        wins=[r for r in a if r['success']]
        cards.append(f'<div style="background:#e4efed;padding:18px;flex:1;min-width:190px">P{p} · {modes[p-1]}<br><b style="font-size:32px">{len(wins)} / 9</b><br>成功均值 {avg(wins,"steps")} 步 · {avg(wins,"elapsed")} 秒</div>')
    htmlout.append('<section style="display:flex;gap:12px;flex-wrap:wrap">'+''.join(cards)+'</section>')
    header('任务表现')
    note('每个场景均用相同初始状态、RGB 和本体输入做三组配对。绿色数字表示成功场次。仅成功的回合进入成功均值，横线表示无成功样本。点击场次查看实际动作。')
    rows=[];timing=[];recover=[]
    for t in TASKS:
        for p,group in enumerate(groups,1):
            a=[r for r in group if r['task']==t]
            wins=[r for r in a if r['success']]
            links='　'.join(link(r['key']+'/index.html',str(r['key'].split('_')[1])+(' ✓' if r['success'] else ' ×')) for r in sorted(a,key=lambda r:r['key']))
            tag=zh[t]+' / P'+str(p)
            rows.append([tag,f'<b>{len(wins)}/3</b>' if wins else '0/3',avg(wins,'steps'),avg(wins,'elapsed'),avg(wins,'realtime'),avg(a,'steps'),avg(a,'elapsed'),links])
            timing.append([tag,*[avg(a,k) for k in ['elapsed','roundtrip','observation','check','physics','gap','sim','realtime']]])
            seg=[i for r in a for i in r['rec']]
            drop=[i for r in a for i in r['regrasp']]
            recover.append([tag,total(a,'refusals'),total(a,'format'),f"{sum(0<(i['steps'] or 0)<=5 for i in seg)}/{len(seg)}",
                     avg([i for i in seg if i['steps']],'seconds'),(f"{sum(i['steps'] is not None for i in drop)}/{len(drop)}" if drop else '—'),total(a,'observe'),total(a,'sync')])
    htmlout.append(table(['任务 / 组','完成','成功均步','成功均秒','成功折算秒','全样本均步','全样本均秒','摆位回放'],rows))
    note('P1 保留固定左臂，任务物触及左臂即终止。三次 P1 提桶都已把食品盒送入桶内，但桶身碰到固定左拇指。不能把这些失败直接解释为右手力量不足。每格仅 3 个场景。')
    header('时间拆分 · 每回合均值，秒')
    htmlout.append(table(['任务 / 组','实际总计','模型往返','观测','预检','物理计算','中断','仿真推进','实时折算'],timing))
    note('端到端包含思考、传输、排队、渲染、预检、积分、判分、保存与恢复。模型服务未单独暴露纯思考时间。中断单列且已计入总计。实时折算 = 实际总计 − 物理计算 + 仿真推进。')
    header('拒绝与恢复 · 每格合计')
    htmlout.append(table(['任务 / 组','拒绝','其中格式','5 步内恢复执行','恢复均秒','重获抬升','观察移动','同步提交执行'],recover))
    note('连续拒绝算一段，恢复到可执行命令并不代表已解决任务。重获抬升是离线代理指标，仅按动作结束状态识别，不能断言物体意外滑落。观察移动按模型 observe 标签及腕位指令统计。')
    note('　·　'.join(link(a,b) for a,b in [('recoveries.csv','拒绝时间线'),('regrasp.csv','抬升恢复'),('milestones.csv','任务节点'),('progress_recovery.csv','节点复现'),('audit.json','总复核'),('../../../experiment/exp004_recovery/decisions.md','自主决定')]))
    write(BASE/'results.html',page('EXP004　新场景操作与失败恢复',''.join(htmlout)))
    for p,g in enumerate(groups,1):
        w=[r for r in g if r['success']]
        print('P',p,len(w),avg(w,'steps'),avg(w,'elapsed'),avg(g,'elapsed'),total(g,'observe'),total(g,'sync'),total(g,'both'))
    print('all',len(rs),total(rs,'steps'),total(rs,'refusals'),total(rs,'format'),total(rs,'elapsed'),total(rs,'roundtrip'),total(rs,'gap'))
    print('recovery',recover)
if __name__=='__main__':main()
