"""Generate an offline, post-termination replay index."""
from hanoi import *
import imageio.v2 as io

html=['''<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Wuji 2.2 · 汉诺塔盲测</title>
<style>body{max-width:1120px;margin:3% auto;padding:0 16px;color:#1b3139;background:#f5f4f0;font:16px/1.6 system-ui}section{margin:2em 0;background:white;padding:1em}img{width:33.33%}video{width:100%}a{color:#096458}small{color:#525f62}h2{margin:0}</style>
<h1>双 YAM · 单手汉诺塔</h1><p>右手先把红盘移到蓝盘上，再把黄盘移到红盘上并释放。每行从左到右为主视角、左腕、右腕。录像按 5 fps 采样，未执行的提交仅列拒绝原因。</p>''']
for i in range(2,6):
    run=OUT/f'trial{i:02}'
    label='基础本体' if i<4 else '附关节轴与锚点'
    html.append(f'<section><h2>摆位 {i:02} · {label}</h2>')
    html.extend(f'<img alt="{c}" src="{run.name}/public/{c}.png">' for c in CAMS)
    for r,title in [(run,'首答'),(run/'retry','重报')]:
        if not r.exists():continue
        report=json.loads((r/'private/report.json').read_text())
        reason={'IK':'腕位逆解失败','preflight':'碰撞预检拒绝','success':'完成','incomplete':'未完成','invalid':'格式错误'}.get(report['outcome'],report['outcome'])
        if report.get('rejection'):
            reason=f"第 {report['rejection']['step']} 步"+reason
        rel=r.relative_to(OUT).as_posix()
        html.append(f'<p>{title} · {reason}　<a href="{rel}/answer.json">原始动作</a>　<a href="{rel}/private/report.json">终局结果</a></p>')
        if report.get('samples'):
            with io.get_reader(r/'replay.mp4') as reader:
                assert reader.get_data(0).shape==(360,1440,3)
            html.append(f'<video controls muted preload="metadata" src="{rel}/replay.mp4"></video>')
            html.append(f"<small>执行采样 {report['samples']/20:.2f} 秒 · 右臂接触红盘 {report['red_contact_s']:.2f} 秒</small>")
    html.append('</section>')
(OUT/'index.html').write_text('\n'.join(html)+'</html>')
