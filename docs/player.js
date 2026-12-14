const el = id => document.getElementById(id)
const video = el('movie'), slider = el('step')
const labels = {budget:'步数耗尽',success:'成功',off_post:'盘掉出工作区',left_contact:'固定左手接触',stopped:'主动停止'}
let run
for(const [task,title] of Object.entries({hanoi:'汉诺塔',bucket:'提桶',hammer:'敲钉子'})){
  for(const phase of ['P1','P2','P3']){
    const ids = [1,2,3].map(i=>task+'_'+i+'_'+phase)
    const wins = ids.map(id=>runs[id]).filter(r=>r.outcome==='success')
    const avg = f=>wins.length?(wins.reduce((s,r)=>s+f(r),0)/wins.length).toFixed(1):'—'
    const row=el('summary').insertRow()
    row.id=task+phase
    for(const value of [title,phase,wins.length+'/3',avg(r=>r.steps.length),avg(r=>r.elapsed)]) row.insertCell().textContent=value
    const links=row.insertCell()
    ids.forEach((id,i)=>{
      const a=document.createElement('a'), ok=runs[id].outcome==='success'
      a.href='#'+id
      a.textContent=(i+1)+(ok?' ✓':' ×')
      if(!ok)a.className='fail'
      links.append(a)
    })
  }
}
function show(n){
  const s=run.steps[n-1]
  slider.value=n
  el('detail').textContent='第 '+n+' / '+run.steps.length+' 步 · '+({executed:'已执行',rejected:'拒绝',stopped:'停止'}[s[2]]||s[2])+' · 累计 '+s[4]+' s · 仿真 '+(s[5]/500).toFixed(2)+' s '+s[3]
}
function seek(n){
  video.pause()
  n=Math.min(run.steps.length,Math.max(1,n))
  video.currentTime=(run.steps[n-1][0]+.1)/5
  show(n)
}
function loadRun(){
  const [key,step]=location.hash.slice(1).split(':')
  const id=Object.hasOwn(runs,key)?key:'hammer_1_P1'
  run=runs[id]
  const [task,scene,phase]=id.split('_')
  el('task').value=task
  el('scene').value=scene
  el('phase').value=phase
  document.querySelectorAll('tr.active').forEach(e=>e.classList.remove('active'))
  el(task+phase).classList.add('active')
  slider.max=run.steps.length
  video.onloadedmetadata=()=>seek(Number(step)||1)
  video.src=el('download').href='video/'+id+'.mp4'
  el('status').textContent='终局 · '+labels[run.outcome]+'　/　'+run.steps.length+' 步　/　'+run.elapsed+' 秒'
  show(1)
  if(key)el('player').scrollIntoView({block:'start'})
}
video.ontimeupdate=()=>{
  const i=run.steps.findIndex(s=>s[1]>video.currentTime*5)
  show(i===-1?run.steps.length:i+1)
}
for(const sel of document.querySelectorAll('select'))sel.onchange=()=>location.hash=[el('task').value,el('scene').value,el('phase').value].join('_')
slider.oninput=()=>seek(+slider.value)
el('back').onclick=()=>seek(+slider.value-1)
el('next').onclick=()=>seek(+slider.value+1)
window.onhashchange=loadRun
loadRun()
