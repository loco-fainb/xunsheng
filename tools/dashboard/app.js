'use strict';
const $ = id => document.getElementById(id);
const strategies = {passive_bearing:'被动方位', fixed_route:'固定路线', observability:'主动搜索',
  ablation_no_activity_model:'无活动模型', ablation_no_position_conditioning:'无位置条件'};
const labels = {RUNNING:'运行中', OPEN:'未完成', PENDING:'待执行', TIMEOUT:'超时', PASSED:'已确认',
  FAILED:'任务失败', INFRASTRUCTURE_ERROR:'环境故障', RUNNER_ERROR:'执行异常'};
const actions = {NAVIGATE:'导航', WAIT:'等待', ROTATE:'转向', LISTEN:'停听'};
const fmt = (v,n=1) => Number.isFinite(v) ? v.toFixed(n) : '—';
const ratio = (n,d) => d ? fmt(n/d*100)+'%' : '—';
const scored = r => ['PASSED','FAILED'].includes(r.status);
const issue = r => r.health.length || ['OPEN','INFRASTRUCTURE_ERROR','RUNNER_ERROR'].includes(r.status);
const status = r => r.terminal_status==='TIMEOUT' && r.status==='FAILED' ? 'TIMEOUT' : r.status;
const style = r => issue(r) ? 'bad' : ({TIMEOUT:'warning',PASSED:'ok',RUNNING:'blue',FAILED:'bad'}[status(r)] || '');
const scene = r => (r.moving_source?'移动':'静止') + (r.geometry==='corner'?'拐角':'门口') +
  (r.activity_pattern==='long_silence'?' · 长静默':' · 短静默');
const avg = values => {
  const valid = values.filter(Number.isFinite);
  return valid.length ? valid.reduce((a,b)=>a+b,0)/valid.length : null;
};
let data, batch, which = 1, selected = -1, page = 0, following = true, timer = null, refreshing = false;
let trace = {points:[],frames:[]}, key = '', request = 0;
const image = new Image();
image.onload = draw;
image.src = '/map.png';
const canvas = $('canvas'), ctx = canvas.getContext('2d');
function draw(){
  const w=canvas.width, h=canvas.height;
  ctx.clearRect(0,0,w,h);
  if(!image.naturalWidth) return;
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(image,0,0,w,h);
  const i=Number($('seek').value), f=trace.frames[i];
  if(!f || !data) return;
  const map=data.map, scale=w/image.naturalWidth/map.resolution;
  const xy = point => [(point[0]-map.origin[0])*scale, h-(point[1]-map.origin[1])*scale];
  const peak=Math.max(...f.p);
  if(peak>0) {
    f.p.forEach((p,j)=>{
      if(p < peak*0.01) return;
      const [x,y]=xy(trace.points[j]), radius=scale*.47;
      const grad=ctx.createRadialGradient(x,y,1,x,y,radius);
      grad.addColorStop(0,'rgba(255,109,15,'+(.9*Math.sqrt(p/peak))+')');
      grad.addColorStop(1,'rgba(255,184,42,0)');
      ctx.fillStyle=grad; ctx.fillRect(x-radius,y-radius,radius*2,radius*2);
    });
  }
  ctx.lineCap='round';ctx.lineJoin='round';ctx.beginPath();
  trace.frames.slice(0,i+1).forEach(p=>{ if(p.pose)ctx.lineTo(...xy(p.pose)); });
  ctx.strokeStyle='white';ctx.lineWidth=11;ctx.stroke();
  ctx.strokeStyle='#175afa';ctx.lineWidth=6;ctx.stroke();
  if(f.pose){
    const [x,y]=xy(f.pose);
    ctx.beginPath();ctx.arc(x,y,23,0,2*Math.PI);ctx.fillStyle='#165afa30';ctx.fill();
    ctx.beginPath();ctx.arc(x,y,12,0,2*Math.PI);ctx.fillStyle='#115be8';ctx.fill();
    ctx.strokeStyle='white';ctx.lineWidth=4;ctx.stroke();
  }
  $('elapsed').textContent=fmt(f.t)+' / '+fmt(trace.frames.at(-1).t)+' s';
  $('phase').textContent='窗 '+(i+1)+' · '+(actions[f.action]||'采样')+' · '+(f.detected?'已检出':'未检出');
  $('evidence').textContent=(f.eligible?'可停听':'非停听窗')+'　证据 '+fmt(f.evidence,2)+
    '　视点 '+(f.viewpoint_count??'—')+'　区域后验 '+fmt(f.posterior,2)+'　机器人附近后验 '+fmt(f.robot_posterior,2);
  $('feedback').textContent='位置峰值 '+ratio(peak,1)+'　连续确认 '+(f.streak??'—')+' 窗　'+note(batch.rows[selected]);
}
function note(r) {
  return r.health.length ? '请检查 '+r.health.join('、') : r.note || r.reason || r.phase || labels[status(r)];
}
function stop(){
  clearInterval(timer);timer=null;$('play').textContent='▶';
}
function pauseFollow(){
  following=false;
  $('follow').classList.remove('on');$('follow').textContent='跟随当前';
}
$('play').onclick=()=>{
  if(timer) return stop();
  pauseFollow();
  if($('seek').value===$('seek').max) $('seek').value=0;
  draw();$('play').textContent='Ⅱ';
  timer=setInterval(()=>{
    $('seek').stepUp();draw();
    if($('seek').value===$('seek').max)stop();
  },250);
};
$('seek').oninput=()=>{stop();pauseFollow();draw();};
async function get(url) {
  const response=await fetch(url,{signal:AbortSignal.timeout(12000)});
  if(!response.ok)throw new Error('HTTP '+response.status);
  return response.json();
}
async function loadTrace(){
  const row=batch.rows[selected], id=++request;
  const path='/api/trace/'+which+'/'+selected;
  const changed=key!==path || trace.attempt!==row.attempt;
  $('trial').textContent='#'+String(selected+1).padStart(3,'0')+'　'+strategies[row.strategy]+' · '+scene(row);
  $('detail').textContent='种子 '+row.seed+'　'+(row.scenario.includes('holdout')?'留出场景':'开发或扩展场景')+'　'+(row.phase||labels[status(row)]);
  if(changed){
    stop(); trace={points:[],frames:[],attempt:row.attempt};key=path;
    $('evidence').textContent='';$('feedback').textContent=note(row);
    $('empty').hidden=false;$('empty').textContent='正在读取观测…';
    $('phase').textContent=row.phase||labels[status(row)];
    $('play').disabled=$('seek').disabled=true;$('elapsed').textContent='—';draw();
  }
  try{
    const next=await get(path+'/'+trace.frames.length);
    if(id!==request)return;
    if(next.after && next.after===trace.frames.length)trace.frames.push(...next.frames);
    else trace={...next,attempt:row.attempt};
    const n=trace.frames.length;
    $('empty').hidden=!!n;$('empty').textContent=row.phase ? row.phase+' · 等待首个观测窗' : '暂无观测记录';
    $('seek').max=Math.max(n-1,0);
    if(changed||following)$('seek').value=$('seek').max;
    $('play').disabled=$('seek').disabled=n<2;
    draw();
  }catch(e){
    if(id===request){$('empty').hidden=false;$('empty').textContent='观测记录读取失败 · '+e.message;}
  }
}
function overview(){
  const done=batch.rows.filter(scored), success=done.filter(r=>r.status==='PASSED');
  const errors=batch.rows.filter(issue), timeouts=done.filter(r=>status(r)==='TIMEOUT');
  const t=batch.times;
  const remaining=t.total*(batch.total-batch.done);
  const eta=batch.complete?'已完成':data.service!=='active'?'暂停估算':!t.total||batch.timed<3?'估算中':remaining<3600?
    '约 '+Math.ceil(remaining/60)+' 分钟':'约 '+fmt(remaining/3600)+' 小时';
  const metric=(title,value,detail)=>'<div class="metric"><div class="sub">'+title+'</div><strong>'+value+'</strong><div class="sub">'+detail+'</div></div>';
  $('subtitle').textContent=batch.name+'　/　版本 '+batch.revision.slice(0,7)+'　/　'+(which?'正式配对实验':'24 秒联调，仅验证执行链路');
  $('overview').innerHTML=metric('已完成 · '+ratio(batch.done,batch.total),batch.done+' <small>/ '+batch.total+'</small>',
    '<div class="track"><i data-width="'+ratio(batch.done,batch.total)+'"></i></div>')+
    metric('确认成功',success.length,'成功率 '+ratio(success.length,done.length)+
      ' · 无接触确认 '+(batch.contact_free_successes??'待核实'))+
    metric('任务超时',timeouts.length,'超时率 '+ratio(timeouts.length,done.length))+
    metric('预计剩余',eta,batch.complete?'已评分 '+done.length+' 条':'按 '+batch.timed+' 条耗时中位数估算');
  const strategySet=[...new Set(batch.rows.map(r=>r.strategy))];
  if($('filter').dataset.batch!==batch.name){
    $('filter').dataset.batch=batch.name;
    $('filter').replaceChildren(new Option('全部策略',''), ...strategySet.map(s=>new Option(strategies[s],s)));
  }
  const comparison=batch.comparisons[$('group').value];
  const paired=comparison.indices.map(i=>batch.rows[i]);
  $('paired').textContent='仅统计完整配对块 · '+comparison.done+' / '+comparison.total+
    ($('group').value==='ablation' && batch.revision==='44d6554eb4f45401c3e1815648319caf3d64e975'?' · 本版本同时改变多项机制':'');
  $('strategies').innerHTML='<table><thead><tr><th>策略</th><th>确认 / 总数</th><th>超时率</th><th>平均行程 m</th></tr></thead><tbody>'+
    comparison.strategies.map(s=>{
      const group=paired.filter(r=>r.strategy===s);
      return '<tr><td>'+strategies[s]+'</td><td>'+group.filter(r=>r.status==='PASSED').length+' / '+group.length+
        '</td><td>'+ratio(group.filter(r=>status(r)==='TIMEOUT').length,group.length)+'</td><td>'+fmt(avg(group.map(r=>r.distance)),2)+'</td></tr>';
    }).join('')+'</tbody></table>';
  $('timing').innerHTML=t.total ? [['任务执行',t.task],['启动及清理',t.overhead],['其中 · 构建',t.build],['其中 · 制图',t.grid]].map(([text,v])=>
    '<div class="line"><span>'+text+'</span><div class="track"><i data-width="'+ratio(v||0,t.total)+'"></i></div><b>'+fmt(v)+' s</b></div>').join('')+
    '<div class="sub">总用时 '+fmt(t.total)+' s · '+(batch.estimated_grid?'制图含配置准备，按文件时间估算':'准备耗时按日志实测')+'</div>':'<p class="sub">第一条试次结束后显示分项耗时</p>';
  document.querySelectorAll('.track i').forEach(el=>{el.style.width=el.dataset.width;});
  $('verification').textContent=batch.verified?'全批重放通过':batch.complete?'等待重放核验':'全批重放待执行';
  const notes=[];
  if(errors.length)notes.push(errors.length+' 条记录需检查，请筛选「需检查」');
  if(data.disk<8)notes.push('可用空间低于 8 GiB，下一条无法启动');
  if(data.service!=='active'&&!batch.complete)notes.push('后台服务未运行或无法核实');
  const still=done.filter(r=>r.note?.startsWith('首站')).length;
  $('diagnostics').className=notes.length?'bad':'ok';
  $('diagnostics').textContent=(notes.join('。')||'未发现执行故障或记录异常')+(still?'。'+still+' 条首站时间不足。':'');
  $('system').innerHTML='<span>CPU <b>'+fmt(data.cpu,0)+'%</b></span><span>内存 <b>'+fmt(data.memory,0)+'%</b></span><span>磁盘可用 <b class="'+(data.disk<8?'bad':'')+'">'+fmt(data.disk,2)+' GiB</b></span>';
}
function records(){
  const filtered=batch.rows.filter(r=>(!$('filter').value||r.strategy===$('filter').value)&&
    (!$('status').value||($('status').value==='issue'?issue(r):status(r)===$('status').value)));
  const sorted=filtered.filter(r=>r.status!=='PENDING').reverse().concat(filtered.filter(r=>r.status==='PENDING'));
  const pages=Math.max(1,Math.ceil(sorted.length/8)); page=Math.min(page,pages-1);
  $('trials').innerHTML=sorted.slice(page*8,page*8+8).map(r=>
    '<tr class="'+(r.index===selected?'current':'')+'"><td>#'+String(r.index+1).padStart(3,'0')+'</td><td>'+scene(r)+'</td><td>'+strategies[r.strategy]+
    '</td><td>'+Number(r.seed)+'</td><td><span class="tag '+style(r)+'">'+(issue(r)?'⚠ ':'')+labels[status(r)]+'</span></td><td>'+
    fmt(r.duration_sim_s)+'</td><td>'+fmt(r.distance,2)+'</td><td>'+fmt(r.clearance,3)+'</td><td><button data-row="'+r.index+'" '+
    (r.attempt?'':'disabled')+'>查看</button></td></tr>').join('') || '<tr><td colspan="9">没有匹配的记录</td></tr>';
  $('count').textContent='共 '+sorted.length+' 条';
  $('page').textContent=(page+1)+' / '+pages;
  $('prev').disabled=!page;$('next').disabled=page+1===pages;
}
$('trials').onclick=e=>{
  if(e.target.dataset.row===undefined)return;
  selected=Number(e.target.dataset.row);pauseFollow();key='';records();loadTrace();
  document.querySelector('.map').scrollIntoView({behavior:'smooth',block:'center'});
};
$('prev').onclick=()=>{page--;records();};$('next').onclick=()=>{page++;records();};
$('filter').onchange=$('status').onchange=()=>{page=0;records();};
function render(){
  batch=data.batches[which];
  $('formal').classList.toggle('selected',which===1);$('smoke').classList.toggle('selected',which===0);
  if(following){
    selected=(batch.rows.find(r=>r.status==='RUNNING')||batch.rows.filter(r=>r.attempt).at(-1)||batch.rows[0]).index;
    $('follow').classList.add('on');$('follow').textContent=batch.complete?'最新记录':'跟随中';
  }
  overview();records();
  if((following&&!batch.complete)||!trace.frames.length||key!=='/api/trace/'+which+'/'+selected)loadTrace();
}
function choose(n){
  if(!data)return;
  which=n;page=0;following=true;stop();$('status').value='';$('filter').value='';render();
}
$('group').onchange=()=>{if(data)overview();};
$('formal').onclick=()=>choose(1);$('smoke').onclick=()=>choose(0);
$('follow').onclick=()=>{if(data){stop();following=true;render();}};
async function refresh(){
  if(refreshing)return;
  refreshing=true;
  try{
    data=await get('/api/status');
    $('service').textContent=data.service==='active'?'服务运行中':data.batches.every(b=>b.verified)?'全部完成':'服务未确认';
    $('service').className=data.service==='active'?'ok':'warning';
    $('clock').textContent='更新于 '+new Date(data.timestamp*1000).toLocaleTimeString('zh-CN',{hour12:false});
    $('error').hidden=true;render();
  }catch(e){
    $('error').textContent='更新失败，保留上次数据。'+e.message;$('error').hidden=false;
    $('service').textContent='连接异常';$('service').className='bad';
  }finally{refreshing=false;}
}
$('refresh').onclick=refresh;
refresh();setInterval(()=>{if(!document.hidden)refresh();},10000);
document.addEventListener('visibilitychange',()=>{if(!document.hidden)refresh();});
