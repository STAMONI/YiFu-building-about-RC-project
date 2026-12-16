'use strict';
const lab = {templates:{}, tuning:{}, result:null, module:'planning', epoch:0, progress:1,
             running:false, playback:false, liveReady:false, liveSamples:[], drafts:{}, autoShadow:false};
const modules={
  perception:['感知','雷达、相机与 IMU 提供障碍和姿态观测。回放图显示参考点到障碍边界的距离。','障碍距离 · m','obstacle_distance_m'],
  localization:['定位','把车体位置和航向转换到地图坐标系。坡道补偿使用 IMU 俯仰角区分坡面和姿态误差。','IMU 俯仰 · deg','pitch_deg'],
  planning:['规划','用前视距离与边界代价比较轨迹，再把选中轨迹交给控制。','横向跟踪误差 · cm','tracking_error_cm'],
  control:['控制','观察目标速度和实际速度的差异。学生输出只在影子模型上计算。','速度 · m/s','actual_speed_mps'],
};
const settings={lookahead_m:['0.01','m'],cruise_speed:['0.01','m/s'],k_soft:['0.05','']};
const editor=byId('code');
const selected=()=>byId('lab-select').value;
const escaped=value=>value.replace(/[&<>]/g, ch=>({'&':'&amp;','<':'&lt;','>':'&gt;'})[ch]);
let sampleLast=0;

function initArchitecture(){
  const host=byId('arch-buttons');
  for(const [key, info] of Object.entries(modules)){
    const button=document.createElement('button');button.textContent=info[0];button.dataset.module=key;
    button.addEventListener('click',()=>setModule(key));host.append(button);
  }
  setModule(lab.module);
}
function setModule(key){
  lab.module=key;
  const info=modules[key];
  byId('module-detail').textContent=info[1];byId('chart-title').textContent=info[2];
  document.querySelectorAll('[data-module]').forEach(button=>button.setAttribute('aria-pressed',String(button.dataset.module===key)));
}
function buildTuning(defaults){
  for(const [key, bounds] of Object.entries(defaults)){
    const label=document.createElement('label'), title=document.createElement('span'), input=document.createElement('input'), out=document.createElement('output');
    title.textContent=key;input.type='range';input.min=bounds.min;input.max=bounds.max;input.step=settings[key][0];
    input.value=bounds.default;input.id=key;out.htmlFor=key;
    const update=()=>{lab.tuning[key]=Number(input.value);out.value=input.value;};
    update();input.addEventListener('input',()=>{update();resetResultForEdit();});
    label.append(title,input,out);byId('tuning').append(label);
  }
}
function syncScroll(){
  byId('numbers').scrollTop=editor.scrollTop;
  byId('highlight').scrollTop=editor.scrollTop;
  byId('highlight').scrollLeft=editor.scrollLeft;
}
function drawCode(){
  const tokens=/(#[^\n]*|\b(?:def|return|for|in|if|elif|else|import|as|break|continue|and|or|not)\b|\b\d+(?:\.\d+)?\b|\b(?:np|range|len|min|max|abs)\b)/g;
  const source=editor.value;
  let html='',pos=0;
  for(const match of source.matchAll(tokens)){
    const tok=match[0],kind=tok.startsWith('#')?'comment':/^\d/.test(tok)?'num':/^(np|range|len|min|max|abs)$/.test(tok)?'fn':'key';
    html+=escaped(source.slice(pos,match.index))+`<span class="token-${kind}">${escaped(tok)}</span>`;
    pos=match.index+tok.length;
  }
  byId('highlight').innerHTML=html+escaped(source.slice(pos))+'\n';
  byId('numbers').textContent=source.split('\n').map((_,i)=>i+1).join('\n');
  syncScroll();
}
function updateSubmission(){
  byId('save-score').disabled=!lab.result?.evaluation_id||lab.stale;
}
function resetResultForEdit(){
  if(lab.result){lab.stale=true;updateSubmission();byId('lab-status').textContent='参数或代码已调整，重新运行可更新结果';}
}
function loadTemplate({reset=false}={}){
  const key=selected(), template=lab.templates[key];
  if(!template)return;
  if(reset)delete lab.drafts[key];
  editor.value=lab.drafts[key]??template.code;
  byId('lab-task').textContent=template.task;
  editor.scrollTo(0,0);drawCode();
  if(!reset){lab.result=null;lab.stale=false;lab.playback=false;updateScores();}
  else resetResultForEdit();
  refreshRanks();
}
function stopShadow(){lab.autoShadow=false;byId('run-code').textContent='运行评测 ▸';}
function updateSource(){
  const isLive=byId('lab-mode').value==='live';
  byId('lab-source-status').textContent=isLive?(lab.liveReady?'位姿与参考路径已连接':'等待实时位姿与参考路径'):'确定性测试场景';
  byId('telemetry-source').textContent=isLive?'实时 ROS':'标准回放';
  if(!isLive){lab.liveSamples=[];stopShadow();}
  byId('run-code').disabled=!selected()||lab.running||(isLive&&(!lab.liveReady||selected()!=='pursuit'));
  if(isLive&&selected()!=='pursuit')byId('lab-status').textContent='实时影子评测仅支持 Pure Pursuit';
}
function updateScores(){
  const data=lab.result?.scores;
  for(const key of ['tracking','smoothness','safety'])byId('score-'+key).textContent=data?data[key].toFixed(1):'—';
  byId('score-latency').textContent=data?data.latency_ms.toFixed(2):'—';
  byId('latency-grade').textContent=data?`耗时 ${data.latency.toFixed(1)} / 100`:'耗时得分 · P95';
  byId('score-latency').title=data?`耗时得分 ${data.latency.toFixed(1)} / 100 · 最大单帧 ${data.max_frame_ms.toFixed(2)} ms`:'';
  const guard=byId('guard');
  guard.classList.toggle('warn',!!data&&!data.safety);
  guard.textContent=!data?'护栏待评测':data.interventions?`模拟护栏介入 ${data.interventions} 次`:
    data.collision?'模拟碰撞警报':data.radius_violation?'转弯半径不足':'模拟护栏 · 通过';
  byId('shadow-empty').hidden=!!lab.result;
  updateSubmission();
}
async function evaluate(){
  if(lab.running||!selected())return;
  const source=byId('lab-mode').value;
  const experiment=selected(),code=editor.value,tuning={...lab.tuning};
  lab.running=true;updateSource();
  byId('lab-status').textContent='正在运行评测…';
  try{
    const result=await api('/api/teaching/evaluate',{experiment,code,tuning,source});
    if(selected()!==experiment||byId('lab-mode').value!==source)return;
    lab.result=result;lab.stale=code!==editor.value||Object.keys(tuning).some(key=>tuning[key]!==lab.tuning[key]);
    if(source==='replay'&&!reduceMotion.matches){lab.progress=0;lab.epoch=performance.now();lab.playback=true;}
    else{lab.progress=1;lab.playback=false;}
    updateScores();
    byId('lab-status').textContent=`横向指标 ${result.scores.error_cm} cm · ${result.source==='live_shadow'?'实车输入':result.evaluation_id?'标准评测':'调参回放'}`;
  } catch(error){byId('lab-status').textContent=error.message;stopShadow();}
  finally{lab.running=false;updateSource();}
}
async function refreshRanks(){
  try{
    const data=await api('/api/teaching/leaderboard');
    const view=data.leaders.filter(row=>row.experiment===selected());
    const body=byId('rankings');
    body.replaceChildren(...(view.length?view.map((entry,index)=>{
      const tr=document.createElement('tr');
      [String(index+1).padStart(2,'0'),entry.name,entry.score.toFixed(1),entry.latency_ms.toFixed(2)+' ms'].forEach(value=>{
        const td=document.createElement('td');td.textContent=value;tr.append(td);
      });return tr;
    }):[emptyRanking()]));
  }catch(error){notice(error.message);}
}
function emptyRanking(){
  const row=document.createElement('tr'),cell=document.createElement('td');
  cell.colSpan=4;cell.textContent='本实验还没有课堂成绩';row.append(cell);return row;
}
function trajectoryPlot(){
  const {ctx,width,height}=fitCanvas(byId('shadow'));
  ctx.clearRect(0,0,width,height);
  const data=lab.result;
  const std=pointList(data?.reference),student=pointList(data?.student),all=std.concat(student);
  let minX=0,maxX=6,minY=-1.5,maxY=1.5;
  if(all.length){
    minX=Math.min(...all.map(p=>p[0]))-.35;maxX=Math.max(...all.map(p=>p[0]))+.35;
    minY=Math.min(...all.map(p=>p[1]))-.65;maxY=Math.max(...all.map(p=>p[1]))+.65;
  }
  const scale=Math.min((width-46)/(maxX-minX),(height-54)/(maxY-minY));
  if(scale<=0)return;
  const project=([x,y])=>[width/2+(x-(minX+maxX)/2)*scale,height/2-(y-(minY+maxY)/2)*scale];
  ctx.fillStyle='#f4f9fa';ctx.fillRect(0,0,width,height);
  const a=project([width/(2*scale)+(minX+maxX)/2,-height/(2*scale)+(minY+maxY)/2]);
  const b=project([-width/(2*scale)+(minX+maxX)/2,height/(2*scale)+(minY+maxY)/2]);
  const step=scale>=46?scale*.5:scale;
  if(step>0){
    ctx.strokeStyle='#cbdce0';ctx.lineWidth=.7;ctx.beginPath();
    for(let x=((a[0]+b[0])/2)%step;x<width;x+=step){ctx.moveTo(x,0);ctx.lineTo(x,height);}
    for(let y=((a[1]+b[1])/2)%step;y<height;y+=step){ctx.moveTo(0,y);ctx.lineTo(width,y);}
    ctx.stroke();
  }
  if(!all.length)return;
  const bounds=std.length?std:student;
  ctx.lineCap='round';ctx.lineJoin='round';
  strokePath(ctx,bounds,project,'#c6e4dc84',scale*.49);
  for(const obst of data.obstacles||[]){
    const [x,y]=project(obst);
    ctx.beginPath();ctx.arc(x,y,obst[2]*scale,0,Math.PI*2);ctx.fillStyle='#f8c16a88';ctx.fill();
    ctx.strokeStyle='#b5701a';ctx.lineWidth=1.3;ctx.stroke();
  }
  const prefix=(list)=>list.slice(0,Math.max(1,Math.ceil(list.length*lab.progress)));
  strokePath(ctx,bounds,project,'#048459',2.8);
  strokePath(ctx,prefix(student),project,'#0089aa',2.65,[6,5]);
  const guard=pointList(data.guard?.safe_prefix);
  if(data.guard?.trigger&&guard.length&&lab.progress>=guard.length/Math.max(1,student.length)){
    const [x,y]=project(guard.at(-1));
    ctx.beginPath();ctx.moveTo(x-6,y-6);ctx.lineTo(x+6,y+6);ctx.moveTo(x+6,y-6);ctx.lineTo(x-6,y+6);
    ctx.strokeStyle='#bc4b11';ctx.lineWidth=2.5;ctx.stroke();
  }
  const dot=(path,color)=>{
    const [x,y]=project(pathPoint(path,lab.progress));ctx.beginPath();ctx.arc(x,y,5,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
    ctx.strokeStyle='#ffffff';ctx.lineWidth=1.5;ctx.stroke();
  };
  if(std.length)dot(std,'#048459');
  if(student.length)dot(student,'#0089aa');
  ctx.fillStyle='#4e6b7a';ctx.font='10px ui-monospace,monospace';ctx.fillText('MAP / m',10,16);
}
function chartPlot(){
  const {ctx,width,height}=fitCanvas(byId('chart'));
  ctx.clearRect(0,0,width,height);
  const source=byId('lab-mode').value;
  const samples=lab.result?.samples||[];
  let curves=[],units='';
  if(source==='live'){
    curves=[lab.liveSamples.map(row=>row[modules[lab.module][3]])];
    if(lab.module==='control')curves.push(lab.liveSamples.map(row=>row.target_speed_mps));
  }else if(lab.result){
    if(lab.module==='planning')curves=[samples.map(s=>s[1]).slice(0,Math.ceil(samples.length*lab.progress))];
    if(lab.module==='control')curves=[samples.map(s=>s[2]).slice(0,Math.ceil(samples.length*lab.progress)),
                                      samples.map(()=>lab.tuning.cruise_speed)];
    if(lab.module==='perception'&&lab.result.obstacles?.length){
      curves=[lab.result.student.map(([x,y])=>Math.min(...lab.result.obstacles.map(([ox,oy,r])=>Math.hypot(x-ox,y-oy)-r)))];
    }
  }
  units=modules[lab.module][2].split(' · ').at(-1);
  const valid=curves.flat().filter(finite);
  ctx.strokeStyle='#cbdde1';ctx.beginPath();
  for(let i=1;i<=4;i++){const y=i*height/5;ctx.moveTo(0,y);ctx.lineTo(width,y);}
  ctx.stroke();
  byId('chart-value').textContent=valid.length?`${(curves[0].filter(finite).at(-1)??valid.at(-1)).toFixed(2)} ${units}`:'—';
  if(!valid.length){
    ctx.fillStyle='#64808f';ctx.font='11px sans-serif';ctx.fillText(source==='live'?'等待此模块的 ROS 遥测':'此回放尚无该模块数据',6,height*.56);
    return;
  }
  const min=Math.min(0,...valid), max=Math.max(min+.025,...valid);
  const project=([x,y])=>[x*Math.max(1,width-4)+2,height-5-(y-min)/(max-min)*(height-11)];
  curves.forEach((series,index)=>{
    const points=series.map((y,i)=>[i/Math.max(1,series.length-1),y]).filter(p=>finite(p[1]));
    strokePath(ctx,points,project,index?'#c27c23':'#087c91',1.8,index?[4,3]:[]);
  });
}
function animate(now){
  if(lab.playback){lab.progress=clamp((now-lab.epoch)/3100,0,1);if(lab.progress>=1)lab.playback=false;}
  trajectoryPlot();
  if(now-sampleLast>120){sampleLast=now;chartPlot();}
  requestAnimationFrame(animate);
}
async function livePoll(){
  if(byId('lab-mode').value==='live'){
    try{
      const data=await api('/api/state');
      const topics=data.ros?.topics||{};
      lab.liveReady=topics.pose?.age_s<=1.5&&topics.trajectory?.age_s<=1.5&&topics.trajectory?.data?.frame_id==='map';
      if(topics.telemetry?.age_s<=1.5){lab.liveSamples.push(topics.telemetry.data); if(lab.liveSamples.length>110)lab.liveSamples.shift();}
    }catch{lab.liveReady=false;}
    updateSource();
    if(lab.autoShadow&&lab.liveReady&&selected()==='pursuit'&&!lab.running)evaluate();
  }
  setTimeout(livePoll,850);
}
editor.addEventListener('input',()=>{lab.drafts[selected()]=editor.value;drawCode();resetResultForEdit();});
editor.addEventListener('scroll',syncScroll);
editor.addEventListener('keydown',event=>{
  if(event.key==='Tab'&&!event.shiftKey){
    event.preventDefault();editor.setRangeText('    ',editor.selectionStart,editor.selectionEnd,'end');
    editor.dispatchEvent(new Event('input'));
  }
  if((event.metaKey||event.ctrlKey)&&event.key==='Enter'){event.preventDefault();byId('run-code').click();}
});
byId('lab-mode').addEventListener('change',()=>{stopShadow();updateSource();});
byId('lab-select').addEventListener('change',()=>{stopShadow();loadTemplate();updateSource();});
byId('reset-code').addEventListener('click',()=>loadTemplate({reset:true}));
byId('play-shadow').addEventListener('click',()=>{if(lab.result){lab.epoch=performance.now();lab.progress=0;lab.playback=true;}});
byId('run-code').addEventListener('click',()=>{
  if(byId('lab-mode').value==='live'){
    lab.autoShadow=!lab.autoShadow;
    byId('run-code').textContent=lab.autoShadow?'停止影子评测':'运行评测 ▸';
    if(!lab.autoShadow)return;
  }
  evaluate();
});
byId('submit-score').addEventListener('submit',async event=>{
  event.preventDefault();
  if(!lab.result?.evaluation_id||lab.stale)return;
  try{
    await api('/api/teaching/leaderboard',{name:byId('nickname').value,evaluation_id:lab.result.evaluation_id});
    lab.result.evaluation_id=null;updateSubmission();await refreshRanks();notice('已提交到课堂排行榜');
  }catch(error){notice(error.message);}
});
async function boot(){
  initArchitecture();
  try{
    const data=await api('/api/teaching/templates');
    lab.templates=data.templates;buildTuning(data.tuning);
    const select=byId('lab-select');
    for(const [key,value] of Object.entries(lab.templates)){const option=document.createElement('option');option.value=key;option.textContent=value.title;select.append(option);}
    loadTemplate();updateSource();
  }catch(error){byId('lab-status').textContent=error.message;}
  animate(performance.now());livePoll();
}
boot();
