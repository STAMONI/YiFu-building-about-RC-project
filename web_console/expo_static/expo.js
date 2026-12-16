'use strict';

const scenarios = {
  slam: ['⌖','SLAM 实时建图','MAPPING','演示扫描与地图构建', [[-4,-2],[-2,-2],[1,-2],[3,-1.5],[4,0],[3.6,1.8],[1,2],[-2,2]]],
  cruise: ['↻','基础自动循迹','环线巡航 · 点击设终点','巡航中', [[-4,-2],[3,-2],[4.5,-1],[4.5,1],[3,2],[-3,2],[-4.5,1],[-4.5,-1],[-4,-2]]],
  shuttle: ['◇','萝卜快跑 · 乘客接驳','PASSENGER SHUTTLE','接驳路线',[[-4,-2],[-2,-2],[1,-2],[4,-1.8],[4,1.6],[2,2],[-1,2]]],
  delivery: ['▣','货拉拉 · 大车借道送货','CARGO DELIVERY','驶向取送货点',[[-4,2],[-2,2],[.6,1.9],[2.3,1.3],[3.5,0],[4,-1.8],[2.2,-2.2],[-2,-2.2]]],
  detour: ['△','施工区借道与障碍绕行','WORK ZONE BYPASS','绕避施工区',[[-4,-2],[-2.1,-2],[-1.1,-1.25],[.9,-1.25],[2.1,-2],[4,-2]]],
  reverse: ['↶','倒车入库','REVERSE PARKING','低速倒车入库',[[1.5,2],[2.7,2],[3.1,1.6],[2.9,1.1],[2.3,.5],[2.2,-.25]]],
  parallel: ['⇄','侧方入库','PARALLEL PARKING','低速侧方入库',[[3.3,-2],[2.7,-2],[1.8,-1.8],[1,-1.34],[.4,-1.3],[-.5,-1.32]]],
  overtake: ['⇈','鱼香 ROS · 双车超越','V2V OVERTAKE','跟车观察',[[-4.4,-2],[-2.6,-2],[-1.5,-1.18],[.7,-1.16],[2.2,-2],[4.5,-2]]],
  meeting: ['⇆','窄路会车礼让','NARROW PASS','等待邻车通过',[[-4.4,2],[-2.0,2],[-1.0,2.65],[.9,2.65],[2.0,2],[4.5,2]]],
  signals: ['◉','红绿灯与坡道','SIGNALS & GRADE','识别道路信号',[[-4.3,-2],[-1.1,-2],[1.9,-2],[4,-1.8],[4,1.2],[3.5,2],[1,2],[-1,2]]],
};
const ui = { mode:'preview', scenario:'cruise', snapshot:null, elapsed:0, previous:0,
             observedPhase:'', speech:false, zoom:1, mediaAt:0, statsAt:0, stopPending:false,
             localStop:false, busyScenario:false, profilePending:false, maps:{}, events:[] };
const palette = {cyan:'#00f0ff', green:'#10b981', amber:'#f59e0b', red:'#ef4444', ink:'#d8e5f0'};
const canvas = byId('road');
let operatorToken = '';
let mapAction = '';
let selectedMap = null;
let displayedPlan = [];
let displayedAnchor = null;
let envelopeColor = 0;

function densify(points) {
  const result = [];
  for (let i = 0; i < points.length - 1; i++) {
    const p0 = points[Math.max(0,i-1)], p1 = points[i], p2 = points[i+1], p3 = points[Math.min(points.length-1,i+2)];
    for (let j=0;j<18;j++) {
      const t=j/18, t2=t*t, t3=t2*t;
      result.push([0,1].map(k => .5*((2*p1[k])+(-p0[k]+p2[k])*t+
        (2*p0[k]-5*p1[k]+4*p2[k]-p3[k])*t2+(-p0[k]+3*p1[k]-3*p2[k]+p3[k])*t3)));
    }
  }
  result.push(points.at(-1));
  return result;
}
const roads = {
  circuit: densify(scenarios.cruise[4]),
  cross: [[-.5,-2],[-.5,2]],
};
const paths = Object.fromEntries(Object.entries(scenarios).map(([key, value]) => [key,densify(value[4])]));
const borrowScenes = new Set(['delivery','detour','overtake','meeting']);

function sceneButtons() {
  const fragment = document.createDocumentFragment();
  Object.entries(scenarios).forEach(([key, info]) => {
    const button = document.createElement('button');
    button.type = 'button'; button.className = 'scenario'; button.dataset.scenario = key;
    const icon = document.createElement('span'); icon.className = 'glyph'; icon.textContent = info[0]; icon.setAttribute('aria-hidden','true');
    const name = document.createElement('span'), title = document.createElement('strong'), english = document.createElement('small');
    title.textContent = info[1]; english.textContent = info[2]; name.append(title,english);
    const arrow = document.createElement('span'); arrow.className='arrow'; arrow.textContent='›'; arrow.setAttribute('aria-hidden','true');
    button.append(icon,name,arrow); button.addEventListener('click', () => selectScenario(key)); fragment.append(button);
  });
  byId('scenarios').append(fragment);
}
function fresh(key, limit = 2) {
  const entry = ui.snapshot?.ros?.topics?.[key];
  return entry && entry.age_s <= limit ? entry.data : null;
}
function safety() {
  const state = ui.snapshot?.safety?.[ui.mode];
  return ui.mode === 'preview' ? (state || {latched:ui.localStop}) : (state || {available:false});
}
function isStopped() { return !!(safety().latched || ui.stopPending || (ui.mode === 'live' && !safety().available)); }
async function selectScenario(key) {
  if (ui.busyScenario) return;
  ui.busyScenario = true;
  try {
    const body = {id:key, mode:ui.mode};
    const result = ui.mode==='live' && !['slam','cruise'].includes(key) ? await operatorApi('/api/exhibition/scenario', body)
                                  : await api('/api/exhibition/scenario', body);
    ui.scenario = key; ui.elapsed = 0; ui.observedPhase = '';
    if (key === 'slam' || key === 'cruise') byId('site-tools').open = true;
    eventLine(scenarios[key][1], ui.mode === 'preview' ? '模拟' : result.status);
    if (ui.mode === 'live' && !['published','observing'].includes(result.status)) notice('实车场景尚无订阅者');
  } catch (error) { notice(error.message); }
  finally { ui.busyScenario = false; }
}
function setMode(mode) {
  if (ui.mode !== mode) ui.observedPhase = '';
  ui.mode = mode;
  mapAction = '';
  displayedPlan = [];
  if (mode === 'live') refreshMaps();
  byId('preview-mode').setAttribute('aria-pressed', String(mode === 'preview'));
  byId('live-mode').setAttribute('aria-pressed', String(mode === 'live'));
  ['csi','depth'].forEach(key => { byId(key).hidden = true; });
}
function eventLine(title, mode) {
  ui.events.unshift({ title, mode, time:new Date().toISOString() });
  ui.events.length = Math.min(ui.events.length,14);
}
let timelineKey = '';
function renderTimeline() {
  const incoming = ui.snapshot?.events || [];
  const events = [...ui.events,...incoming].sort((a,b) => b.time.localeCompare(a.time));
  const unique = events.filter((e,i) => !events.slice(0,i).some(last => last.title === e.title && Math.abs(Date.parse(last.time)-Date.parse(e.time))<1000)).slice(0,10);
  const key=JSON.stringify(unique);
  if (key === timelineKey) return;
  timelineKey=key;
  byId('events').replaceChildren(...(unique.length ? unique : [{title:'等待场景启动',time:new Date().toISOString()}]).map(event => {
    const li=document.createElement('li'), tm=document.createElement('time');
    tm.textContent = new Date(event.time).toLocaleTimeString('zh-CN',{hour12:false});
    li.append(tm, document.createTextNode(event.title)); return li;
  }));
}
function renderChrome() {
  const simulated=ui.mode==='preview', state=safety(), conn=ui.snapshot?.ros?.connected;
  document.querySelectorAll('.scenario').forEach(button => {
    button.setAttribute('aria-current',String(button.dataset.scenario===ui.scenario));
    const observe=!simulated&&['slam','cruise'].includes(button.dataset.scenario);
    button.disabled=!observe&&(!!state.latched || (!simulated && !state.available));
  });
  byId('data-badge').innerHTML = '<i></i>' + (simulated ? '模拟数据' : conn ? '实车 ROS' : '等待 ROS');
  byId('data-badge').classList.toggle('wait', !simulated && !conn);
  byId('estop').classList.toggle('latched',!!state.latched);
  const stopLabel = state.latched ? '急停已锁存，确认后解除' : simulated ? '锁存预览急停' : '锁存实车急停';
  byId('estop').setAttribute('aria-label', stopLabel);
  byId('estop').title = stopLabel;
  byId('estop-mode').textContent=(simulated?'预览':'实车')+(state.latched?' · 急停锁存':'急停');
  const pubs=ui.snapshot?.ros?.publishers;
  byId('topic-heartbeat').textContent=simulated?'':pubs
    ? [['地图','/map'],['里程计','/odometry/filtered'],['规划','/plan']]
      .map(([name,topic])=>name+(pubs[topic]>0?'在线':'待接入')).join(' · ')
    : '正在读取 ROS 话题';
  byId('statusline').textContent = simulated ? '展台模拟运行' : state.available ? '已连接原控制台安全接口' : '原控制台安全接口待连接';
  renderTimeline();
}
async function sync() {
  try { ui.snapshot=await api('/api/state'); if(ui.mode==='preview') ui.localStop=ui.snapshot.safety.preview.latched; }
  catch { if(ui.mode==='live') ui.snapshot=null; }
  finally { renderChrome(); setTimeout(sync, 330); }
}

function simFrame() {
  const id=ui.scenario, route=paths[id], duration=id==='cruise'?30:16;
  const timer=ui.elapsed % (duration+2);
  let progress=clamp(timer/duration,0,1);
  let traffic='green', speed=.23, phase=scenarios[id][3];
  if (id==='signals') {
    traffic=timer<7?'red':timer<8?'amber':'green';
    progress=timer<7?Math.min(.28,progress):clamp(.28+(timer-7)/14,0,1);
    if(timer>=4.48 && timer<8) { progress=.28; speed=0; phase='信号灯前停车'; }
    else if(progress>.65) phase='坡道 · 低速通行';
  }
  if (id==='meeting' && timer>4 && timer<7) {progress=.25; speed=0;}
  if (timer>=duration && id!=='cruise') { speed=0; phase=id==='shuttle'?'已到接驳点':id==='delivery'?'已到送货点':'场景完成'; }
  const pose=pathPoint(route,progress);
  const before=pathPoint(route,Math.max(0,progress-.012)), after=pathPoint(route,Math.min(1,progress+.012));
  const heading=Math.atan2(after[1]-before[1], after[0]-before[0]);
  const reversing=id==='reverse'||id==='parallel';
  const yaw=reversing?heading+Math.PI:heading;
  const planner=Array.from({length:18},(_,i)=>pathPoint(route,Math.min(1,progress+i*.012)));
  const candidates=Array.from({length:6},(_,i)=>planner.map(([x,y],j)=>{
    const side=(i-2.5)*.20*Math.sin(j/17*Math.PI/2);
    return [x-Math.sin(heading)*side, y+Math.cos(heading)*side];
  }));
  const borrowing=borrowScenes.has(id)&&progress>.26&&progress<.75;
  if(borrowing) phase='借道通行中';
  const cars=[];
  if(id==='overtake' || id==='meeting') cars.push({id:'邻车 02', x:id==='meeting'?5-timer*.53:-2.6+timer*.24,y:id==='meeting'?2:-2,yaw:id==='meeting'?Math.PI:0,speed_mps:.15});
  return { pose:{x:pose[0],y:pose[1],yaw}, heading, speed:isStopped()?0:speed,
           planner,candidates,cars, route, phase, borrowing, traffic, reversing };
}
function liveFrame() {
  const raw=fresh('pose') || (ui.snapshot?.legacy?.pose?.available ? ui.snapshot.legacy.pose : null);
  const plan=fresh('trajectory') || {}, decision=fresh('decision') || {}, telemetry=fresh('telemetry') || {};
  const pose=raw && finite(raw.x) && finite(raw.y) && finite(raw.yaw) ? raw : null;
  const env=fresh('envelope') || {};
  const fleet=fresh('fleet')?.vehicles;
  return {
    pose, heading: pose?.yaw, speed: telemetry.actual_speed_mps, steer: telemetry.steering_rad,
    planner:displayedPlan.length ? displayedPlan : pointList(plan.selected), candidates:Array.isArray(plan.candidates)?plan.candidates.slice(0,12).map(pointList):[],
    cars:Array.isArray(fleet)?fleet.filter(v=>v && finite(v.x)&&finite(v.y)&&finite(v.yaw)).slice(0,8):[],
    route:pointList(plan.global_path), envelope:pointList(env.polygon),
    borrowing:env.borrowing===true||decision.borrowing===true, traffic:decision.traffic,
    phase:decision.label||(pose?'已收到车体位姿':'等待实车位姿'),
  };
}
function projection(width,height,meta) {
  const mapWidth=meta?.available?meta.width*meta.resolution:0;
  const mapHeight=meta?.available?meta.height*meta.resolution:0;
  const yaw=meta?.origin_yaw||0, c=Math.cos(yaw), s=Math.sin(yaw);
  const worldWidth=meta?.available?Math.max(5,Math.abs(c)*mapWidth+Math.abs(s)*mapHeight):12;
  const worldHeight=meta?.available?Math.max(4,Math.abs(s)*mapWidth+Math.abs(c)*mapHeight):7.4;
  const cx=meta?.available?meta.origin_x+(mapWidth*c-mapHeight*s)/2:0;
  const cy=meta?.available?meta.origin_y+(mapWidth*s+mapHeight*c)/2:0;
  const scale=Math.min(width/(worldWidth+1.3),height/(worldHeight*.72+1.4))*ui.zoom;
  const project=([x,y])=>{
    const dy=y-cy, perspective=clamp(1-dy*.035,.62,1.36);
    return [width/2+(x-cx)*scale*perspective,height*.55-dy*scale*.70];
  };
  const unproject=([px,py])=>{
    const dy=(height*.55-py)/(scale*.70);
    return [cx+(px-width/2)/(scale*clamp(1-dy*.035,.62,1.36)),cy+dy];
  };
  return {project,unproject,scale};
}
function polygon(ctx, points, project, fill, stroke) {
  if(points.length<3) return;
  ctx.beginPath(); points.forEach((p,i)=>{const xy=project(p); if(i)ctx.lineTo(...xy);else ctx.moveTo(...xy);});
  ctx.closePath(); ctx.fillStyle=fill; ctx.fill();
  if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();}
}
function box(ctx, [x,y], text, color='#a6c4da') {
  ctx.font='11px ui-monospace, monospace'; ctx.textBaseline='middle';
  const width=ctx.measureText(text).width+13;
  ctx.fillStyle='#0d1825e8'; ctx.strokeStyle='#385368'; ctx.lineWidth=1;
  ctx.beginPath(); ctx.roundRect(x-width/2,y-10,width,20,5); ctx.fill();ctx.stroke();
  ctx.fillStyle=color;ctx.textAlign='center';ctx.fillText(text,x,y);ctx.textAlign='start';
}
function graphicMap(ctx,width,height,project) {
  const grad=ctx.createLinearGradient(0,0,0,height);grad.addColorStop(0,'#101c2d');grad.addColorStop(1,'#0a1724');
  ctx.fillStyle=grad;ctx.fillRect(0,0,width,height);
  for(let x=-17;x<=17;x++) strokePath(ctx,[[x*.5,-6],[x*.5,7]],project,x%4?'#1c314370':'#2c495d8a');
  for(let y=-12;y<=12;y++) strokePath(ctx,[[-9,y*.5],[9,y*.5]],project,y%4?'#1c314370':'#2c495d8a');
}
function stripMap(ctx,img,meta,project,alpha) {
  if(!img?.complete||!img.naturalWidth||!meta?.available) return;
  ctx.save();ctx.globalAlpha=alpha;ctx.imageSmoothingEnabled=false;
  const length=meta.height*meta.resolution;
  const yaw=meta.origin_yaw||0, c=Math.cos(yaw),s=Math.sin(yaw), span=meta.width*meta.resolution;
  const toWorld=(x,y)=>[meta.origin_x+x*c-y*s,meta.origin_y+x*s+y*c];
  const step=Math.max(3,Math.ceil(img.naturalHeight/140));
  for(let row=0;row<img.naturalHeight;row+=step){
    const h=Math.min(step,img.naturalHeight-row);
    const y1=length*(1-row/img.naturalHeight),y2=length*(1-(row+h)/img.naturalHeight);
    const a=project(toWorld(0,y1)),b=project(toWorld(span,y1)),d=project(toWorld(0,y2));
    ctx.save();ctx.transform((b[0]-a[0])/img.naturalWidth,(b[1]-a[1])/img.naturalWidth,
      (d[0]-a[0])/h,(d[1]-a[1])/h,...a);
    ctx.drawImage(img,0,row,img.naturalWidth,h,0,0,img.naturalWidth,h+.3);ctx.restore();
  }
  ctx.restore();
}
function schematic(ctx,project,scale) {
  ctx.lineJoin='round';ctx.lineCap='round';
  for (const points of Object.values(roads)) {
    strokePath(ctx,points,project,'#406072',scale*.92);
    strokePath(ctx,points,project,'#182b3e',scale*.85);
    strokePath(ctx,points,project,'#6d8499',1.1,[8,10]);
  }
  for (const [x,y,label] of [[-3.5,2.7,'A · 接驳'],[1.9,2.7,'B · 下客'],[-3.5,-2.73,'C · 取货'],[3.4,-2.72,'D · 送货']]) {
    const XY=project([x,y]);box(ctx,XY,label,'#b5e6f2');
  }
  const construction=[[-.9,-2.46],[.72,-2.46],[.67,-1.8],[-.98,-1.8]];
  polygon(ctx,construction,project,'#82561a8a','#e6a033');
  box(ctx,project([-.1,-2.51]),'施工围蔽','#ffd18c');
  for(const [x,y,w,h] of [[1.8,-.58,.66,1.1],[.1,-.96,1.15,.39],[-1.08,-.94,1.05,.35]]){
    polygon(ctx,[[x,y],[x+w,y],[x+w,y+h],[x,y+h]],project,'#153f4670','#4f9b9e');
    strokePath(ctx,[[x+.05,y+.05],[x+w-.05,y+.05]],project,'#d6e9e9',1.4,[4,3]);
  }
  box(ctx,project([2.12,.32]),'P · 倒车','#c6f2ee');
  box(ctx,project([.63,-.72]),'P · 侧方','#c6f2ee');
}
function footprint(points,width=.39) {
  if(points.length<2)return [];
  const a=[],b=[];
  points.forEach((p,i)=>{
    const pre=points[Math.max(0,i-1)],next=points[Math.min(points.length-1,i+1)];
    const dist=Math.hypot(next[0]-pre[0],next[1]-pre[1]) || 1;
    const nx=-(next[1]-pre[1])*width/dist,ny=(next[0]-pre[0])*width/dist;
    a.push([p[0]+nx,p[1]+ny]);b.unshift([p[0]-nx,p[1]-ny]);
  });
  return a.concat(b);
}
function estimatedArc(pose,yaw,steering) {
  if(!pose||!finite(steering))return [];
  const curvature=Math.tan(clamp(steering,-.65,.65))/.22;
  return Array.from({length:16},(_,i)=>{
    const d=i*.06;
    return Math.abs(curvature)<.001?[pose.x+d*Math.cos(yaw),pose.y+d*Math.sin(yaw)]:
      [pose.x+(Math.sin(yaw+d*curvature)-Math.sin(yaw))/curvature,
       pose.y+(Math.cos(yaw)-Math.cos(yaw+d*curvature))/curvature];
  });
}
function car(ctx,project,pose,color,label) {
  const c=Math.cos(pose.yaw),s=Math.sin(pose.yaw);
  const at=(x,y)=>[pose.x+x*c-y*s,pose.y+x*s+y*c];
  const body=[at(-.34,-.23),at(.25,-.23),at(.39,-.14),at(.39,.14),at(.25,.23),at(-.34,.23)];
  ctx.save();ctx.shadowBlur=14;ctx.shadowColor=color;
  polygon(ctx,body,project,'#183346',color);ctx.restore();
  polygon(ctx,[at(-.18,-.17),at(.15,-.13),at(.15,.13),at(-.18,.17)],project,'#588096','#acd9e9');
  strokePath(ctx,[at(.4,-.14),at(.4,.14)],project,color,2.5);
  const length=finite(pose.speed_mps)?clamp(pose.speed_mps*1.35,.12,.85):.34;
  strokePath(ctx,[at(.40,0),at(.40+length,0)],project,color,1.8);
  strokePath(ctx,[at(.33+length,-.055),at(.40+length,0),at(.33+length,.055)],project,color,1.1);
  box(ctx,project(at(-.05,.56)),label,color);
}
function refreshMapImage(id,key,version) {
  if(!version||ui.maps[id]?.version===version)return;
  const image=new Image();
  ui.maps[id]={image,version};
  image.src=`/api/map/${key}?v=${encodeURIComponent(version)}`;
  image.onerror=()=>{ if(ui.maps[id]?.image===image) setTimeout(()=>{if(ui.maps[id]?.image===image) delete ui.maps[id];},1800); };
}
function renderMap(data) {
  const {ctx,width,height}=fitCanvas(canvas);
  if(width<20)return;
  const simulated=ui.mode==='preview', scene=fresh('scene',Infinity), map=selectedMap?.meta || ui.snapshot?.legacy?.map;
  const {project,scale}=projection(width,height,simulated?null:map);
  graphicMap(ctx,width,height,project);
  if(simulated) schematic(ctx,project,scale);
  else {
    refreshMapImage('pgm','image',map?.version);
    stripMap(ctx,selectedMap?.image || ui.maps.pgm?.image,map,project,.53);
    const cadMeta=scene?.cad || ui.snapshot?.legacy?.lane_vis;
    refreshMapImage('cad','cad',cadMeta?.version);
    stripMap(ctx,ui.maps.cad?.image,cadMeta,project,.86);
    for (const region of Array.isArray(scene?.polygons)?scene.polygons.slice(0,40):[]) {
      polygon(ctx,pointList(region.points),project,region.kind==='construction'?'#9d5e186e':'#245e6778',
              region.kind==='construction'?palette.amber:'#71b4bb');
    }
    for (const site of Array.isArray(scene?.stations)?scene.stations.slice(0,30):[]) {
      if (finite(site.x)&&finite(site.y)) box(ctx,project([site.x,site.y]),String(site.label??'站点').slice(0,30));
    }
  }
  strokePath(ctx,data.route,project,'#466f90',2,[7,6]);
  for(const path of data.candidates)strokePath(ctx,path,project,'#80c5da61',1.2,[4,3]);
  const predicted=data.planner.length>1?data.planner:estimatedArc(data.pose,data.heading,data.steer);
  const envelope=data.envelope?.length>2?data.envelope:footprint(predicted);
  envelopeColor=lerp(envelopeColor,Number(data.borrowing),.1);
  const rgb=[16,185,129].map((value,i)=>Math.round(lerp(value,[245,158,11][i],envelopeColor)));
  if(data.pose)polygon(ctx,envelope,project,`rgba(${rgb},.29)`,`rgb(${rgb})`);
  strokePath(ctx,displayedPlan.length?displayedPlan:data.planner,project,palette.cyan,2.6);
  if(data.pose)car(ctx,project,data.pose,palette.cyan,'VoxGuard 01');
  for(const other of data.cars){
    if(data.pose) strokePath(ctx,[[data.pose.x,data.pose.y],[other.x,other.y]],project,'#e1a87983',1,[3,5]);
    car(ctx,project,other,palette.amber,String(other.id||'V2V').slice(0,20)+(finite(other.speed_mps)?' · '+other.speed_mps.toFixed(2)+' m/s':''));
  }
  if(data.traffic&&simulated&&ui.scenario==='signals'){
    const [x,y]=project([-1.15,-2.50]);
    ctx.fillStyle='#111a27';ctx.beginPath();ctx.roundRect(x-10,y-26,20,53,6);ctx.fill();
    ['red','amber','green'].forEach((key,i)=>{
      ctx.beginPath();ctx.arc(x,y-16+i*16,5,0,Math.PI*2);ctx.fillStyle=key===data.traffic?palette[key]:'#344456';ctx.fill();
    });
  }
  if(!simulated&&!data.pose)box(ctx,[width*.50,height*.48],'等待实车定位数据');
}
function syntheticFeed(id,depth,data) {
  const cv=byId(id),{ctx,width:w,height:h}=fitCanvas(cv,1);
  if(w<10)return;
  const g=ctx.createLinearGradient(0,0,0,h);
  if(depth){g.addColorStop(0,'#291646');g.addColorStop(.60,'#3b3578');g.addColorStop(1,'#06394e');}
  else {g.addColorStop(0,'#122a3a');g.addColorStop(.52,'#293b4a');g.addColorStop(1,'#19202d');}
  ctx.fillStyle=g;ctx.fillRect(0,0,w,h);
  const vanishing=w*(.50+Math.sin(ui.elapsed*.42)*.11);
  for(let i=0;i<8;i++){
    const depthRatio=i/8, y=h*(.43+depthRatio*depthRatio*.56);
    ctx.strokeStyle=depth?['#6e58ba','#5f5fb3','#4193ae','#37afa6','#b5c56c','#e3a657','#ed7850','#db5b65'][i]:'#374e5a';
    ctx.lineWidth=depth?Math.max(2,i*2):1;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();
  }
  ctx.lineWidth=2;
  for(const xs of [-.55,-.28,.28,.55]){
    ctx.strokeStyle=depth?'#dfbe7a':'#88a6b9';ctx.beginPath();ctx.moveTo(vanishing,h*.43);ctx.lineTo(w*(.5+xs),h);ctx.stroke();
  }
  if(data.cars?.length||data.borrowing){
    ctx.strokeStyle=depth?'#ffa85f':'#39f3e9';ctx.strokeRect(w*.43,h*.38,w*.20,h*.30);
    ctx.fillStyle=ctx.strokeStyle;ctx.font='9px monospace';ctx.fillText(data.cars.length?'V2V 02':'WORK ZONE',w*.43,h*.35);
  }
}
function liveDetections() {
  const {ctx,width,height}=fitCanvas(byId('detections'),1);
  ctx.clearRect(0,0,width,height);
  const overlay=fitCanvas(byId('anchor-box'),1);
  overlay.ctx.clearRect(0,0,overlay.width,overlay.height);
  const img=byId('depth');
  if(ui.mode==='live' && !img.hidden && img.complete && img.naturalWidth && displayedAnchor){
    const anchor=displayedAnchor;
    const box=anchor.bbox_space ? anchor.bbox : anchor.bbox_320x240;
    const space=anchor.bbox_space || [320,240];
    if(Array.isArray(box) && box.length===4 && box.every(finite) && space.every(x=>finite(x)&&x>0)){
      const scale=Math.min(overlay.width/img.naturalWidth,overlay.height/img.naturalHeight);
      const w=img.naturalWidth*scale, h=img.naturalHeight*scale;
      const x=(overlay.width-w)/2+box[0]/space[0]*w, y=(overlay.height-h)/2+box[1]/space[1]*h;
      overlay.ctx.strokeStyle=palette.green;overlay.ctx.lineWidth=2;
      overlay.ctx.strokeRect(x,y,(box[2]-box[0])/space[0]*w,(box[3]-box[1])/space[1]*h);
      overlay.ctx.fillStyle=palette.green;overlay.ctx.font='12px sans-serif';
      overlay.ctx.fillText(anchor.label||'目标',x,Math.max(12,y-4));
    }
  }
  if(ui.mode!=='live'||byId('csi').hidden)return;
  const boxes=fresh('detections')?.boxes;
  if(!Array.isArray(boxes))return;
  for(const boxData of boxes.slice(0,20)){
    const {x,y,w,h,label}=boxData;
    if(![x,y,w,h].every(finite))continue;
    ctx.strokeStyle=palette.cyan;ctx.lineWidth=1.4;ctx.strokeRect(x*width,y*height,w*width,h*height);
    ctx.fillStyle=palette.cyan;ctx.font='10px monospace';ctx.fillText(String(label||'识别').slice(0,25),x*width,Math.max(10,y*height-3));
  }
}
let mediaLoading=false;
async function media() {
  if(mediaLoading)return;
  mediaLoading=true;
  try {
    await Promise.all(['csi','depth'].map(async key=>{
      const img=byId(key); const note=byId(key+'-note');
      if(ui.mode==='preview'){img.hidden=true;note.textContent='合成预览';return;}
      if(!ui.snapshot?.media){img.hidden=true;note.textContent='未接入';return;}
      try{
        const anchor=key==='depth' && byId('anchor-toggle').getAttribute('aria-pressed')==='true'
          ? ui.snapshot?.legacy?.anchor : null;
        const url=anchor?.bbox_frame_id ? '/api/camera/anchor?id='+encodeURIComponent(anchor.bbox_frame_id) : '/api/camera/'+key;
        const response=await fetch(url,{cache:'no-store',signal:AbortSignal.timeout(4000)});
        if(!response.ok || !response.headers.get('Content-Type')?.startsWith('image/'))throw new Error();
        const blob=await response.blob();
        if(ui.mode!=='live')return;
        const prior=img.src;
        img.src=URL.createObjectURL(blob);
        if(prior.startsWith('blob:'))URL.revokeObjectURL(prior);
        if(key==='depth')displayedAnchor=anchor?.bbox_frame_id ? anchor : null;
        img.hidden=false;note.textContent=anchor?.bbox_frame_id?'VLM 推理帧':'实车画面';
      } catch { img.hidden=true;note.textContent='等待图源'; }
    }));
    byId('camera-state').textContent=ui.mode==='preview'?'合成画面':(!byId('csi').hidden||!byId('depth').hidden)?'实车图源':'等待图源';
  } finally {mediaLoading=false;}
}
function renderMetrics(data) {
  byId('speed').textContent=finite(data.speed)?data.speed.toFixed(2):'—';
  byId('yaw').textContent=finite(data.pose?.yaw)?(((data.pose.yaw*180/Math.PI+540)%360)-180).toFixed(0):'—';
  byId('trajectory-count').textContent=data.candidates.length||'—';
  byId('pose-status').textContent=ui.mode==='preview'?'模拟':data.pose?'可用':'待连接';
  byId('pose-origin').textContent=ui.mode==='preview'?'REPLAY':data.pose?'MAP':'';
  const phase=isStopped()?(safety().latched?'急停已锁存':ui.mode==='live'?'安全接口待连接':'正在锁存'):data.phase;
  byId('phase').textContent=phase;
  byId('phase').classList.toggle('borrow',data.borrowing&&!isStopped());
  byId('phase').classList.toggle('stop',isStopped());
  byId('map-source').textContent=ui.mode==='preview'?'示意地图':ui.snapshot?.legacy?.map?.available?'占据栅格 / CAD':'地图待连接';
  if(phase!==ui.observedPhase&&phase){ui.observedPhase=phase;eventLine(String(phase).slice(0,120),ui.mode);renderTimeline();if(ui.speech&&'speechSynthesis' in window){
    const line=new SpeechSynthesisUtterance(phase);line.lang='zh-CN';speechSynthesis.cancel();speechSynthesis.speak(line);
  }}
}
function animate(now) {
  if(!ui.previous)ui.previous=now;
  const delta=Math.min(.056,(now-ui.previous)/1000);
  ui.previous=now;
  if(ui.mode==='preview'&&!isStopped())ui.elapsed+=delta*(reduceMotion.matches?.55:1);
  const data=ui.mode==='preview'?simFrame():liveFrame();
  renderMap(data);
  if(now-ui.mediaAt>350){ui.mediaAt=now;media();}
  if(now-ui.statsAt>125){
    ui.statsAt=now;renderMetrics(data);
    for(const [key,depth] of [['csi',false],['depth',true]]) {
      const cv=byId(key+'-preview');cv.hidden=ui.mode!=='preview';
      if(ui.mode==='preview')syntheticFeed(cv.id,depth,data);
    }
    liveDetections();
  }
  requestAnimationFrame(animate);
}
async function voice(text) {
  if(!text.trim())return;
  byId('wave').classList.add('active');
  try{
    const body={text,mode:ui.mode};
    const result=ui.mode==='live'?await operatorApi('/api/exhibition/voice',body):await api('/api/exhibition/voice',body);
    const copy={preview:'已记录展台指令',published:'已发布给语音模块',no_subscriber:'暂无语音订阅者',offline:'ROS 未连接'};
    byId('voice-status').textContent=copy[result.status]||'消息已记录';
    eventLine(text,ui.mode);
  } catch(error){byId('voice-status').textContent=error.message;}
  finally{setTimeout(()=>byId('wave').classList.remove('active'),900);}
}
async function estop() {
  const mode=ui.mode, state=safety();
  if(mode==='preview'&&!state.latched)ui.stopPending=true;
  try {
    if(state.latched){
      const dialog=byId('release-dialog');
      byId('release-info').textContent=mode==='preview'?'解除展台预览的急停锁存。':'确认场地安全后解除原控制台的实车急停锁存。';
      dialog.showModal();
      const action = await new Promise(resolve=>dialog.addEventListener('close',()=>resolve(dialog.returnValue),{once:true}));
      if(action!=='confirm')return;
    }
    const body={mode,release:!!state.latched,confirm:!!state.latched,epoch:state.epoch};
    const result=mode==='live'?await operatorApi('/api/exhibition/estop',body):await api('/api/exhibition/estop',body);
    if(ui.snapshot?.safety){
      ui.snapshot.safety[mode]={...state,latched:result.estop_latched,epoch:result.epoch||result.drive_epoch};
    } else if(mode==='preview')ui.localStop=result.estop_latched;
    renderChrome();
  } catch(error){notice(error.message);}
  finally{ui.stopPending=false;}
}

async function askOperator() {
  const dialog=byId('operator-dialog'), input=byId('operator-token');
  input.value='';
  dialog.returnValue='';
  dialog.showModal();
  const action=await new Promise(resolve=>dialog.addEventListener('close',()=>resolve(dialog.returnValue),{once:true}));
  if(action==='confirm')operatorToken=input.value.trim();
  input.value='';
  return action==='confirm'&&!!operatorToken;
}

async function operatorApi(path, body) {
  if(!operatorToken && !await askOperator())throw new Error('已取消操作员验证');
  try { return await api(path,body,operatorToken); }
  catch(error) {
    if(error.status===401)operatorToken='';
    throw error;
  }
}

let mapCatalog=[];
async function refreshMaps() {
  try {
    mapCatalog=(await api('/api/exhibition/maps')).maps;
    const select=byId('map-select'), prior=select.value;
    select.replaceChildren(new Option('实时地图',''), ...mapCatalog.map(map=>new Option(map.name,map.name)));
    if(mapCatalog.some(map=>map.name===prior))select.value=prior;
  } catch(error) { byId('site-status').textContent=error.message; }
}

async function baseAction(action, extra={}) {
  const status=byId('site-status');
  if(ui.mode!=='live'){
    if(action==='loop'){ui.scenario='cruise';ui.elapsed=0;displayedPlan=[];status.textContent='正在演示环线';}
    else if(action==='cancel'){ui.localStop=true;displayedPlan=[];status.textContent='已取消预览轨迹';}
    else status.textContent='此功能需要实车 ROS 模式';
    return;
  }
  const execute=byId('motion-confirm');
  const motion=(action==='goal'||action==='loop')&&execute.checked;
  if(motion){
    execute.checked=false;
    if(!confirm('确认现场有人看护、行驶区域清空，并立即启动实车循迹？'))return;
  }
  status.textContent='正在处理…';
  try{
    const result=await operatorApi('/api/exhibition/action',{action,...extra,motion_confirmed:motion});
    const points=pointList(result.path);
    if(points.length)displayedPlan=motion?[]:points;
    if(action==='cancel')displayedPlan=[];
    status.textContent=result.msg||result.message||(action==='save_map'?'地图已保存':action==='calibrate'?'定位初值已发送':motion?'循迹已下发':'操作成功');
    if(action==='save_map')await refreshMaps();
  }catch(error){status.textContent=error.message;}
}

byId('operator').addEventListener('click',()=>askOperator());
if(!['127.0.0.1','localhost','[::1]'].includes(location.hostname)){
  byId('motion-confirm').disabled=true;
  byId('motion-confirm').closest('label').title='实车执行限 Orin 本机';
}
byId('map-save').addEventListener('click',()=>{
  const name=prompt('保存当前 SLAM 栅格的地图名');
  if(name)baseAction('save_map',{name});
});
byId('map-select').addEventListener('change',event=>{
  const data=mapCatalog.find(item=>item.name===event.target.value);
  selectedMap=null;
  if(!data)return;
  if(!data.origin?.every(finite)||![data.width,data.height,data.resolution].every(value=>finite(value)&&value>0)){
    notice('该地图的尺寸或原点无效');return;
  }
  const image=new Image();
  image.src='/api/map/saved?name='+encodeURIComponent(data.name);
  image.onerror=()=>notice('无法加载保存的地图');
  selectedMap={image,meta:{...data,available:true,origin_x:data.origin[0],origin_y:data.origin[1],origin_yaw:data.origin[2]}};
  byId('site-status').textContent='已加载显示地图，运行中的定位地图继续使用原配置';
});
for(const [id,action] of [['nav-goal','goal'],['pose-calibrate','calibrate']]){
  byId(id).addEventListener('click',()=>{
    mapAction=action;
    byId('site-status').textContent=action==='goal'?'请在地图上点击终点':'请在实时地图上点击车辆当前位置';
  });
}
canvas.addEventListener('click',event=>{
  if(!mapAction)return;
  const action=mapAction;
  mapAction='';
  const liveMap=ui.snapshot?.legacy?.map;
  if(ui.mode==='live'&&(!liveMap?.available||selectedMap)){
    notice('请先切换到已在线的实时地图');return;
  }
  const rect=canvas.getBoundingClientRect();
  const [x,y]=projection(rect.width,rect.height,ui.mode==='live'?liveMap:null)
    .unproject([event.clientX-rect.left,event.clientY-rect.top]);
  if(ui.mode==='preview'&&action==='goal'){
    const start=simFrame().pose;
    displayedPlan=[[start.x,start.y],[x,y]];
    byId('site-status').textContent='已标出模拟终点';
    return;
  }
  if(action==='calibrate'){
    const heading=prompt('输入车辆航向角（度，向地图 X 正轴为 0）','0');
    if(heading===null||!heading.trim()||!finite(Number(heading)))return;
    baseAction(action,{x,y,yaw:Number(heading)*Math.PI/180,confirm:true});
  }else baseAction(action,{x,y});
});
byId('nav-loop').addEventListener('click',()=>baseAction('loop'));
byId('nav-cancel').addEventListener('click',()=>baseAction('cancel'));
byId('anchor-toggle').addEventListener('click',event=>{
  const button=event.currentTarget;
  button.setAttribute('aria-pressed',String(button.getAttribute('aria-pressed')!=='true'));
});
sceneButtons();
byId('preview-mode').addEventListener('click',()=>setMode('preview'));
byId('live-mode').addEventListener('click',()=>setMode('live'));
byId('camera-reset').addEventListener('click',()=>{ui.zoom=1;});
canvas.addEventListener('wheel',event=>{event.preventDefault();ui.zoom=clamp(ui.zoom*(event.deltaY<0?1.1:.91),.65,1.8);},{passive:false});
byId('estop').addEventListener('click',estop);
byId('voice-form').addEventListener('submit',event=>{event.preventDefault();const input=byId('voice-text');voice(input.value);input.value='';});
document.querySelectorAll('[data-prompt]').forEach(button=>button.addEventListener('click',()=>{
  if(ui.mode==='preview'&&button.dataset.scenario)selectScenario(button.dataset.scenario);
  voice(button.dataset.prompt);
}));
byId('speech').addEventListener('click',()=>{ui.speech=!ui.speech;byId('speech').setAttribute('aria-pressed',String(ui.speech));});
renderChrome();
sync();
animate(performance.now());
