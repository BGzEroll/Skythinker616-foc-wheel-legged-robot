const $=id=>document.getElementById(id)
const names=['左前关节','左后关节','左轮','右前关节','右后关节','右轮']
let state={devices:[],slots:[],results:[]}, firmware, pending=false, online=false, toastTimer
const selected=new Set()
const appVersion=v=>`v${v>>>10}.${(v>>>5)&31}.${v&31}`
const occupied=u=>u!=='000000000000000000000000'
const available=()=>state.devices.filter(d=>!d.conflict)
const find=u=>state.devices.find(d=>d.uid===u)
const position=u=>state.slots.findIndex(s=>s.uid===u)
const disabled=b=>b?'disabled':''
const title=u=>names[position(u)]||find(u)?.id||u.slice(0,8)
function notice(t){
  $('toast').textContent=t;$('toast').hidden=false
  clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,3500)
}
function html(id,value){
  const e=$(id)
  if(e.dataset.last!==value && !(e.contains(document.activeElement) && document.activeElement.tagName==="SELECT")){
    e.innerHTML=value;e.dataset.last=value
  }
}
const upgradeErrors={
  '-2':'应答偏移不匹配', '-1':'CAN 应答超时',
  1:'帧格式或长度错误', 2:'升级状态不符', 3:'数据偏移错误',
  4:'Flash 擦写失败', 5:'固件格式或 CRC32 校验失败'
}
const hexOffset=n=>'0x'+n.toString(16).toUpperCase().padStart(4,'0')
function upgradeResult(r){
  const detail=[]
  if(r.error){
    detail.push((upgradeErrors[r.error]||'未知错误')+'（'+r.error+'）')
    if(r.offset>=0)detail.push('失败帧偏移 '+hexOffset(r.offset))
    if(r.received>=0)detail.push('已确认 '+r.received+' 字节')
  }
  return `<div><div class="bar"><b>${title(r.uid)}</b><span>${r.phase} · ${r.progress}%</span></div>
    <progress max="100" value="${r.progress}"></progress>
    ${detail.length?`<small class="badge warn">${detail.join(' · ')}</small>`:''}</div>`
}
const phases=['待机','准备启动','起立中','平衡中','回到低位','折腿中','已中止']
let adjusting=false
function renderDrive(blocked){
  const d=state.drive, imu=state.balance
  if(!d)return
  const running=d.phase>=1&&d.phase<=5, upright=d.phase===3||d.phase===4
  const ready=available().length===6 && imu.seq>80
  $('drivePhase').textContent=online?phases[d.phase]:'连接中断'
  $('drivePhase').classList.toggle('warn',!online||d.phase===6)
  $('start').disabled=blocked||!ready
  $('park').disabled=!online||pending||d.phase<1||d.phase>3
  $('estop').hidden=!running
  $('scan').hidden=running
  $('pitch').textContent=imu.id?imu.pitch_deg.toFixed(1)+'°':'—'
  $('roll').textContent=imu.id?imu.roll_deg.toFixed(1)+'°':'—'
  $('runtime').textContent=(d.ticks/500).toFixed(1)+' s'
  $('controlRate').textContent='平衡 500 Hz · 姿态 '+imu.imu_hz+' Hz · 超期 '+d.overruns+' 次'
  $('driveHint').textContent=!online?'状态未更新，请检查连接。':
    running?'停车会先回到低位再折腿。立即停机将直接断驱。':
    !ready?'等待六台电机和姿态传感器就绪。':
    (d.off?'已确认六轴断驱。':'')+'从对角折腿姿态启动，停车后回到原姿态。'
  const locked=!online||pending||d.phase!==3
  const mobile=online && d.phase===3 && d.mobile
  for(const b of document.querySelectorAll('.pad button,#move button,#stick,#hold'))b.disabled=!mobile
  if(!mobile)releaseDirection()
  $('controller').textContent=!mobile?'等待平衡':d.coupled?'六输入 LQI':'双输入 LQI'
  $('distance').textContent=mobile?Math.round(d.distance_mm)+' mm':'—'
  $('velocity').textContent=mobile?Math.round(d.speed_mm_s)+' mm/s':'—'
  $('heading').textContent=mobile?d.yaw_deg.toFixed(1)+'°':'—'
  $('motionRef').textContent=mobile?'目标 '+Math.round(d.position_ref_mm)+' mm · '+d.heading_ref_deg.toFixed(1)+'°':''
  $('height').disabled=locked
  $('level').disabled=!online||pending
  $('level').textContent=d.level?'关闭调平':'开启调平'
  $('correction').textContent=upright?Math.round(100*d.weight)+'% · 摆角 '+d.swing_deg.toFixed(1)+'° · 差动 ±'+Math.abs(d.diff_mm).toFixed(1)+' mm':d.level?'主动调平已开启':'主动调平已关闭'
  for(const b of document.querySelectorAll('[data-mm]'))b.disabled=locked
  if(!adjusting&&!pending)showGoal(upright?d.target:0)
  $('left').textContent=upright?d.left_mm.toFixed(1)+' mm':'—'
  $('right').textContent=upright?d.right_mm.toFixed(1)+' mm':'—'
}
function showGoal(mm){
  $('height').value=mm
  $('goal').textContent=mm+' mm'
}
async function drive(op){
  if(await post('drive/'+op,null,{'X-Robot':'drive'}) && ws.readyState===1)ws.send('?')
}
const stick=$('stick')
let pressed=null, renewal, sending=false
function center(){
  pressed=null
  clearTimeout(renewal)
  stick.style.removeProperty('--x')
  stick.style.removeProperty('--y')
  $('inputSpeed').textContent='0 mm/s · 0 °/s'
}
function releaseDirection(){
  if(!pressed)return
  center()
  if(online && state.drive.mobile)renewDirection()
}
// 只允许一条在途速度指令。响应到达后使用最新杆量，松开时优先发送停住。
async function renewDirection(){
  if(sending)return
  const active=pressed
  let cmd='hold'
  if(active){
    const v=Math.round(active.v*$('linear').value)
    const w=Math.round(active.w*$('angular').value)
    cmd='velocity?v='+v+'&w='+w
    $('inputSpeed').textContent=v+' mm/s · '+w+' °/s'
  }
  sending=true
  const start=performance.now()
  try{
    const response=await fetch('/api/drive/'+cmd,{method:'POST',headers:{'X-Robot':'drive'},signal:AbortSignal.timeout(275)})
    if(!response.ok)throw Error(await response.text())
  }catch(e){center();notice(e.message)}
  finally{sending=false}
  if(active!==pressed)renewDirection()
  else if(pressed)renewal=setTimeout(renewDirection,Math.max(0,55-(performance.now()-start)))
}
for(const b of document.querySelectorAll('[data-dir],#stick')){
  b.onpointerdown=e=>{
    if(pressed||e.button!==0||b.disabled)return
    b.setPointerCapture(e.pointerId)
    const [v,w]=b===stick?[0,0]:b.dataset.dir.split(',').map(Number)
    pressed={id:e.pointerId,v,w,x:e.clientX,y:e.clientY}
    renewDirection()
  }
  b.onlostpointercapture=b.onpointerup=b.onpointercancel=e=>{
    if(pressed && e.pointerId===pressed.id)releaseDirection()
  }
  b.oncontextmenu=e=>e.preventDefault()
}
stick.onpointermove=e=>{
  if(!pressed||pressed.id!==e.pointerId)return
  const axis=d=>Math.min(1,Math.max(-1,d/(stick.clientHeight/2-20)))
  pressed.v=axis(pressed.y-e.clientY)
  pressed.w=axis(pressed.x-e.clientX)
  stick.style.setProperty('--x',-pressed.w*(stick.clientHeight/2-20)+'px')
  stick.style.setProperty('--y',-pressed.v*(stick.clientHeight/2-20)+'px')
}
window.addEventListener('blur',releaseDirection)
document.addEventListener('visibilitychange',releaseDirection)
$('hold').onclick=()=>pressed?releaseDirection():drive('hold')
$('move').onsubmit=e=>{
  e.preventDefault()
  if(!pressed)drive('move?mm='+$('advance').valueAsNumber+'&deg='+$('rotate').valueAsNumber)
}
for(const id of ['start','park','estop'])$(id).onclick=()=>{
  center()
  drive(id)
}
$('level').onclick=()=>drive(state.drive.level?'level_off':'level_on')
function setHeight(mm){
  adjusting=false
  showGoal(mm)
  drive('height?mm='+mm)
}
$('height').oninput=e=>{adjusting=true;showGoal(e.target.value)}
$('height').onchange=e=>setHeight(e.target.value)
$('height').onpointercancel=()=>{adjusting=false}
for(const b of document.querySelectorAll('[data-mm]'))b.onclick=()=>setHeight(b.dataset.mm)
function render(){
  const {devices,slots,results,cycles,us,busy,message}=state
  const blocked=!online||pending||busy
  renderControls(blocked)
  renderDrive(blocked)
  $('link').textContent=online?'已连接':'未连接'
  $('link').classList.toggle('warn',!online)
  $('summary').textContent=`${devices.length} 台在线  ·  ${slots.filter(s=>occupied(s.uid)).length} / 6 已绑定  ·  CAN 1 Mbit/s`
  $('message').textContent=pending?'正在提交':message||''
  for(const id of ['scan','sample','recover','all']) $(id).disabled=blocked
  $('older').disabled=blocked||!firmware
  if(!busy) for(const u of selected) if(!find(u)||find(u).conflict) selected.delete(u)
  $('all').textContent=selected.size&&selected.size===available().length?'取消全选':'全选'
  $('update').disabled=blocked||!firmware||!selected.size
  $('update').textContent=`升级所选设备 (${selected.size})`
  html('devices',devices.map(d=>{
    const k=position(d.uid)
    return `<div class="row">
      <label><input type="checkbox" data-check="${d.uid}" ${selected.has(d.uid)?'checked':''} ${disabled(blocked||d.conflict)}><b>${names[k]||'未绑定'}</b></label>
      <div><code>CAN ${d.id}</code><code class="sub">${d.uid}</code></div>
      <div><span class="badge ${d.app&&!d.conflict?'':'warn'}">${d.conflict?'地址冲突':d.app?'应用 '+appVersion(d.version):'引导模式'}</span><small>引导 v${d.boot}</small></div>
      <div><small>实时槽位</small>${d.slot?'S'+d.slot:'未分配'}</div>
      <div class="actions"><button data-blink="${d.uid}" ${disabled(blocked||!d.app||d.conflict)}>闪灯</button>
      <select aria-label="绑定位置" data-bind="${d.uid}" ${disabled(blocked||!d.app||d.conflict)}>
      <option value="0">${k<0?'绑定位置':'解除绑定'}</option>
      ${slots.map((s,i)=>`<option value="${i+1}" ${i===k?'selected':disabled(occupied(s.uid))}>${names[i]}</option>`).join('')}</select></div>
    </div>`
  }).join('')||'<div class="empty">暂未发现支持新版协议的驱动板</div>')
  html('slots',slots.map((s,i)=>{
    const d=find(s.uid)
    return `<div class="slot"><div class="bar"><b>S${i+1}　${names[i]}</b>
    <span class="sub">${d?'在线':occupied(s.uid)?'离线':'空闲'}</span></div>
    ${occupied(s.uid)?`<code>${s.uid}</code><div class="actions"><button data-bind="${s.uid}" ${disabled(blocked)}>解绑</button>
    <button data-copy="${s.uid}">填入恢复区</button></div>`:'<p class="sub">尚未绑定设备</p>'}</div>`
  }).join(''))
  $('timing').textContent=us?`已提交 ${cycles} 组 · 用时 ${(us/1000).toFixed(2)} ms · 平均 ${(cycles*1e6/us).toFixed(1)} Hz · 错序或迟到 ${state.late} 帧 · 定时超期 ${state.overrun} 次`:'尚未测试'
  const imu=state.balance
  $('attitude').textContent=imu?.id===104?
    `MPU6050 · ${imu.imu_hz} Hz · 俯仰 ${imu.pitch_deg.toFixed(2)}° · 横滚 ${imu.roll_deg.toFixed(2)}° · 车体坐标系`:
    'MPU6050 无有效数据'
  $('quaternion').textContent=imu?.id===104?`四元数 (w, x, y, z)　${imu.q.map(x=>x.toFixed(5)).join('　')}`:''
  $('preview').textContent=cycles?`上次测试 · IMU ${imu.samples} 次 · 84 mm 固定腿 LQR ${imu.evaluations} 次 · ${imu.evaluations?imu.preview_rad_s.toFixed(2)+' rad/s':'无预估值'}（仅计算，未驱动${imu.wheel_dirs?'':'，轮向未标定'}）`:''
  html('feedback',slots.map((s,i)=>`<div class="slot"><b>S${i+1}　${names[i]}</b><p>${s.count} / 1000 次同周期反馈</p>
    <small>${s.count?`${(s.angle*360/4096).toFixed(2)}° · ${(s.speed/100).toFixed(2)} rad/s`:'—'}</small></div>`).join(''))
  html('results',results.map(upgradeResult).join(''))
}
async function post(path,body,headers){
  pending=true;render()
  try{
    const r=await fetch('/api/'+path,{method:'POST',body,headers})
    if(!r.ok)throw Error(await r.text())
    state.busy=1;return true
  }catch(e){notice(e.message)}
  finally{pending=false;render()}
}
document.querySelectorAll('nav button').forEach((b,i)=>b.onclick=()=>{
  releaseDirection()
  document.querySelector('nav .active').classList.remove('active')
  b.classList.add('active')
  $('pageTitle').textContent=b.textContent
  document.querySelectorAll('section').forEach((s,j)=>s.hidden=i!==j)
})
$('host').textContent=location.host
$('scan').onclick=()=>post('scan')
$('sample').onclick=()=>post('sample')
$('recover').onclick=()=>{
  const u=$('uid').value.trim()
  if(/^[0-9a-f]{24}$/i.test(u))post('recover?uid='+u)
  else notice('请填写完整 UID')
}
document.addEventListener('change',e=>{
  const t=e.target,{check,bind}=t.dataset
  if(check){t.checked?selected.add(check):selected.delete(check);render()}
  if(bind){t.blur();post(`bind?uid=${bind}&slot=${t.value}`)}
})
document.addEventListener('click',e=>{
  const t=e.target,{blink,bind,copy}=t.dataset
  if(blink){t.blur();post('blink?uid='+blink)}
  if(bind&&t.tagName==='BUTTON'){t.blur();post('bind?uid='+bind+'&slot=0')}
  if(copy){$('uid').value=copy;$('uid').focus()}
})
$('all').onclick=()=>{
  const all=available()
  if(selected.size===all.length) selected.clear()
  else all.forEach(d=>selected.add(d.uid))
  render()
}
$('older').onclick=()=>{
  selected.clear()
  available().filter(d=>d.version<firmware.version).forEach(d=>selected.add(d.uid))
  render()
}
function crc32(data){
  let c=-1
  for(const b of data){
    c^=b
    for(let j=0;j<8;j++) c=(c>>>1)^((c&1)?0xedb88320:0)
  }
  return ((~c)>>>0).toString(16).padStart(8,'0').toUpperCase()
}
async function choose(f){
  if(!f)return
  firmware=null;render()
  $('filename').textContent=f.name
  $('meta').textContent='请选择有效的 STM32 应用固件'
  if(!/\.bin$/i.test(f.name)||f.size<36||f.size>28664)return
  const data=await f.arrayBuffer(), v=new DataView(data), version=v.getUint32(32,true)
  const stack=v.getUint32(0,true), entry=v.getUint32(4,true)
  if(v.getUint32(28,true)!==0x324c4857||!version||version>65535||
     stack<=0x20000000||stack>0x200027f8||(stack&7)||!(entry&1)||
     entry<0x08000809||entry>=0x08000800+f.size)return
  const crc=crc32(new Uint8Array(data))
  firmware={version,data,crc}
  $('meta').textContent=`应用 ${appVersion(version)} · ${f.size.toLocaleString()} 字节 · CRC32 ${crc}`
  render()
}
$('file').onchange=e=>choose(e.target.files[0])
$('drop').ondragover=e=>{e.preventDefault();$('drop').classList.add('drag')}
$('drop').ondragleave=()=>$('drop').classList.remove('drag')
$('drop').ondrop=e=>{e.preventDefault();$('drop').classList.remove('drag');choose(e.dataTransfer.files[0])}
$('update').onclick=()=>{
  if(confirm(`将以下设备升级至 ${appVersion(firmware.version)}？\n${[...selected].map(title).join('、')}\n请确保电机已停转，并保持供电。`))
    post(`update?uid=${[...selected].join(',')}&crc=${firmware.crc}`,firmware.data)
}
let ws, last=0, polling=false
function update(s){
  const done=state.busy&&!s.busy
  // 扫描应答顺序不固定，绑定和解绑也不应改变设备行的位置。
  s.devices.sort((a,b)=>a.id.localeCompare(b.id)||a.uid.localeCompare(b.uid))
  last=Date.now();state=s;online=true;render()
  if(done && $('settings').classList.contains('active'))loadParams()
}
function connect(){
  ws=new WebSocket('ws://'+location.host+'/ws')
  ws.onmessage=e=>update(JSON.parse(e.data))
  ws.onclose=()=>{releaseDirection();setTimeout(connect,3000)}
}
async function refresh(){
  if(ws.readyState===1)ws.send('?')
  if(!polling&&Date.now()-last>1800){
    polling=true
    try{update(await (await fetch('/api/status',{signal:AbortSignal.timeout(3000)})).json())}
    catch{online=false;render()}
    finally{polling=false}
  }
  setTimeout(refresh,state.busy?180:750)
}

const groups={
  '电机与电角度':{poles:'极对数',direction:'电角方向 · 0 未标定',electrical_zero:'电角零偏 · 65536 / 圈',phase_mohm:'相电阻 · mΩ',phase_uh:'相电感 · μH'},
  '编码器':{pll:'PLL · rad/s',lead_us:'相位提前 · μs',sf:'AS5600 SF',fth:'AS5600 FTH'},
  '轮速 PI':{kp:'Kp',ki:'Ki',delta_milli:'单拍积分增量 · 0.001 计数',integral_limit:'积分上限 · 计数',pwm_limit:'调制上限 · 计数',speed_centi:'指令上限 · 0.01 rad/s'},
  '安装参数':{mechanical_dir:'机械方向 · 0 未标定',mechanical_zero:'机械零点 · 4096 / 圈'}
}
let model, heartbeatTimer
$('position').innerHTML=names.map((name,i)=>`<option value="${i+1}">S${i+1} · ${name}</option>`).join('')
$('position').value='3'
const slot=()=>$('position').value
const uidMatches=()=>model&&model.slot==slot()&&model.uid===state.slots[model.slot-1]?.uid
function renderControls(blocked){
  const ready=uidMatches()&&model.synced
  for(const id of ['read','restore','apply','save'])$(id).disabled=blocked||!ready
  if(ready){
    const dirty=Object.entries(model.active).some(([k,v])=>$('p_'+k)&&$('p_'+k).value!==String(v))
    $('save').disabled=blocked||dirty||JSON.stringify(model.active)===JSON.stringify(model.saved)
    $('apply').disabled=blocked||!dirty
  }
  $('run').disabled=$('import').disabled=blocked
  const t=state.test
  if(!t)return
  $('progress').value=t.rows
  $('testState').textContent=t.slot?`${names[t.slot-1]} · ${['扫频','巡航','分级'][t.profile]} · ${t.rows} / 3500 · ${t.stopped?'驱动已关闭':state.busy?'采集中':'未确认关闭'}`:'暂无实验记录'
  $('csv').hidden=blocked||!t.rows
  $('dma').hidden=blocked||!t.dma
  if(!state.busy)clearInterval(heartbeatTimer)
}
async function loadParams(){
  const id=slot()
  model=null;render()
  try{
    const {slots:[m],limits,lqr}=await (await fetch('/api/params?slot='+id)).json()
    if(id!==slot())return
    const wheel=id%3===0
    $('sync').textContent=!occupied(m.uid)?'位置未绑定，请先在设备页确认实物。':
      m.uid+' · '+(!m.synced?'未同步，请检查固件和连接':!wheel?'已回读 · 关节禁驱动':
      '已回读 · '+(m.lqrMatch?'匹配':'偏离')+' LQR 基线 '+lqr)
    $('fields').innerHTML=Object.entries(groups).filter(([title])=>wheel||title!=='轮速 PI').map(([title,group])=>
      `<fieldset ${disabled(!m.synced)}><legend>${title}</legend><div class="grid">`+
      Object.entries(group).map(([k,label])=>{
        const a=m.active?.[k], b=m.saved[k], [min,max]=limits[k]
        return `<label>${label}<input required type="number" id="p_${k}" min="${min}" max="${max}" value="${a??b}">
        <small class="${m.synced&&a!==b?'changed':''}">运行 ${a??'—'}　已保存 ${b}</small></label>`
      }).join('')+'</div></fieldset>').join('')
    model=m;render()
  }catch(e){notice('参数读取失败')}
}
$('settings').addEventListener('click',loadParams)
$('position').onchange=loadParams
$('editor').oninput=()=>renderControls(!online||pending||state.busy)
$('editor').onsubmit=e=>{
  e.preventDefault()
  const change={}
  for(const [k,v] of Object.entries(model.active)){
    const input=$('p_'+k)
    if(input&&input.valueAsNumber!==v)change[k]=input.valueAsNumber
  }
  post('params/apply?slot='+slot(),JSON.stringify(change))
}
for(const action of ['read','restore','save'])$(action).onclick=()=>post('params/'+action+'?slot='+slot())
$('export').onclick=()=>{
  const a=document.createElement('a')
  a.href='/api/params';a.download='motors.json';a.click()
}
$('import').onclick=()=>$('backup').click()
$('backup').onchange=async e=>{
  const f=e.target.files[0]
  e.target.value=''
  if(f&&confirm('按文件中的 UID 恢复整车已保存参数？'))post('params/import',await f.text())
}
const signal=path=>fetch('/api/'+path,{method:'POST'}).catch(()=>{})
$('stop').onclick=()=>signal('stop')
$('run').onclick=async()=>{
  const id=$('wheel').value
  if(!confirm(`即将转动${names[id-1]}进行${$('mode').selectedOptions[0].text}实验。已悬空且线束已避开轮胎？`))return
  if(await post('experiment?slot='+id+'&mode='+$('mode').value,null,{'X-Bench':'lifted'}))
    heartbeatTimer=setInterval(()=>signal('experiment/heartbeat'),150)
}
connect();refresh()
