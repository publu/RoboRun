'use strict';
const $ = id => document.getElementById(id);
const show = (id,visible) => $(id).hidden = !visible;
const write = (id,value) => $(id).textContent = value;
const query = new URLSearchParams(location.search);
const data = ['jpeg','instruction','tools'];
let base, session, caps, pending, current, lastFrame=0, stamp=0, busy=false, moving=false, modelReady=false, live=false;
let contact=null, frameAge=0, stopping=false, dispatching=false, actionEpoch=0;
const activeRun=r=>r?.state==='executing'||r?.state==='running';
const agentStation=c=>c?.simulated===true||c?.simulated===false&&c.agent_review===true;
const isCodex=()=>$('protocol').value==='codex';
const defaultModelId='gpt-6.3-astra';
let verified='';
$('astraModel').onclick=()=>{
  $('protocol').value='codex';$('name').value=defaultModelId;
  $('settings').oninput();
};
const config=()=>({endpoint:isCodex()?'':$('endpoint').value, model:$('name').value, protocol:$('protocol').value});
$('localModel').onclick=()=>{
  $('endpoint').value='http://127.0.0.1:18080/v1/chat/completions';
  $('name').value='Qwen/Qwen3-VL-2B-Instruct';$('protocol').value='openai';
  $('settings').oninput();
};
function planState(){
  const run=current,plan=run?.plan;
  const armed=plan&&pending===run;
  const left=armed?Math.max(0,Math.ceil(plan.expires_at-Date.now()/1000)):0;
  const ready=!!(live&&caps?.commissioned&&armed&&left&&plan.executable&&
    !run.guard_reasons.length&&!caps.motion_gate.interlocks.length&&!moving&&!busy&&!stopping);
  if(plan)write('deadline',armed?(left?left+' s remaining':'Expired'):'Closed · '+run.state);
  const phase=stopping?'Stopping':dispatching?'Dispatching':moving?'Executing':'';
  if(caps?.simulated)write('badge',phase?'Simulated · '+phase:'Simulated');
  if(caps?.commissioned){
    const prefix=caps.measurement_source==='fixture'?'Offline simulated-owner harness':'Hardware';
    write('badge',prefix+' · Commissioned controls · '+(phase||(ready?'Ready — On-site approval required':'Blocked')));
    write('gateTitle',stopping?'Stopping':dispatching?'Dispatching plan':moving?'Supervised execution':ready?'Check workspace before approval':'Motion blocked');
    $('gate').classList.toggle('ready',ready);
    $('onSite').disabled=!ready;
    if(!ready)$('onSite').checked=false;
  }else $('onSite').disabled=true;
  return ready;
}
$('onSite').onchange=controls;
setInterval(()=>{if(caps?.commissioned)controls()},250);
let attending=false;
setInterval(async()=>{
  if(!live||!caps?.commissioned||!activeRun(current)||document.hidden||attending||stopping)return;
  attending=true;
  try{await post('attend',{task_id:current.task_id},600)}
  catch{if(activeRun(current))write('progress','Checking station task state…')}
  finally{attending=false}
},180);
$('primitive').onchange=()=>{
  const name=$('primitive').value;
  const tool=caps.tools.find(t=>t.name===name);
  $('inputs').replaceChildren(...Object.entries(tool?.parameters||{rollout_id:{}}).map(([key,v])=>{
    const label=document.createElement('label'),input=document.createElement('input');
    label.textContent=key+(v.unit?' · '+v.unit:'');
    input.name=key;input.required=true;
    if(tool)Object.assign(input,{type:'number',min:v.min,max:v.max,step:v.step||'any'});
    else input.pattern='[a-f0-9]{32}';
    label.append(input);return label;
  }));
};
$('manual').onsubmit=handle(async()=>{
  if(busy||moving||stopping||!live||pending)return;
  const tool=$('primitive').value,body={camera:$('camera').value};
  const args=Object.fromEntries([...$('inputs').querySelectorAll('input')].map(i=>[i.name,i.type==='number'?i.valueAsNumber:i.value]));
  if(tool==='rollout')body.rollout_id=args.rollout_id;
  else body.action={tool,arguments:args};
  busy=true;controls();
  const epoch=actionEpoch;
  try{
    const run=await post('preview',body);
    if(epoch!==actionEpoch)return;
    display(run,true);await recent();
  }
  finally{busy=false;controls()}
});
function discover(){
  const entries=discoveryPorts.map(port=>{
    const button=document.createElement('button');
    const address='http://127.0.0.1:'+port;
    const label=({18130:'T701-HT',18120:'MuJoCo arm',18121:'MuJoCo rover'})[port]||'Custom';
    button.textContent=label+' · Checking';
    button.onclick=handle(async()=>{$('url').value=address;await connect()});
    fetch(address+'/v1/capabilities',{cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(2600)})
      .then(r=>r.json()).then(c=>{
        if(!agentStation(c)||!c.profile)throw Error();
        button.textContent=c.profile+' · '+(c.connected?'Online':'Stale')+' · '+port;
        button.classList.toggle('ok',!!c.connected);
      }).catch(()=>button.textContent=label+' · Offline · '+port);
    return button;
  });
  $('stations').replaceChildren(...entries);
}
$('scan').onclick=discover;
let generation=0, sharing=false, frameBusy=false, polling=false;
$('url').value=query.get('station') || localStorage.getItem('station') || 'http://127.0.0.1:18120';
show('history',location.hostname==='app.roborun.app');

async function api(path,body,timeout=5000) {
  const version=generation;
  const headers={};
  if(session) headers['X-RoboRun-Session']=session;
  if(body && (base?.includes('/k/')||new URL(base).port==='8120'||!agentStation(caps)))throw Error('Read-only station.');
  if(body) headers['Content-Type']='application/json';
  const response=await fetch(base+'/v1/'+path,{
    method:body?'POST':'GET',headers,body:JSON.stringify(body),credentials:'omit',
    cache:'no-store',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(timeout)
  });
  const result=await response.json();
  if(version!==generation) throw Error('Station changed.');
  if(!response.ok) throw Error(result.error || 'Request failed.');
  contact=new Date();
  return result;
}
const post=(name,b={},timeout)=>api('agent/'+name,b,timeout);
function notice(error){write('notice',error.message||error)}
function handle(fn){return async event=>{
  event.preventDefault();
  try{notice('');await fn()}catch(error){notice(error)}
}}
function pill(id,state,ok){
  write(id,(id==='robot'?'Robot':'Model')+' · '+state);
  $(id).classList.toggle('ok',ok);
}
function controls(){
  const fresh=performance.now()-lastFrame+frameAge<3000 && lastFrame>0;
  const locked=busy||moving||stopping;
  const waiting=caps?.review_connected&&!caps.ok;
  const ready=planState();
  const failed=caps?.cameras?.some(c=>c.id===$('camera').value&&c.state==='failed');
  $('scene').disabled=!live||!fresh||!sharing||!modelReady||locked||!!failed;
  $('ask').disabled=$('scene').disabled||waiting;
  $('take').disabled=$('correct').querySelector('button').disabled=!live||!fresh||locked||waiting;
  $('manual').querySelector('button').disabled=!live||!fresh||locked||!!pending;
  $('reject').disabled=!live||locked||!pending;
  $('approve').disabled=!live||!fresh||waiting||locked||!pending||(caps?.commissioned&&(!ready||!$('onSite').checked));
  $('camera').disabled=locked;
  for(const input of $('settings').elements)input.disabled=locked;
  $('astraModel').disabled=$('localModel').disabled=locked;
  $('endpoint').disabled=isCodex()||locked;
  $('endpoint').required=!isCodex();
  show('urlField',!isCodex());show('httpNote',!isCodex());show('codexNote',isCodex());
  $('consent').disabled=locked||!modelReady;
  const age=lastFrame?((performance.now()-lastFrame+frameAge)/1000).toFixed(1)+' s':'unavailable';
  const state=live?(fresh?'● Live':'Stale'):($('monitor').hidden?'Offline':'Read-only');
  write('fresh',contact?state+' · Frame age '+age+' · Last contact '+contact.toLocaleString():'');
  if(live&&!fresh)show('image',false);
}
function clear(){
  sharing=false;pending=null;
  $('consent').checked=false;
  show('decision',false);
  controls();
}
function shareText(){
  write('verifiedModel',verified?'Verified model · '+verified:'');
  if(!verified){
    write('sharing','Configure a model first to preview what will be shared.');
    return;
  }
  const source=caps.measurement_source==='fixture'?'Offline simulated owner':caps.simulated?'Simulation':'Physical';
  const destination=isCodex()?'OpenAI via signed-in Codex app-server':$('endpoint').value;
  write('sharing',source+' · Share one fresh JPEG from '+$('camera').value+', your instruction and tool definitions with '+verified+' ('+destination+') per request this session. Includes camera ID, provenance and response format.');
}
function setup(sim){
  show('setup',sim);show('custom',!sim);
  $('url').value=sim?'http://127.0.0.1:'+($('world').value==='arm'?18120:18121):localStorage.getItem('customStation')||'';
  write('kind',$('world').value);
}
$('sim').onclick=$('world').onchange=()=>setup(true);
$('own').onclick=()=>setup(false);
$('robot').onclick=()=>{show('connect',$('connect').hidden||!live);if(!$('connect').hidden)discover();$('url').focus()};
$('model').onclick=()=>{
  if(!live){show('connect',true);return}
  $('config').open=true;$(isCodex()?'name':'endpoint').focus();
};
async function check(){
  const epoch=actionEpoch, station=generation;
  busy=true;modelReady=false;verified='';controls();pill('model','Checking');
  try{
    const m=await post('model/check',{},isCodex()?40000:8000);
    if(epoch!==actionEpoch||station!==generation)return;
    modelReady=m.status==='ready'&&(!isCodex()||
      (m.protocol==='codex'&&m.selected_model===$('name').value&&m.transport==='stdio'));
    if(modelReady)verified=m.selected_model||m.model;
    else notice(m.diagnostic||(isCodex()?'Check Codex sign-in and model access.':'Check the model ID and inference URL.'));
    $('config').open=!modelReady;
  }finally{
    busy=false;
    if(station===generation){
      pill('model',modelReady?'Ready · '+verified:'Unavailable',modelReady);
      shareText();controls();
    }
  }
}
$('settings').onsubmit=handle(async()=>{
  clear();modelReady=false;
  await post('model',config());
  await check();
});
$('settings').oninput=()=>{
  if(sharing||pending)post('consent',{cameras:[],data}).catch(()=>notice('Reconnect to confirm consent was cleared.'));
  clear();verified='';modelReady=false;shareText();pill('model','Unsaved');controls();
};
$('consent').onchange=handle(async()=>{
  const epoch=actionEpoch;
  const cameras=$('consent').checked?[$('camera').value]:[];
  clear();$('consent').checked=!!cameras.length;busy=true;controls();
  try{
    const c=await post('consent',{cameras,data,model:config(),simulated:caps.simulated});
    sharing=$('consent').checked=epoch===actionEpoch&&c.cameras.includes($('camera').value);
  }finally{busy=false;$('consent').checked=sharing;controls()}
});
$('camera').onchange=handle(async()=>{
  clear();show('correct',false);write('capture','');lastFrame=stamp=0;shareText();show('image',false);
  await post('consent',{cameras:[],data});
});
async function frame(){
  if(frameBusy||!live)return;
  frameBusy=true;
  const cam=$('camera').value, version=generation, started=performance.now();
  try{
    const response=await fetch(base+'/v1/cameras/'+encodeURIComponent(cam)+'.jpg',{
      cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(2500)
    });
    const header=k=>response.headers.get('X-RoboRun-'+k);
    const captured=Number(header('Capture-Monotonic-Ns'));
    if(!response.ok||header('Frame-Redacted')!=='true'||header('Simulated')!==String(caps.simulated)||!(captured>stamp))return;
    const bytes=await response.arrayBuffer();
    const digest=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),b=>b.toString(16).padStart(2,'0')).join('');
    if(digest!==header('Frame-SHA256'))return;
    const img=new Image();
    img.src=URL.createObjectURL(new Blob([bytes],{type:'image/jpeg'}));
    await img.decode();
    if(version!==generation||cam!==$('camera').value){URL.revokeObjectURL(img.src);return}
    URL.revokeObjectURL($('image').src);
    $('image').src=img.src;show('image',true);
    stamp=captured;lastFrame=performance.now();contact=new Date();
    frameAge=Number(header('Frame-Age-Ms')||0)+lastFrame-started;
    const card=caps.cameras.find(c=>c.id===cam);
    write('capture',img.naturalWidth+' × '+img.naturalHeight+' · '+(caps.simulated?'Rendered':(card.pose_verified?'Pose available':'Pose unverified')+' · Calibration '+(typeof card.calibration==='string'?card.calibration:'metadata available'))+' · '+captured+' ns · SHA-256 '+digest);
    controls();
  }catch{ /* freshness timer disables actions */ }
  finally{frameBusy=false;controls()}
}
function feedback(s){
  caps.revision=s.revision; caps.ok=s.ok; moving=s.moving;
  const waiting=s.review_connected&&!s.ok;
  pill('robot',waiting?'Connected · Waiting for workspace feedback':'Connected',!waiting);
  caps.cameras=s.cameras;
  show('cameraHealth',!!s.review_connected);
  if(s.review_connected){
    const summaries=s.cameras.map(c=>{
      const age=Number.isFinite(c.age_s)?' · '+c.age_s.toFixed(2)+' s':'';
      const fps=c.state==='streaming'&&Number.isFinite(c.fps)?' · '+c.fps.toFixed(1)+' fps':'';
      return c.id+' · '+c.state+age+fps;
    });
    write('cameraHealth',summaries.join('  /  '));
  }
  const gate=s.motion_gate;
  show('transport',!!gate?.transport);
  if(gate?.transport){
    $('motorRows').replaceChildren(...Object.entries(gate.transport).map(([side,m])=>{
      const row=document.createElement('span');
      row.textContent=side+' · CAN '+m.can+' · '+m.fresh+'/'+m.total+' fresh · '+m.fault_zero+'/'+m.total+' fault-zero'+(m.total===m.expected?'':' · expected '+m.expected);
      return row;
    }));
  }
  caps.motion_gate=gate;
  show('gate',!!gate);
  if(gate){
    if(caps.commissioned)write('stationState','Station motion_enabled = '+gate.motion_enabled+' · tactile '+gate.tactile+' · table calibrated '+gate.calibrated+' · stop epoch '+s.stop_epoch+'\nKeep this tab visible. STOP requests station braking.');
    const readings=Object.entries(gate.joint_diagnostics).filter(([,r])=>r.geometry);
    const labels=readings.map(([side,r])=>side+': '+r.geometry.detail);
    write('reasons',gate.interlocks.filter(text=>!labels.includes(text)).join(' · ')||(moving?'Supervise the active task.':pending?'Review the exact plan below.':'Request a fresh station preview.'));
    $('geometry').replaceChildren(...readings.map(([,r],i)=>{
      const item=document.createElement('div');
      item.textContent=labels[i];
      item.classList.toggle('warn',r.geometry.state!=='measured');
      return item;
    }));
    write('diagnosis',Object.entries(gate.joint_diagnostics).map(([side,r])=>side+' · '+(r.geometry?r.geometry.detail+' · ':'')+r.detail+'\n'+r.checks.map(j=>'J'+j.joint+' '+j.encoder_rad.toFixed(5)+' rad '+(j.command_ok?'✓':'outside command bounds')).join('   ')).join('\n'));
    $('recovery').replaceChildren(...gate.recovery.map(text=>{const li=document.createElement('li');li.textContent=text;return li}));
  }
  write('motion',moving?'Executing':s.stop?.confirmed?'Stopped':caps.commissioned?'On site':gate?'Review only':'Idle');
  write('sensors',telemetry(s.telemetry||{}));controls();
}
function telemetry(t){
  const lines=[];
  if(caps.sensors.includes('tactile')&&t.force_n)
    lines.push(...Object.entries(t.force_n).map(([k,v])=>k+' '+v.toFixed(2)+' N'));
  if(caps.sensors.includes('odometry')&&t.base)
    lines.push('Odometry '+Object.entries(t.base).map(([k,v])=>k+' '+v.toFixed(3)+(k==='yaw'?' rad':' m')).join('  '));
  if(caps.sensors.includes('joint_tracking')&&t.tracking_error)
    lines.push('Joint error '+t.tracking_error.map(v=>v.toFixed(3)).join(' / '));
  return lines.join('  ·  ');
}
function release(){
  if(session)fetch(base+'/v1/agent/disconnect',{method:'POST',headers:{'Content-Type':'application/json','X-RoboRun-Session':session},body:'{}',keepalive:true,credentials:'omit',redirect:'error',targetAddressSpace:'loopback'}).catch(()=>{});
  session=null;
}
window.addEventListener('pagehide',release);
window.addEventListener('pageshow',event=>{if(event.persisted)location.reload()});
function hardwareStatus(status){
  if(status.simulated!==false||!status.arms)throw Error('Hardware status unavailable.');
  write('hardwareProfile',status.profile);
  $('arms').replaceChildren(...Object.entries(status.arms).map(([side,arm])=>{
    const row=document.createElement('p');
    const motors=(arm.motors||[]).map(m=>'M'+m.id+' '+(m.fresh?'fresh':'stale')+' fault '+(m.fault??'?'));
    const issue=[arm.error,arm.fault,status.manipulator?.[side]?.last_error].filter(Boolean).join(' · ');
    const readiness=document.createElement('strong');
    readiness.textContent=issue||!arm.ok?'Attention: '+side+': '+(issue.replace(new RegExp('^'+side+':\\s*'),'')||'Check arm'):side+' · Readiness unverified';
    const transport=[arm.can?.state&&'CAN '+arm.can.state,...motors].filter(Boolean);
    row.append(readiness,document.createElement('br'),'Transport · '+transport.join(' · '));
    return row;
  }));
}
function preferredReviewCamera(cameras){
  const streams=cameras.filter(c=>c.state==='streaming');
  return (streams.find(c=>c.id==='top')||streams[0])?.id;
}
function connectionMessage(base,reached){
  const address=new URL(base).origin;
  return reached?'Reached '+address+'. Waiting for fresh robot feedback. Choose Retry when the station is ready.':
    'Lost contact with '+address+'. Check the station address and connection, then choose Retry.';
}
function disconnect(reached=false){
  if(caps?.commissioned&&live){
    clear();pill('robot','Connection lost');write('motion','Unknown');
    notice('Station unreachable. STOP unconfirmed. Use the physical emergency stop.');
    return;
  }
  show('monitor',false);$('stop').disabled=true;
  release();
  generation++;actionEpoch++;live=false;modelReady=false;session=null;clear();show('connect',true);show('work',false);
  pill('robot','Offline');pill('model','Unchecked');
  $('station').querySelector('button').textContent='Retry';
  notice(connectionMessage(base,reached));
}
async function connect(){
  if((moving||busy||stopping)&&live)throw Error("Stop motion before switching stations.");
  const address=stationOrigin($('url').value);
  if(live&&address!==base&&query.has('station'))history.replaceState(null,'',location.pathname);
  release();generation++;actionEpoch++;live=false;modelReady=false;session=null;current=null;lastFrame=stamp=0;clear();
  contact=null;controls();
  show('network',location.origin==='https://app.roborun.app');
  base=address;
  if(address==='http://127.0.0.1:8120' && location.hostname==='app.roborun.app'){
    const link=JSON.parse(sessionStorage.getItem('roborun.local')||'null');
    if(!/^[\w-]{20,}$/.test(link?.key||'')){
      location.assign('/connect?next='+encodeURIComponent('/?station='+address));
      return;
    }
    base='http://127.0.0.1:8135/k/'+link.key;
  }
  $('stop').disabled=true;show('monitor',false);
  write('capture','');write('answer','');show('result',false);show('image',false);show('work',false);
  pill('robot','Connecting');pill('model','Unchecked');
  $('station').querySelector('button').textContent='Connect';
  try{
    caps=await api('capabilities');
    if(new URL(address).port==='8120'||!agentStation(caps)){
      const [status,list]=await Promise.all([api('status'),api('cameras')]);
      hardwareStatus(status);
      write('cameraList','Cameras · '+list.cameras.map(c=>[c.id,c.label].filter(Boolean).join(' — ')).join(', '));
      pill('robot','Read-only',true);pill('model','Unavailable');
      show('connect',false);show('monitor',true);
      return;
    }
    if(!caps.connected){
      disconnect(true);
      return;
    }
    if(typeof caps.simulated!=='boolean'||!caps.cameras.length)throw Error();
    session=(await post('session')).session;
    localStorage.setItem('station',base);
    if(!discoveryPorts.includes(Number(new URL(base).port)))localStorage.setItem('customStation',base);
    $('camera').replaceChildren(...caps.cameras.map(c=>new Option(c.label===c.id?c.id:c.label+' · '+c.id,c.id)));
    if(caps.review_connected){
      const preferred=preferredReviewCamera(caps.cameras);
      if(preferred)$('camera').value=preferred;
    }
    $('tools').replaceChildren(...caps.tools.map(t=>{
      const p=document.createElement('p');
      p.textContent=t.name+' · '+t.description+' '+Object.entries(t.parameters).map(([k,v])=>parameterName(k,v.unit,t.name)+' '+(v.min!=null?v.min+'…'+v.max:v.type)+' '+(v.unit||'')).join(', ');
      return p;
    }));
    write('profile',caps.profile);write('badge',caps.simulated?'Simulated':'Hardware · Review only');
    show('operator',!!caps.commissioned);show('binding',false);
    write('gateTitle','Motion blocked');$('gate').classList.remove('ready');
    if(caps.commissioned){
      $('primitive').replaceChildren(...caps.tools.map(t=>new Option(t.name,t.name)),new Option('Reviewed rollout','rollout'));
      $('primitive').onchange();
    }
    pill('robot','Connected',true);show('connect',false);show('work',true);
    $('stop').disabled=false;live=true;feedback(caps);frame();
  }catch{
    disconnect();
    if(address==='http://127.0.0.1:8120')notice('Browser access blocked or station offline. Run roborun dashboard --t701-read-only and connect to http://127.0.0.1:18130.');
    return;
  }
  await recent();
  const last=localStorage.getItem('run:'+base+':'+caps.profile);
  if(last&&/^[a-f0-9]{32}$/.test(last)){
    try{display(await api('runs/'+last))}catch{notice('Saved run unavailable on this station.')}
  }
  const m=await api('agent/model');
  $('endpoint').value=m.endpoint||'';$('name').value=m.model||defaultModelId;$('protocol').value=m.protocol||'codex';
  verified='';controls();
  shareText();$('config').open=true;
  if(m.model)await check();
  else pill('model','Offline');
}
$('station').onsubmit=handle(connect);
function parameterName(key,unit,tool){
  const suffix=unit&&'_'+unit.toLowerCase();
  const lower=key.toLowerCase();
  if(unit&&lower===unit.toLowerCase())key=tool;
  const name=suffix&&lower.endsWith(suffix)?key.slice(0,-suffix.length):key;
  return name.replaceAll('_',' ').replace(/^./,letter=>letter.toUpperCase());
}
function action(r){
  if(!r.proposal)return '';
  const p=r.proposal,params=r.tools.find(t=>t.name===p.tool).parameters;
  return p.tool+'('+Object.entries(p.arguments).map(([k,v])=>parameterName(k,params[k].unit,p.tool)+' = '+v+(params[k].unit?' '+params[k].unit:'')).join(', ')+')';
}
function display(r,propose=false){
  current=r;
  localStorage.setItem('run:'+base+':'+caps.profile,r.id);
  review(r);
  write('approve',r.parent_id?'Approve Correction':'Approve');
  const describe=r.mode==='describe';
  pending=!describe&&propose&&r.state==='proposed'?r:null;
  $('onSite').checked=false;
  show('confirmSite',!!r.plan);show('binding',!!r.plan);
  if(r.plan){
    const p=r.plan;
    write('plan',['Plan '+p.id,'Executable '+p.executable+' · epoch '+p.stop_epoch+' · instance '+p.instance,
      'Expires '+new Date(p.expires_at*1000).toLocaleString(),p.trajectory_digest?'Trajectory '+p.trajectory_digest:'',
      p.expected_terminal_pose?'Endpoint '+JSON.stringify(p.expected_terminal_pose):'',...r.guard_reasons].filter(Boolean).join('\n'));
  }
  const lines=[];
  if(typeof r.answer==='string'){
    const placeholder=/^(?:explanation[\s.,!]*)*$/i.test(r.answer.trim());
    lines.push(placeholder?'Unverified model text · No substantive explanation provided.':'Unverified model text · '+r.answer);
  }
  if(r.validation_error)lines.unshift('Proposal invalid · '+r.validation_error);
  if(!describe)lines.push(action(r),r.predicted_effect?'Model prediction · '+r.predicted_effect:'');
  if(describe)lines.push(r.proposal_suppressed||r.proposal?'Read-only scene check · Unsolicited action ignored.':'Read-only scene check · No action available.');
  else if(r.state==='answered'&&!r.proposal)lines.push('No action proposed.');
  if(!describe&&caps.preview_supported&&r.preview?.points)lines.push('Preview · '+r.preview.points.map(p=>p.join(', ')).join(' → ')+' '+(r.preview.unit||''));
  if(!describe&&r.preview?.summary)lines.push(r.preview.summary);
  if(r.state==='blocked')lines.push(r.feedback,...(r.motion_gate?.recovery||[]));
  $('answer').title=!describe&&r.proposal?'Schema fields · '+Object.keys(r.proposal.arguments).join(', '):'';
  write('answer',lines.filter(Boolean).join('\n\n'));
  show('decision',!!pending);show('result',true);
  write('requested',r.parent_id?'Human correction · '+action(r):r.instruction+(!describe&&r.proposal?' · '+action(r):''));
  write('measured',[r.parent_id?'Correction':null,r.state,r.state==='aborted'?'No motion requested from this review':r.outcome,r.feedback,r.state==='failed'?'Check the station and retry.':null].filter(Boolean).join(' · '));
  controls();
}
async function recent(){
  const epoch=actionEpoch;
  const {runs}=await api('runs');
  if(epoch!==actionEpoch)return;
  $('runs').replaceChildren(...runs.map(r=>{
    const button=document.createElement('button');
    button.textContent=(r.parent_id?'Correction · '+r.proposal.tool:r.instruction)+' · '+r.state+' · '+r.outcome;
    button.onclick=handle(async()=>{
      if(moving||busy||stopping)return;
      const version=actionEpoch,run=await api('runs/'+r.id);
      if(version!==actionEpoch||moving||busy||stopping)return;
      display(run);$('result').focus();
    });
    return button;
  }));
  if(!runs.length)write('runs','No runs yet. Ask about the scene to start.');
}
async function ask(instruction,mode='task'){
  const epoch=actionEpoch;
  if(mode==='task'&&caps?.review_connected&&!caps.ok)throw Error('Waiting for workspace feedback.');
  if(!instruction.trim())throw Error('Enter an instruction.');
  busy=true;pending=null;show('decision',false);controls();write('answer','Waiting for the model…');
  try{
    const result=await post('ask',{instruction,mode,camera:$('camera').value},130000);
    if(epoch!==actionEpoch)return;
    display({...result,mode},mode==='task');
    await recent();
  }catch(error){
    if(epoch!==actionEpoch)return;
    write('answer','No current proposal. Check the model and try again.');
    const m=await api('agent/model');
    if(epoch!==actionEpoch)return;
    if(m.status==='unavailable'){
      clear();modelReady=false;verified='';shareText();pill('model','Unavailable');$('config').open=true;
      if(m.diagnostic)throw Error(m.diagnostic);
    }
    throw error;
  }finally{busy=false;$('consent').checked=sharing;controls()}
}
$('task').onsubmit=handle(()=>ask($('instruction').value));
$('scene').onclick=handle(()=>ask($('instruction').value.trim()||'What do you see in the current scene? Describe only. Do not propose motion.','describe'));
for(const op of ['approve','reject'])$(op).onclick=handle(async()=>{
  if(!pending||moving||busy||stopping)return;
  const {proposal_id,revision,plan}=pending;
  const decision={proposal_id,revision};
  if(plan){
    decision.plan_id=plan.id;
    if(op==='approve'){
      if(!planState()||!$('onSite').checked)return;
      decision.on_site=true;
      if(plan.trajectory_digest)decision.trajectory_digest=plan.trajectory_digest;
    }
  }
  // Invalidate every read started before the decision, including its error path.
  const epoch=++actionEpoch;
  pending=null;show('decision',false);busy=true;
  dispatching=op==='approve'&&(caps.simulated||!!caps.commissioned);
  if(dispatching){
    moving=true;
    write('motion','Dispatching');
    write('measured','Dispatching · awaiting station response');
    if(caps.commissioned){
      write('stationState','Awaiting station feedback. Keep this tab visible.');
      write('reasons','Supervise the task. STOP requests station braking.');
    }
  }
  controls();
  try{
    const r=await post(op,decision);
    if(epoch!==actionEpoch)return;
    dispatching=false;
    moving=activeRun(r)||r.moving===true;
    write('motion',moving?'Executing':r.stop?.confirmed?'Stopped':r.state==='failed'?'Failed':
      r.state==='blocked'?'Blocked':caps.commissioned?'On site':caps.simulated?'Idle':'Review only');
    if(r.state==='failed'||r.state==='blocked')notice(r.feedback||r.stop?.message||r.state);
    display(r);
  }catch(error){
    if(epoch!==actionEpoch)return;
    if(dispatching){
      write('motion','Confirming status');
      write('measured',error.message);
      try{
        const s=await api('status');
        if(epoch!==actionEpoch)return;
        dispatching=false;
        feedback(s);
      }catch{
        if(epoch!==actionEpoch)return;
        write('motion','Unknown');
        notice(error.message+' · Motion unconfirmed. Use STOP and check the station.');
        return;
      }
    }
    notice(error);return;
  }finally{dispatching=false;busy=false;controls()}
  try{await recent()}catch{if(epoch===actionEpoch)write('progress','Run history unavailable.')}
});
$('stop').onclick=handle(async()=>{
  if(stopping)return;
  stopping=true;dispatching=false;const epoch=++actionEpoch;
  clear();write('motion','Stopping');
  let result;
  try{
    result=await api('stop',{});
    if(!result.local_aborted&&!result.confirmed)throw Error();
    moving=false;
    write('motion',result.local_aborted?'Review only':'Stopped');
    notice(result.message||'Stop confirmed. Renew sharing before asking again.');
    if(result.local_aborted||busy)write('answer',result.message||'Request stopped.');
  }catch{
    write('motion','Stop unconfirmed');
    notice('STOP UNCONFIRMED. Use the physical emergency stop immediately.');
    return;
  }finally{stopping=false;controls()}
  try{
    const run=current;
    if(run?.state==='proposed'||activeRun(run)){
      const result=await api('runs/'+run.id);
      if(epoch!==actionEpoch||run!==current)return;
      display(result);
    }
    await recent();
  }catch{write('progress','Run history unavailable. Reconnect to refresh.')}
});
async function poll(){
  controls();
  if(stopping||dispatching||polling||(!live&&$('monitor').hidden))return;
  const version=generation;
  const epoch=actionEpoch;
  polling=true;
  try{
    const previous=pending;
    const s=await api('status',undefined,3000);
    if(epoch!==actionEpoch)return;
    if(!live){hardwareStatus(s);return}
    if(!s.connected||s.instance!==caps.instance){disconnect(true);return}
    feedback(s);
    if(previous===pending&&pending&&(s.revision!==pending.revision||s.pending_proposal_id!==pending.proposal_id)){
      if(s.review_connected){
        pending=null;show('decision',false);controls();
        notice('Review expired. Wait for fresh workspace feedback and request a new preview.');
        return;
      }
      clear();
      if(current?.plan){
        const expired=await api('runs/'+current.id);
        if(epoch!==actionEpoch||expired.id!==current?.id)return;
        display(expired);
      }
      notice('Proposal expired or the pose changed. Renew sharing and ask again.');
    }
    if(activeRun(current)){
      const r=await api('runs/'+current.id);
      if(epoch!==actionEpoch||r.id!==current?.id)return;
      if(!activeRun(r)){if(r.stop){clear();notice(r.stop.message)}display(r);await recent()}else if(r.plan)write('measured','Executing · '+(r.phase||'')+' · '+r.task_id+' · '+r.samples.length+' measurements');
    }
  }catch{if(version===generation&&epoch===actionEpoch)disconnect()}finally{polling=false}
}
setInterval(frame,500);setInterval(poll,850);
if($('url').value==='http://127.0.0.1:18121'){
  $('world').value='rover';write('kind','rover');
}

function review(run){
  write('scope',run.measurement_source==='fixture'?'Offline simulated-owner harness':run.simulated?'Simulation only · excluded from physical accuracy':'Hardware');
  show('review',!!run.frames?.before);
  for(const id of ['correct','player','learning'])show(id,false);
  write('progress','');
  if(!run.frames?.before)return;
  const single=run.state==='aborted'&&Object.keys(run.frames).length===1;
  write('tracking',single?'Review aborted before approval. Only the pre-decision frame was captured, so no replay timeline is available.':run.measured?telemetry(run.measured):run.simulated?'Pre-motion record':'Review captures only · No physical motion');
  if(run.plan)write('tracking',run.delta?Object.entries(run.delta).map(([side,d])=>side+' · Δ tool (m) '+d.tool_pos_m.join(', ')+' · Δ joints (rad) '+d.joints_rad.join(', ')+' · Δ gripper (rad) '+d.gripper_rad).join('\n'):run.feedback||'Station plan · '+run.state);
  $('frames').replaceChildren(...Object.entries(run.frames).map(([name,f])=>{
    const figure=document.createElement('figure'),img=new Image(),caption=document.createElement('figcaption');
    img.crossOrigin='anonymous';img.alt=run.camera+' '+name+' motion';img.src=base+f.url;
    caption.textContent=name+' · '+run.camera+' · '+f.sha256.slice(0,10);caption.title=f.sha256+' · '+f.stamp+' ns';figure.append(img,caption);return figure;
  }));
  show('replay',!!run.frames.during||!run.simulated&&!!run.frames.after);
  show('take',!!run.proposal&&(run.state==='done'||!run.simulated&&['blocked','rejected','aborted','stopped'].includes(run.state))&&caps.tools.length>0&&caps.tools.some(t=>t.name===run.proposal.tool));
  if(run.parent_id){
    show('learning',true);
    write('pair','Original request · '+run.instruction+'\nProposed · '+action({...run,proposal:run.original})+' → Corrected · '+action(run));
    reports(run.artifacts||{},run.simulated&&run.state==='done');
  }
}
function reports(a,done){
  const lines=[];
  show('export',done&&!a.export);show('train',!!a.export&&!a.train);show('eval',!!a.train&&!a.eval);
  if(a.export)lines.push('LeRobot v2.1 · '+a.export.frames+' frames · '+a.export.dataset);
  if(a.train)lines.push(a.train.recipe+' · '+a.train.frames+' training frames · MSE '+a.train.mse+'\nWeights SHA-256 · '+a.train.digest);
  if(a.eval)lines.push('Held out · '+a.eval.frames+' frames · '+a.eval.parent+' MSE '+a.eval.baseline_mse+' · Candidate MSE '+a.eval.mse+'\n'+(a.eval.mse>a.eval.baseline_mse?'Baseline has lower error.':a.eval.mse===a.eval.baseline_mse?'Equal error.':'Candidate has lower error.')+' Offline comparison only. No policy activated.');
  write('report',lines.join('\n'));
}
function operation(op,fn){
  $(op).onclick=handle(async()=>{
    const run=current;
    $(op).disabled=true;write('progress','Working…');
    try{
      const result=await api('runs/'+run.id+'/'+op,{},60000);
      if(current!==run)return;
      fn(result,run);write('progress','');
    }catch(error){
      if(current===run)write('progress','Could not finish. Check station storage and dataset dependencies, then retry.');
      throw error;
    }finally{$(op).disabled=false}
  });
}
for(const op of ['export','train','eval'])operation(op,(result,run)=>{
  run.artifacts??={};run.artifacts[op]=result;reports(run.artifacts,true);
});
operation('replay',({rows})=>{
  const slider=$('timeline');
  slider.max=rows.length-1;slider.value=0;
  slider.oninput=()=>{
    const row=rows[slider.value];
    $('recorded').src='data:image/jpeg;base64,'+row.front_jpeg;
    write('metrics','Frame '+(1+Number(slider.value))+' / '+rows.length+' · '+(row.label?row.label+' review · '+row.capture_monotonic_ns+' ns':(row.sim_time_s-rows[0].sim_time_s).toFixed(2)+' s · '+telemetry(row)));
  };
  show('player',true);slider.oninput();slider.focus();
});
$('take').onclick=()=>{
  $('correct').dataset.revision=caps.revision;
  const liveCamera=$('camera').value;
  write('correctionSource','Review correction will capture a new '+current.camera+' frame, matching the saved run. '+(liveCamera!==current.camera?'The live view is '+liveCamera+'. Switch to '+current.camera+' to inspect that view first.':'The live view matches.'));
  $('tool').replaceChildren(...caps.tools.map(t=>new Option(t.label+' · '+t.name,t.name)));
  $('tool').value=current.proposal.tool;
  if(!$('tool').value)$('tool').selectedIndex=0;
  show('correct',true);$('tool').onchange();$('tool').focus();
};
$('tool').onchange=()=>{
  const tool=caps.tools.find(t=>t.name===$('tool').value);
  $('args').replaceChildren(...Object.entries(tool.parameters).map(([key,p])=>{
    const label=document.createElement('label'),field=document.createElement('input');
    label.textContent=parameterName(key,p.unit,tool.name)+(p.min!=null?' · '+p.min+' to '+p.max:'')+(p.unit?' '+p.unit:'');
    field.title='Schema field · '+key;
    field.dataset.key=key;
    field.type=p.type==='boolean'?'checkbox':p.type==='string'?'text':'number';
    const value=tool.name===current.proposal.tool?current.proposal.arguments[key]:p.default;
    if(field.type==='checkbox')field.checked=value;
    else{
      field.required=true;
      if(field.type==='number')Object.assign(field,{min:p.min,max:p.max,step:p.step||'any'});
      field.value=value??'';
    }
    label.append(field);return label;
  }));
};
$('correct').onsubmit=handle(async()=>{
  if(busy||moving||stopping)return;
  const epoch=actionEpoch;
  const args=Object.fromEntries([...$('args').querySelectorAll('input')].map(i=>[i.dataset.key,i.type==='checkbox'?i.checked:i.type==='number'?i.valueAsNumber:i.value]));
  const run=await api('runs/'+current.id+'/correction',{revision:$('correct').dataset.revision,action:{tool:$('tool').value,arguments:args}});
  if(epoch!==actionEpoch)return;
  display(run,true);$('approve').focus();
});
if(query.has('station')||localStorage.getItem('station'))connect().catch(notice);
else discover();
