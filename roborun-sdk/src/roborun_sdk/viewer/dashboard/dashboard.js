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
let verified='', mode='task', modelChoice='codex', statusEpoch=0;
let stopSnapshot=null;
let readinessGaps=0,critical=false,stopShown=false,stopFailure='',poseTime=0,planDuration=1,savedModel='';
const trail=[];
const shortId=s=>String(s).slice(0,8);
const profileName=s=>({t701_ht:'T701-HT','t701-ht':'T701-HT',mujoco_arm:'MuJoCo arm',mujoco_rover:'MuJoCo rover'})[s?.toLowerCase()]||s;
const compact=matchMedia('(max-width:700px), (max-height:799px)');
function poseVisible(visible){
  show('pose',visible);show('poseOpen',!visible);
  $('stage').style.setProperty('--pose-h',$('pose').offsetHeight+'px');
}
compact.onchange=()=>poseVisible(!compact.matches);
compact.onchange();
new ResizeObserver(()=>$('stage').style.setProperty('--pose-h',$('pose').offsetHeight+'px')).observe($('pose'));
function anchor(){
  const box=$('model').getBoundingClientRect(),panel=$('config');
  panel.style.right=innerWidth-box.right+'px';
  panel.style.width=Math.min(355,box.right-8)+'px';
  panel.style.bottom=innerHeight-box.top+12+'px';
  panel.style.maxHeight=Math.max(100,box.top-96)+'px';
}
window.addEventListener('resize',anchor);
new ResizeObserver(anchor).observe($('model'));
new ResizeObserver(([entry])=>$('stage').style.setProperty('--status-h',entry.target.offsetHeight+'px')).observe(document.querySelector('.status-stack'));
function resizeInput(){
  const field=$('instruction');
  field.style.height='auto';
  field.style.height=Math.min(82,field.scrollHeight)+'px';
  document.body.style.setProperty('--grow',Math.max(0,field.offsetHeight-34)+'px');
  anchor();
}
$('instruction').oninput=resizeInput;
$('caption').onclick=()=>{sharingPrompt=true;controls();$('consent').focus()};
$('composerStop').onclick=()=>$('stop').click();
let sharingPrompt=false, warning='', dismissed='', errorText='', lost=false;
const node=(tag,text='',className='')=>{
  const el=document.createElement(tag);
  el.className=className;el.textContent=text;
  return el;
};
const titleCase=s=>s.replaceAll('_',' ').replace(/^./,c=>c.toUpperCase());
const setDot=(id,tone)=>$(id).className='dot '+tone;
const modeLabel=()=>caps?.simulated?'Simulated':caps?.commissioned&&caps.motion_gate?.mode!=='review_only'?'Commissioned':'Review only';
const waitingForFeedback=()=>!!(caps?.review_connected&&!caps.ok);
function panel(id,open){
  show(id,open);
  if(id==='config'&&open)anchor();
  $(id==='config'?'model':'actionsOpen').setAttribute('aria-expanded',String(open));
}
function openDialog(id){
  panel('config',false);panel('actions',false);
  const dialog=$(id);
  if(dialog.open)return;
  document.querySelector('dialog[open]')?.close();
  const alert=dialog.querySelector('.dialog-message');
  alert.hidden=!critical;alert.classList.toggle('critical',critical);alert.setAttribute('role',critical?'alert':'status');
  if(critical)alert.textContent='Stop not confirmed · '+stopFailure;
  if(id==='operator')$('operatorReview').append($('unverified'),$('activityBody'));
  const body=dialog.querySelector('.dialog-body');if(body)body.scrollTop=0;
  dialog.showModal();
  dialog.querySelector('h2').focus({preventScroll:true});
}
for(const dialog of document.querySelectorAll('dialog')){
  dialog.querySelector('.close').onclick=()=>dialog.close();
  dialog.querySelector('.dialog-stop').onclick=()=>$('stop').click();
}
$('operator').onclose=()=>{
  if($('operator').open)return;
  $('activityClose').before($('unverified'));
  $('activityLinks').before($('activityBody'));
};
$('operatorOpen').onclick=()=>openDialog('operator');
$('telemetryOpen').onclick=$('details').onclick=$('diagnostics').onclick=()=>openDialog('telemetry');
$('runOpen').onclick=$('historyOpen').onclick=()=>openDialog('historyDialog');
$('quickReplay').onclick=()=>{openDialog('historyDialog');$('replay').click()};
$('quickTake').onclick=()=>{openDialog('historyDialog');$('take').click()};
$('poseOpen').onclick=$('poseClose').onclick=()=>{
  poseVisible($('pose').hidden);
};
$('fit').onclick=()=>{
  const fill=$('image').classList.toggle('fill');
  $('fit').setAttribute('aria-label',fill?'Fit view':'Fill view');$('fit').setAttribute('aria-pressed',String(fill));
};
$('actionsOpen').onclick=()=>panel('actions',$('actions').hidden);
document.addEventListener('click',event=>{
  if(!event.target.closest('#config,#model,#configure'))panel('config',false);
  if(!event.target.closest('#actions,#actionsOpen'))panel('actions',false);
});
document.addEventListener('keydown',event=>{
  if(event.key==='Escape'&&live){
    event.preventDefault();
    if(!event.repeat)$('stop').click();
  }
},true);
$('dismiss').onclick=()=>{dismissed=warning;renderNotice()};
$('activityClose').onclick=()=>{
  if(critical)return;
  show('activity',false);errorText='';stopShown=false;controls();
};
$('modelClose').onclick=()=>panel('config',false);
$('instruction').onfocus=()=>{sharingPrompt=!sharing;controls()};
$('instruction').onkeydown=e=>{
  if(e.key==='Enter'&&!e.shiftKey&&!e.isComposing){e.preventDefault();$('task').requestSubmit()}
};
$('httpModel').onclick=()=>{
  if(modelChoice!=='http'){
    $('protocol').value='openai';$('endpoint').value='';$('name').value='';
  }
  $('settings').oninput();
  $('endpoint').focus();
};
const offlineEndpoint='http://127.0.0.1:18080/v1/chat/completions';
const offlineModel='Qwen/Qwen3-VL-2B-Instruct';
function choice(){
  return isCodex()?'codex':$('protocol').value==='openai'&&$('endpoint').value===offlineEndpoint&&$('name').value===offlineModel?'local':'http';
}
$('astraModel').onclick=()=>{
  $('protocol').value='codex';$('name').value=defaultModelId;
  $('settings').oninput();
};
const config=()=>({endpoint:isCodex()?'':$('endpoint').value, model:$('name').value, protocol:$('protocol').value});
$('localModel').onclick=()=>{
  $('endpoint').value=offlineEndpoint;
  $('name').value=offlineModel;$('protocol').value='openai';
  $('settings').oninput();
};
function clearForPlan(gate,plan){
  if(!gate||gate.mode==='review_only')return false;
  if(!gate.arm_interlocks)return gate.interlocks?.length===0&&!gate.global_interlocks?.length;
  const step=!plan.rollout_id&&plan.steps?.length===1?plan.steps[0]:null;
  const direct=['move_cartesian','gripper'].includes(step?.action);
  const sides=direct&&['left','right'].includes(step.side)?[step.side]:['left','right'];
  return gate.mode==='commissioned'&&gate.motion_enabled===false&&gate.global_interlocks?.length===0&&
    gate.operator_guards?.length===0&&sides.every(side=>gate.arm_interlocks[side]?.length===0)&&
    ((direct&&!step.requires_tactile&&!step.tactile&&!plan.requires_tactile&&!plan.tactile)||gate.tactile_ready===true);
}
function planState(){
  const run=current,plan=run?.plan;
  const armed=plan&&pending===run;
  const left=armed?Math.max(0,Math.ceil(plan.expires_at-Date.now()/1000)):0;
  const ready=!!(live&&caps?.commissioned&&armed&&left&&plan.executable&&
    run.guard_reasons?.length===0&&clearForPlan(caps.motion_gate,plan)&&!lost&&!moving&&!busy&&!stopping);
  if(plan){
    const state=armed?(left?'armed':'expired'):run.state;
    $('deadline').dataset.state=state;
    $('deadline').style.setProperty('--time',Math.min(100,100*left/planDuration)+'%');
    write('deadline',state==='armed'?left+' s remaining':state==='proposed'?'Closed':titleCase(state));
  }
  if(moving||dispatching||stopping||critical)show('noticeBar',false);
  const phase=stopping?'Stopping':dispatching?'Dispatching':moving?'Executing':'';
  const uncertain=critical||lost;
  if(uncertain)write('motion','Stop unconfirmed');
  else if(phase)write('motion',phase+'…');
  else if(stopShown)write('motion','Stopped');
  else if($('motion').textContent==='Stopped')write('motion','');
  write('operatorPhase',uncertain?'Stop not confirmed':phase?phase+'…':'');
  show('phase',live&&(uncertain||phase||stopShown||['Unknown','Failed'].includes($('motion').textContent)));
  if(live){
    for(const id of ['mode','badge']){
      const chip=$(id);
      chip.dataset.mode=caps.simulated?'sim':modeLabel()==='Commissioned'?'commissioned':'review';
      chip.classList.toggle('ready',ready&&!critical);
      write(id,ready&&!critical?'Ready on site':modeLabel());
    }
  }
  if(caps?.commissioned){
    const prefix=caps.measurement_source==='fixture'?'Simulated owner · ':'';
    if(live&&prefix)write('badge',prefix+$('badge').textContent);
    write('gateTitle',stopping?'Stopping':dispatching?'Dispatching plan':moving?'Supervised execution':ready?'Check workspace before approval':'Motion blocked');
    $('gate').classList.toggle('ready',ready);
    $('onSite').disabled=!ready;
    if(!ready)$('onSite').checked=false;
  }else $('onSite').disabled=true;
  if(pending)verdict(pending,ready);
  else if(run?.state==='proposed'){
    show('verdict',false);show('guards',false);
  }
  return ready;
}
$('onSite').onchange=controls;
setInterval(()=>{if(caps?.commissioned)controls()},250);
let attending=false,stoppedTask=null;
setInterval(async()=>{
  if(!live||!caps?.commissioned||!activeRun(current)||current.task_id===stoppedTask||document.hidden||attending||stopping)return;
  attending=true;
  const version=generation,run=current;
  try{await post('attend',{task_id:current.task_id},600)}
  catch{if(version===generation&&run===current&&activeRun(current))write('progress','Checking station task state…')}
  finally{attending=false}
},180);
function inputField(key,p,value,tool){
  const field=node('input'),label=node('label',parameterName(key,p.unit,tool)||titleCase(key));
  const scale=({m:1000,rad:180/Math.PI})[p.unit]||1;
  const unit=({m:'mm',rad:'°'})[p.unit]||p.unit||'';
  field.name=field.dataset.key=key;field.dataset.scale=scale;field.title='Schema field · '+key;
  field.type=!tool||p.type==='string'?'text':p.type==='boolean'?'checkbox':'number';
  field.required=field.type!=='checkbox';
  if(!tool)field.pattern='[a-f0-9]{32}';
  if(field.type==='checkbox')field.checked=!!value;
  else if(field.type==='number'){
    if(p.min!=null)field.min=p.min*scale;
    if(p.max!=null)field.max=p.max*scale;
    field.step=scale===1?p.step||'any':'any';
    if(value!=null)field.value=String(value*scale);
    if(unit)label.append(' · '+unit);
  }else field.value=value??'';
  if(scale!==1){
    const stepper=node('span','','stepper');
    const step=by=>{
      const button=node('button',by<0?'−':'+');button.type='button';
      button.setAttribute('aria-label',(by<0?'Decrease ':'Increase ')+key+' by 1 '+unit);
      button.onclick=()=>field.value=Math.min(field.max===''?Infinity:+field.max,Math.max(field.min===''?-Infinity:+field.min,(+field.value||0)+by));
      return button;
    };
    stepper.append(step(-1),field,step(1));label.append(stepper);
  }else label.append(field);
  if(p.min!=null&&p.max!=null)label.append(node('span',+(p.min*scale).toFixed(3)+' to '+ +(p.max*scale).toFixed(3)+' '+unit,'range'));
  return label;
}
const argumentValue=i=>i.type==='checkbox'?i.checked:i.type==='number'?i.valueAsNumber/Number(i.dataset.scale):i.value;
const toolOption=t=>new Option(t.label||t.name.split('_').map(titleCase).join(' '),t.name);
$('primitive').onchange=()=>{
  const tool=caps.tools.find(t=>t.name===$('primitive').value);
  $('inputs').replaceChildren(...Object.entries(tool?.parameters||{rollout_id:{}}).map(([k,p])=>inputField(k,p,p.default,tool?.name)));
};
$('manual').onsubmit=handle(async()=>{
  controls();
  if($('requestPreview').disabled||busy||moving||stopping||!live||pending||critical)return;
  const tool=$('primitive').value,body={camera:$('camera').value};
  const args=Object.fromEntries([...$('inputs').querySelectorAll('input')].map(i=>[i.name,argumentValue(i)]));
  if(tool==='rollout')body.rollout_id=args.rollout_id;
  else body.action={tool,arguments:args};
  busy=true;controls();
  const epoch=actionEpoch,version=generation;
  try{
    const run=await post('preview',body);
    if(epoch!==actionEpoch)return;
    display(run,true);await recent();
  }
  finally{if(version===generation){busy=false;controls()}}
});
let scanNumber=0;
function discover(){
  const version=generation,scan=++scanNumber;
  const stations=new Map(),initial=$('url').value;
  let auto=initial;
  $('stations').replaceChildren(node('p','Finding stations…'));
  show('offlineList',false);show('startHint',false);
  for(const port of discoveryPorts){
    const address='http://127.0.0.1:'+port;
    const fallback=({18130:'T701-HT',18120:'MuJoCo arm',18121:'MuJoCo rover',18122:'Custom'})[port]||'Station :'+port;
    function add(c){
      if(version!==generation||scan!==scanNumber)return;
      const online=!!(agentStation(c)&&c.profile&&c.connected);
      const button=node('button','','station-entry');
      const name=profileName(c?.profile)||fallback;
      button.append(node('i','','dot '+(online?'good':'')),node('strong',name));
      if(!name.endsWith(':'+port))button.append(node('span',':'+port));
      button.append(node('span',online?'Connect':'Retry',online?'primary':''));
      button.onclick=handle(async()=>{$('url').value=address;await connect()});
      stations.set(port,{button,online,address});
      const entries=discoveryPorts.map(p=>stations.get(p)).filter(Boolean);
      const up=entries.filter(e=>e.online),down=entries.filter(e=>!e.online);
      $('stations').replaceChildren(...up.map(e=>e.button));
      $('offlineStations').replaceChildren(...down.map(e=>e.button));
      show('offlineList',down.length);write('offlineCount','Not running ('+down.length+')');
      show('startHint',!up.length&&entries.length===discoveryPorts.length);
      if(up.length&&$('url').value===auto&&!$('address').open)$('url').value=auto=up[0].address;
    }
    fetch(address+'/v1/capabilities',{cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(2600)})
      .then(r=>r.ok?r.json():null).then(add,()=>add(null));
  }
}
$('connect').onkeydown=e=>{
  if(e.key==='Enter'&&e.target.matches('h2,dialog')){
    e.preventDefault();$('stations').querySelector('button')?.click();
  }
};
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
function renderNotice(){
  const showWarning=live&&!critical&&!moving&&!stopping&&warning&&warning!==dismissed;
  show('noticeBar',showWarning);
  write('notice',showWarning?warning:'');
  show('dismiss',!waitingForFeedback());
}
function emergency(enabled){
  critical=enabled;
  for(const id of ['stop','pose','phase'])$(id).classList.toggle('unconfirmed',enabled);
  $('activity').classList.toggle('critical',enabled);
  $('activity').setAttribute('role',enabled?'alert':'status');
  if(!enabled){
    stopFailure='';
    for(const el of document.querySelectorAll('.dialog-message.critical')){
      el.hidden=true;el.classList.remove('critical');el.setAttribute('role','status');
    }
  }
}
function notice(error,options={}){
  if(options.critical){
    stopFailure=String(error);
    emergency(true);
    panel('config',false);poseVisible(!compact.matches&& !$('pose').hidden);
    show('activity',true);show('activityClose',false);
    write('activityTitle','Stop not confirmed');
    write('answer',stopFailure);
    write('motion','Stop unconfirmed');
    write('stopText','Stop — unconfirmed');
    for(const id of ['unverified','decision','binding','quickTake','quickReplay','runOpen','verdict','guards'])show(id,false);
    for(const id of ['preview','deltas','caveat'])write(id,'');
    $('activity').scrollTop=0;
    const alert=document.querySelector('dialog[open] .dialog-message');
    if(alert){
      alert.classList.add('critical');alert.setAttribute('role','alert');
      alert.hidden=false;alert.textContent='Stop not confirmed · '+stopFailure;
    }
    controls();return;
  }
  if(critical)return;
  errorText=error?.message||error||'';
  const message=document.querySelector('dialog[open] .dialog-message');
  if(message){
    message.hidden=!errorText;message.textContent=errorText;
  }
  if(!$('config').hidden)write('modelStatus',errorText);
  if(!live&&errorText)write('notice',errorText);
  if(errorText&&!message){
    show('activity',true);
    write('activityTitle',stopping?'Stopped':/expired/i.test(errorText)?'Proposal expired':'Check station');
    if(!pending)resetPreview();
    write('answer',errorText);show('unverified',false);
    if(!pending){
      write('preview','');
      for(const id of ['binding','quickTake','quickReplay','runOpen'])show(id,false);
    }
  }
}
function handle(fn){return async event=>{
  event.preventDefault();
  const version=generation,epoch=actionEpoch;
  try{notice('');await fn()}catch(error){
    if(version===generation&&epoch===actionEpoch)notice(error);
  }
}}
function pill(id,state,ok){
  if(id==='robot'){
    const tone=ok?'good':state==='Offline'?'':'warn';
    setDot('stationDot',tone);
    write('connection',state==='Connected'?'Live':state);
    $('connection').className=tone;
  }else{
    write('modelName',verified||$('name').value||defaultModelId);
    $('model').title=state;
    if(!errorText)write('modelStatus',ok?'':state);
  }
}
function controls(){
  const elapsed=performance.now()-lastFrame+frameAge;
  const failed=caps?.cameras?.some(c=>c.id===$('camera').value&&c.state==='failed');
  const fresh=live&&!lost&&!failed&&elapsed<3000&&lastFrame>0;
  const locked=busy||moving||stopping||critical;
  const waiting=waitingForFeedback();
  const ready=planState();
  $('scene').disabled=!fresh||!sharing||!modelReady||locked;
  $('ask').disabled=$('scene').disabled||waiting;
  $('send').disabled=waiting||$('scene').disabled;
  show('send',!moving&&!stopping);show('composerStop',live&&(moving||stopping));
  $('send').title=stopping?'Stopping':moving?'Executing':mode==='task'?'Propose task':'Ask about scene';
  $('take').disabled=$('quickTake').disabled=$('reviewCorrection').disabled=!fresh||locked||waiting;
  $('requestPreview').disabled=!fresh||locked||waiting||!!pending;
  $('reject').disabled=!live||locked||!pending;
  $('approve').disabled=$('approve').hidden||!fresh||waiting||locked||!pending||(caps?.commissioned&&(!ready||!$('onSite').checked));
  $('camera').disabled=locked;
  $('model').disabled=live&&(critical||lost);
  for(const tile of $('tiles').children)tile.disabled=locked||tile.classList.contains('offline');
  for(const input of $('settings').elements)input.disabled=locked;
  $('astraModel').disabled=$('localModel').disabled=$('httpModel').disabled=locked;
  modelChoice=choice();
  for(const [id,key] of [['astraModel','codex'],['localModel','local'],['httpModel','http']]){
    const family={codex:'codex',local:'offline',http:'byo'}[key];
    const spec=caps?.compatible_models?.find(m=>m.family===family);
    $(id).disabled=locked||!!caps?.compatible_models?.length&&!spec;
    $(id).title=spec?'Cameras: '+spec.cameras.join(', ')+' · '+spec.modes.join(', ')+' · '+spec.actions.length+' tools':'';
    $(id).setAttribute('aria-pressed',String(modelChoice===key));
  }
  $('endpoint').disabled=isCodex()||locked;
  $('endpoint').required=!isCodex();
  for(const id of ['protocolField','urlField','httpNote'])show(id,modelChoice==='http');
  show('codexNote',isCodex());
  $('consent').disabled=$('modelConsent').disabled=locked||!modelReady||!live;
  $('modelConsent').checked=$('consent').checked;
  show('shareBar',live&&sharingPrompt&&$('config').hidden&&!moving&&!stopping);
  show('activityClose',!locked&&!pending);
  const dirty=JSON.stringify(config())!==savedModel;
  $('saveModel').classList.toggle('primary',dirty);write('saveModel',dirty?'Save & check':'Re-check');
  poseStatus();
  $('stop').disabled=!live;
  for(const button of document.querySelectorAll('.stop-button')){
    button.disabled=!live;button.classList.toggle('stopping',stopping);
    if(button!==$('stop'))button.lastChild.textContent=stopping?'Stopping…':'Stop';
  }
  write('stopText',critical?'Stop — unconfirmed':stopping?'Stopping…':'Stop');
  $('telemetryOpen').disabled=!live&&$('monitor').hidden;
  $('historyOpen').disabled=!live;
  show('operatorOpen',live&&caps?.commissioned);
  const age=lastFrame?(elapsed/1000).toFixed(1)+' s':'unavailable';
  const state=live?(fresh?'Live':'Stale'):($('monitor').hidden?'Offline':'Read-only');
  write('fresh',contact?state+' · Frame age '+age+' · Last contact '+Math.max(0,Math.floor((Date.now()-contact)/1000))+' s ago':'');
  show('image',fresh);show('empty',!fresh);
  write('empty',live?(failed?'Camera offline':'Waiting for a verified frame…'):$('monitor').hidden?'Connect a station to see its cameras':'Read-only · Open Telemetry for status');
  setDot('feedDot',fresh?'good':'warn');
  write('cameraName',$('camera').value);
  write('feed-age',fresh?'Live · '+age:failed?'Offline':'Waiting');
  const prompt=live&&!sharing&&!critical;
  $('caption').disabled=!prompt;
  write('caption',critical?'Esc retries Stop':prompt?(verified?'Allow sharing with '+verified+' to start':'Connect a model to start'):'Enter to send · Esc stops');
}
function clear(){
  sharing=false;pending=null;sharingPrompt=false;
  $('consent').checked=false;
  $('onSite').checked=false;
  show('decision',false);
  controls();
}
function shareText(){
  const describe=(...lines)=>{for(const id of ['sharing','modelSharing'])$(id).replaceChildren(...lines.map((line,i)=>node(i?'span':'strong',line)))};
  write('verifiedModel',verified?'Verified model · '+verified:'');
  if(!verified){
    describe('Configure a model first to preview what will be shared.');
    return;
  }
  const source=caps.measurement_source==='fixture'?'Offline simulated owner':caps.simulated?'Simulation':'Physical';
  const destination=isCodex()?'OpenAI via signed-in Codex app-server':(choice()==='local'?'Offline local · ':'BYO endpoint · ')+$('endpoint').value;
  describe('Share with '+verified+' · '+destination,
    source+' · One fresh JPEG from '+$('camera').value+' per request, with camera ID and provenance.',
    'Your instruction, tool definitions and response format. This session only. Stop clears sharing.');
}
function setup(sim){
  $('sim').setAttribute('aria-expanded',String(sim));$('own').setAttribute('aria-expanded',String(!sim));
  $('address').open=true;
  show('setup',sim);show('custom',!sim);
  $('url').value=sim?'http://127.0.0.1:'+($('world').value==='arm'?18120:18121):localStorage.getItem('customStation')||'';
  write('kind',$('world').value);
}
$('sim').onclick=$('world').onchange=()=>setup(true);
$('own').onclick=()=>setup(false);
$('robot').onclick=()=>{openDialog('connect');discover()};
$('model').onclick=$('configure').onclick=()=>{
  if(!live){$('robot').click();return}
  write('modelStatus',modelReady?'':$('model').title);
  panel('config',$('config').hidden);controls();
};
async function check(){
  const epoch=actionEpoch, station=generation;
  busy=true;modelReady=false;verified='';controls();pill('model','Checking');
  try{
    const m=await post('model/check',{},isCodex()?40000:8000);
    if(epoch!==actionEpoch||station!==generation)return;
    const modelProvider=m.modelProvider??m.model_provider;
    modelReady=m.status==='ready'&&!!(m.selected_model||m.model)&&(!isCodex()||
      ((modelProvider===undefined||modelProvider==='openai')&&m.protocol==='codex'&&m.selected_model===$('name').value&&m.transport==='stdio'));
    if(modelReady)verified=m.selected_model||m.model;
    else notice(m.diagnostic||(isCodex()?'Check Codex sign-in and model access.':'Check the model ID and inference URL.'));
    if(!modelReady)panel('config',true);
    sharingPrompt=modelReady&&(!$('config').hidden||document.activeElement===$('instruction')||sharingPrompt);
  }finally{
    if(station===generation){
      busy=false;
      pill('model',modelReady?'Ready · '+verified:'Unavailable',modelReady);
      shareText();controls();
    }
  }
}
$('settings').onsubmit=handle(async()=>{
  if(!live||moving||busy||stopping||lost||critical)return;
  const epoch=actionEpoch,version=generation;
  busy=true;modelReady=false;verified='';clear();shareText();
  try{
    await post('model',config());
    if(epoch===actionEpoch)savedModel=JSON.stringify(config());
    if(epoch===actionEpoch)await check();
  }finally{if(version===generation){busy=false;controls()}}
});
$('settings').oninput=()=>{
  const version=generation;
  if(sharing||pending)post('consent',{cameras:[],data}).catch(()=>{
    if(version===generation)notice('Reconnect to confirm consent was cleared.');
  });
  clear();verified='';modelReady=false;shareText();pill('model','Unsaved');controls();
};
$('modelConsent').onchange=()=>{ $('consent').checked=$('modelConsent').checked;$('consent').dispatchEvent(new Event('change')) };
$('consent').onchange=handle(async()=>{
  const epoch=actionEpoch,version=generation;
  const cameras=$('consent').checked?[$('camera').value]:[];
  clear();sharingPrompt=true;$('consent').checked=!!cameras.length;busy=true;controls();
  try{
    const c=await post('consent',{cameras,data,model:config(),simulated:caps.simulated});
    sharing=$('consent').checked=epoch===actionEpoch&&c.cameras.includes($('camera').value);
  }finally{
    if(version===generation){
      busy=false;$('consent').checked=sharing;
      if(sharing)panel('config',false);
      controls();
    }
  }
});
$('camera').onchange=handle(async()=>{
  const version=generation;
  lastFrame=stamp=0;busy=true;clear();show('correct',false);
  renderCameras();shareText();
  try{await post('consent',{cameras:[],data})}
  finally{if(version===generation){busy=false;controls();frame()}}
});
// Only one thumbnail request at a time. The primary never waits on it.
const thumbnails=new Map(), proofs=new Map();
let thumbnailBusy=false,nextTile=0;
function dropTiles(){
  for(const {img} of thumbnails.values())URL.revokeObjectURL(img.src);
  thumbnails.clear();proofs.clear();$('tiles').replaceChildren();
}
function renderCameras(){
  const selected=$('camera').value;
  write('capture',[proofs.get(selected)||'Waiting for a verified frame.',...Array.from(proofs,([id,text])=>id===selected?'':text)].filter(Boolean).join('\n'));
  const others=caps.cameras.filter(c=>c.id!==selected);
  for(const [id,{tile,img}] of thumbnails){
    if(!others.some(c=>c.id===id)){
      URL.revokeObjectURL(img.src);tile.remove();thumbnails.delete(id);
    }
  }
  others.sort((a,b)=>Number(a.state==='failed')-Number(b.state==='failed'));
  for(const c of others){
    if(!thumbnails.has(c.id)){
      const tile=node('button','','camera-tile'),img=new Image();
      img.alt='';img.hidden=true;
      tile.append(img,node('span',c.id,'tile-label'),node('span','⌟','tile-expand'));
      tile.onclick=()=>{
        if($('camera').disabled||tile.disabled)return;
        $('camera').value=c.id;$('camera').dispatchEvent(new Event('change'));
      };
      thumbnails.set(c.id,{tile,img,stamp:0,last:0});
      $('tiles').append(tile);
    }
    const entry=thumbnails.get(c.id);
    const offline=c.state==='failed';
    entry.tile.classList.toggle('offline',offline);
    entry.tile.title=c.id+(offline?' · Offline':' · Switch camera');
    if(offline||performance.now()-entry.last>12000)entry.img.hidden=true;
  }
}
setInterval(()=>{
  if(!live||document.hidden||thumbnailBusy||frameBusy||!lastFrame||performance.now()-lastFrame+frameAge>750)return;
  const choices=[...thumbnails].filter(([,entry])=>!entry.tile.classList.contains('offline'));
  if(choices.length)frame(choices[nextTile++%choices.length][0]);
},2300);
async function frame(secondary){
  const cam=secondary||$('camera').value, entry=secondary&&thumbnails.get(cam);
  if(!live||lost||!cam||caps.cameras.some(c=>c.id===cam&&c.state==='failed')||(secondary?!entry||thumbnailBusy:frameBusy))return;
  if(entry)thumbnailBusy=true;else frameBusy=true;
  const version=generation,started=performance.now();
  let url;
  try{
    const response=await fetch(base+'/v1/cameras/'+encodeURIComponent(cam)+'.jpg',{
      cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',
      priority:entry?'low':'high',signal:AbortSignal.timeout(entry?1250:2500)
    });
    if(version!==generation)return;
    const header=k=>response.headers.get('X-RoboRun-'+k);
    const captured=Number(header('Capture-Monotonic-Ns'));
    if(!response.ok||header('Frame-Redacted')!=='true'||header('Simulated')!==String(caps.simulated)||!(captured>(entry?entry.stamp:stamp)))return;
    const bytes=await response.arrayBuffer();
    const digest=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),b=>b.toString(16).padStart(2,'0')).join('');
    if(digest!==header('Frame-SHA256'))return;
    const img=new Image();
    url=URL.createObjectURL(new Blob([bytes],{type:'image/jpeg'}));
    img.src=url;await img.decode();
    if(version!==generation||(entry?entry!==thumbnails.get(cam):cam!==$('camera').value))return;
    const card=caps.cameras.find(c=>c.id===cam);
    if(!card||card.state==='failed')return;
    const age=Number(header('Frame-Age-Ms')||0)+performance.now()-started;
    if(!Number.isFinite(age)||age<0||age>=3000)return;
    const target=entry?entry.img:$('image');
    URL.revokeObjectURL(target.src);target.src=url;target.hidden=false;url=null;
    const calibration=typeof card.calibration==='string'?card.calibration:card.calibration?'metadata available':'unavailable';
    const proof=cam+' · '+img.naturalWidth+' × '+img.naturalHeight+' · '+(caps.simulated?'Rendered':(card.pose_verified?'Pose available':'Pose unverified')+' · Calibration '+calibration)+' · '+captured+' ns · SHA-256 '+digest;
    proofs.set(cam,proof);
    if(entry){entry.stamp=captured;entry.last=performance.now();return}
    stamp=captured;lastFrame=performance.now();contact=new Date();frameAge=age;
    if($('telemetry').open)renderCameras();
    else write('capture',proof);
  }catch{ /* freshness timer disables actions */ }
  finally{
    if(url)URL.revokeObjectURL(url);
    if(entry)thumbnailBusy=false;else frameBusy=false;
    if(version===generation)controls();
  }
}
function clearance(geometry){
  const mm=geometry?.clearance_mm??geometry?.table_clearance_mm??geometry?.min_clearance_mm;
  if(Number.isFinite(mm))return mm;
  if(Number.isFinite(geometry?.clearance_m))return geometry.clearance_m*1000;
  const match=geometry?.detail?.match(/([+−-]?\d+(?:\.\d+)?)\s*mm\b/i);
  return match?Number(match[1].replace('−','-')):null;
}
const distance=mm=>mm==null?'—':(mm<0?'−':'+')+Math.abs(mm).toFixed(1)+' mm';
const values=v=>Array.isArray(v)?v.map(n=>Number.isFinite(n)?+n.toFixed(3):n).join(', '):typeof v==='object'&&v?Object.entries(v).map(([k,n])=>k+' '+values(n)).join(' · '):String(v);
function drawPose(t,gate){
  const {points,start,end,delta,label,projected,side}=motionInfo(pending||(moving?current:null));
  const root=$('drawing'),base=t.base,arms=gate?.joint_diagnostics,tools=t.tool_pos_m;
  root.replaceChildren();
  function add(tag,attrs,content){
    const el=document.createElementNS(root.namespaceURI,tag);
    for(const key in attrs)el.setAttribute(key,attrs[key]);
    if(content!=null)el.textContent=content;
    root.append(el);
    return el;
  }
  const use=(id,x=0,y=0,attrs)=>add('use',{href:'#'+id,x,y,...attrs});
  const text=(x,y,v)=>add('text',{x,y,'text-anchor':'middle'},v);
  const line=(points,stroke='#ffffff59',attrs)=>add('polyline',{points:points.join(' '),stroke,fill:'none',...attrs});
  const circle=([cx,cy],r=3,stroke='#eee',fill='none')=>add('circle',{cx,cy,r,stroke,fill});
  const amber='#e3b47c',purple='var(--preview)',white='#f2f1ef';
  function vector(path,color=purple){
    line(path,color,{class:'vec','stroke-dasharray':moving?'none':'3 2'});
    circle(path.at(-1),4,color);
  }
  use(base?'roverGrid':arms?'dual':'single');
  if(base){
    const {x,y,yaw}=base;
    trail.push([x,y]);if(trail.length>60)trail.shift();
    const bounds=i=>{
      const a=[...trail,...points].map(p=>p[i]);
      return [Math.min(...a),Math.max(...a)];
    };
    const [l,r]=bounds(0),[b,h]=bounds(1);
    const limit=Math.min(288/Math.max(2,r-l+1),150/Math.max(2,h-b+1));
    const unit=10**Math.floor(Math.log10(limit));
    const scale=[5,2,1].find(v=>v*unit<=limit)*unit;
    const project=([a,c])=>[144+(a-(l+r)/2)*scale,75-(c-(h+b)/2)*scale];
    line(trail.map(project));
    if(points.length>1)vector(points.map(project));
    use('roverMark',0,0,{transform:'translate('+project([x,y])+') rotate('+(-yaw*180/Math.PI)+')'});
    line([[10,141],[10+scale,141]],white);
    text(21,136,'1 m');
    return;
  }
  const plan=([x,y])=>[236-y*120,136-x*120];
  const height=mm=>110-Math.min(200,Math.max(-60,mm))/2;
  for(const key of arms?['right','left']:['left']){
    const right=key==='right',a=arms?.[key],g=a?.geometry;
    const links=t.link_points_m?.[key],target=key===side||!arms;
    const pos=links?.at(-1)??t[key]?.tool_pos_m??tools?.[key]??(target&&(Array.isArray(tools)?tools:start));
    const mm=arms?clearance(g):pos?.[2]*1000;
    const x=arms&&links?.length===4?88+links[3][1]*120:arms?right?58:118:pos?Math.min(268,20+pos[0]*500):144;
    const y=Number.isFinite(mm)?height(mm):110;
    const color=mm<0?amber:white;
    if(arms&&!pos)text(right?211:260,76,right?'R':'L');
    if(links?.length===4&&(!waitingForFeedback()||caps.review_connected)){
      if(right&&t.link_points_m.left?.length===4){
        const shoulder=([,l,z],tool,m)=>[88+l*120,height(m)-(z-tool[2])*120];
        const left=t.link_points_m.left;
        line([shoulder(links[0],links[3],mm),shoulder(left[0],left[3],clearance(arms.left?.geometry))]);
      }
      const views=arms?[([,l,z])=>[88+l*120,y-(z-links[3][2])*120],plan]
        :[([a,,z])=>[x+(a-pos[0])*500,y-(z-pos[2])*120]];
      for(const project of views){
        const nodes=links.map(project);
        line(nodes,white,{'stroke-width':2.25});
        nodes.forEach((p,i)=>circle(p,2.5,white,'#19191b')&&a?.checks?.[[1,3,6][i]]?.command_ok===false&&circle(p,5,amber));
        const [u,v]=nodes[3],spread=t.gripper_rad?.[key]??t[key]?.gripper_rad;
        if(Number.isFinite(spread))line([[u-spread*2,v+5],[u,v],[u+spread*2,v+5]],white);
      }
    }else{
      line([[x,y],[x,110]],color);
      use('diamond',x,y,{stroke:color,fill:waitingForFeedback()||!Number.isFinite(mm)||arms&&g?.state!=='measured'?'none':color});
      if(arms&&pos)circle(plan(pos));
    }
    if(Number.isFinite(mm))text(x,y>90?y-9:y+16,signed(Math.round(mm)));
    if(!arms)['pad_a','pad_b'].forEach((pad,i)=>{
      const f=t.force_n?.[pad],u=x+(i?15:-15);
      if(Number.isFinite(f)){
        add('rect',{x:u,y:y-1.4*Math.min(f,10),width:3,height:1.4*Math.min(f,10),fill:'#7bdd98'});
        text(u,y+26,f.toFixed(1));
      }
    });
    if(target&&label&&end){
      const dx=arms?delta[1]:delta[0],dy=-delta[2],n=Math.hypot(dx,dy);
      const tone=projected<0?amber:purple;
      if(arms)vector([plan(start),plan(end)],tone);
      if(n){
        const gx=x+dx/2,gy=y+dy/2;
        vector([[x,y],[gx,gy]],tone);
        use('diamond',gx,gy,{stroke:tone,fill:'none','stroke-dasharray':'2 2'});
      }
      if(!caps.simulated&&(!caps.commissioned||pending?.guard_reasons?.length||pending?.plan&&!pending.plan.executable))line([[x-3,y],[x+3,y]],amber);
      text(arms?88:144,31,label+(projected<0?' · ends '+signed(projected)+' mm':'')).setAttribute('fill',tone);
      if(arms||n<32){
        const u=arms?(x<88?144:32):x<144?252:36;
        line([[x,y],[u,86]],purple);
        use('zoomBox',u,86,{class:'loupe'});
        const len=n||Math.abs(delta[0]),w=n?dx*18/n:0,h=n?dy*18/n:-18;
        vector([[u-w,79-h],[u+w,79+h]],tone);
        text(u,111,+len.toFixed(1)+' mm');
      }
    }
  }
}
function poseStatus(){
  const age=(performance.now()-poseTime)/1000;
  $('pose').toggleAttribute('data-lost',lost);
  $('poseViz').toggleAttribute('data-stale',age>1);
  show('noPose',lost);
  if(lost)$('drawing').replaceChildren();
  show('lastKnown',lost);
  write('lastKnown','Last known · '+Math.floor(age)+' s ago');
  write('poseState',lost?'Offline':waitingForFeedback()?'Waiting':age>1?'Stale '+age.toFixed(1)+' s':'Live');
}
function poseReadings(t,gate){
  const rows=[],issues=[],headers=[];
  const arms=gate?.joint_diagnostics||{}, transport=gate?.transport||{};
  for(const side of ['right','left'].filter(side=>arms[side]||transport[side]||gate?.arm_interlocks?.[side])){
    const m=transport[side],g=arms[side]?.geometry,mm=clearance(g);
    const canOK=m&&String(m.can).toLowerCase()==='ok'&&m.fresh===m.total&&m.total===m.fault_zero&&(!m.expected||m.total===m.expected);
    const check=arms[side]?.checks?.find(j=>j.command_ok===false);
    const reason=gate.arm_interlocks?.[side]?.[0]||(check?'J'+check.joint+' out of limits':!canOK?'Check motor feedback':g?.state!=='measured'?'Geometry unverified':mm<0?'Below table reference':'');
    const fault=!!reason,tone=fault?'warn':'good';
    const can=m?'CAN '+String(m.can).toUpperCase()+' · '+m.fresh+'/'+m.total:'No CAN data';
    const row=node('div','','reading');
    row.append(node('i','','dot '+tone),titleCase(side),node('strong',distance(mm),tone),node('span',can));
    if(reason){
      const detail=node('span',reason,'arm-reason warn');detail.title=reason;row.append(detail);
    }
    const header=node('div','','arm-summary');
    const verdict=node('strong',titleCase(side)+' · '+(fault?'Requires review':'Checks pass'),tone);
    verdict.prepend(node('i','','dot '+tone));
    header.append(verdict,node('span',distance(mm)+(mm< -35?' · below −35 mm threshold':''),'mono'),node('span',can));
    headers.push(header);
    rows.push(row);
    if(mm<0)issues.push(titleCase(side)+' clearance '+distance(mm));
    else if(fault)issues.push(titleCase(side)+' arm check');
  }
  $('armHeader').replaceChildren(...headers);
  $('operatorArms').replaceChildren(...headers.map(el=>el.cloneNode(true)));
  if(!rows.length){
    const add=(label,value,unit='')=>{
      if(value==null)return;
      const row=node('div',label,'reading');
      row.append(node('strong',values(value)+unit));rows.push(row);
    };
    add('Tool XYZ',t.tool_pos_m??t.tool_xyz_m??t.xyz_m??t.ee_pos_m,' m');
    add('Gripper',t.gripper_rad??t.gripper_m??t.gripper,t.gripper_rad!=null?' rad':t.gripper_m!=null?' m':'');
    if(t.base)add('Base','x '+t.base.x.toFixed(2)+' m · y '+t.base.y.toFixed(2)+' m · '+Math.round(t.base.yaw*180/Math.PI)+'°');
    add('Force',t.force_n,' N');
    if(!rows.length)add('Sensors',telemetry(t)||caps.sensors?.join(', ')||'No readings');
  }
  $('readings').replaceChildren(...rows.slice(0,4));
  return issues;
}
function grid(id,rows){
  $(id).replaceChildren(...rows.flatMap(row=>row.map(text=>node('span',text))));
}
function feedback(s){
  if(lost&&critical&&s.ok){
    emergency(false);show('activity',false);write('motion','Unknown');
  }
  poseTime=performance.now();
  caps.revision=s.revision;caps.ok=s.ok;moving=!!s.moving||activeRun(current)&&current.task_id!==stoppedTask;lost=false;
  caps.review_connected=s.review_connected??caps.review_connected;
  const waiting=waitingForFeedback(),gate=s.motion_gate;
  if(waiting)readinessGaps++;
  pill('robot',waiting?'Waiting':'Connected',!waiting);
  caps.cameras=(s.cameras||caps.cameras).map(c=>({...caps.cameras.find(old=>old.id===c.id),...c,...gate?.cameras?.[c.id]}));
  renderCameras();
  grid('cameraHealth',[['Camera','Stream','Age / rate','Calibration'],...caps.cameras.map(c=>[
    c.id,c.state||'Available',[Number.isFinite(c.age_s)?c.age_s.toFixed(1)+' s':'',Number.isFinite(c.fps)?c.fps.toFixed(1)+' fps':''].filter(Boolean).join(' · ')||'—',
    [c.width&&c.height?c.width+' × '+c.height:'',c.calibration?values(c.calibration):'—'].filter(Boolean).join(' · ')
  ])]);
  show('transport',!!gate?.transport);
  if(gate?.transport)grid('motorRows',[['Arm','Bus','Fresh','Fault-zero'],...Object.entries(gate.transport).map(([side,m])=>[
    titleCase(side),'CAN '+String(m.can).toUpperCase(),m.fresh+'/'+m.total+(m.expected!=null&&m.total!==m.expected?' · expected '+m.expected:''),m.fault_zero+'/'+m.total
  ])]);
  caps.motion_gate=gate;caps.telemetry=s.telemetry;
  caps.compatible_models=s.compatible_models??caps.compatible_models;
  drawPose(s.telemetry||{},gate);
  write('mode',modeLabel());
  show('gate',!!gate);show('checks',!!(gate?.joint_diagnostics||gate?.recovery));
  const advisory=gate?.advisories||[], issues=poseReadings(s.telemetry||{},gate);
  const failed=caps.cameras.some(c=>c.state==='failed');
  show('advisory',advisory.length>0);
  write('advisory',advisory[0]?.split(' · ')[0]||'');$('advisory').title=advisory.join(' · ');
  const blocked=pending?.plan?!clearForPlan(gate,pending.plan)||!pending.plan.executable||pending.guard_reasons?.length:gate?.global_interlocks?.length||(!gate?.arm_interlocks&&gate?.interlocks?.length);
  setDot('healthDot',waiting||advisory.length||issues.length||failed||blocked?'warn':'good');
  if(waiting)dismissed='';
  warning=waiting?'Waiting for the robot to report in · You can still ask about the scene.':
    [gate&&!caps.commissioned?'Review only':blocked&&!moving&&!dispatching?'Motion blocked':'',issues[0],advisory[0]?.split(' · ')[0]].filter(Boolean).join(' · ');
  renderNotice();
  if(gate){
    if(caps.commissioned){
      const chips=[gate.motion_enabled===false?'Motion locked':gate.motion_enabled===true?'Motion enabled':'Motion unknown',
        gate.calibrated?'Table calibrated':'Check table calibration',
        gate.tactile==='unplugged'||advisory.some(a=>a.includes('PaXini unplugged'))?'PaXini unplugged':gate.tactile_ready?'Tactile ready':'Check tactile feedback',...advisory.map(a=>a.split(' · ')[0])];
      $('stationState').replaceChildren(...Array.from(new Set(chips),c=>node('span',c,'chip')));
    }
    const arms=Object.entries(gate.joint_diagnostics||{});
    const reasons=[];
    const group=(label,list)=>{if(list?.length)reasons.push(label+' · '+list.join(' · '))};
    group('Station veto',gate.operator_guards);
    group('Global',gate.global_interlocks?.filter(reason=>!gate.operator_guards?.includes(reason)));
    const withoutSide=text=>text.replace(/^(left|right)(?:\s*[:·])?\s+/i,'');
    for(const [side,list] of Object.entries(gate.arm_interlocks||{}))group(titleCase(side),list.map(withoutSide));
    if(!reasons.length)group('Interlocks',gate.interlocks);
    group('Advisories',advisory);
    write('reasons',reasons.join('\n')||(moving?'Supervise the active task.':pending?'Review the exact plan.':'Request a fresh station preview.'));
    $('geometry').replaceChildren(...arms.filter(([side,r])=>{
      const detail=r.geometry?.detail;
      return detail&&!gate.arm_interlocks?.[side]?.some(reason=>withoutSide(reason)===withoutSide(detail))&&
        !reasons.some(text=>text.includes(detail));
    }).map(([side,r])=>node('div',titleCase(side)+' · '+withoutSide(r.geometry.detail),r.geometry.state!=='measured'?'warn':'')));
    $('diagnosis').replaceChildren(...arms.map(([side,r])=>{
      const section=node('div',titleCase(side)+' · '+(r.detail||''));
      const joints=node('div','','joints mono');
      for(const j of r.checks||[]){
        const cell=node('span','J'+j.joint+'\n'+j.encoder_rad.toFixed(5),j.command_ok?'':'warn');
        cell.title=j.command_ok?'Within command bounds':'Outside command bounds';
        joints.append(cell);
      }
      section.append(' · rad',joints);return section;
    }));
    $('recovery').replaceChildren(...(gate.recovery||[]).map(text=>node('li',text)));
  }
  if(!critical&&!moving&&!stopShown&&!['Unknown','Failed'].includes($('motion').textContent))write('motion','');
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
    if(!lost){actionEpoch++;statusEpoch++}
    lost=true;modelReady=false;verified='';shareText();
    clear();pill('robot','Connection lost');write('motion','Unknown');
    setDot('healthDot','warn');
    notice('Station unreachable. Use the physical emergency stop immediately.',{critical:true});
    return;
  }
  show('monitor',false);$('stop').disabled=true;
  release();
  generation++;actionEpoch++;live=false;modelReady=false;session=null;verified='';lastFrame=0;
  busy=false;moving=false;dropTiles();clear();openDialog('connect');discover();show('work',false);show('noticeBar',false);
  pill('robot','Offline');pill('model','Unchecked');
  $('station').querySelector('button').textContent='Retry';
  $('address').open=true;notice(connectionMessage(base,reached));
}
async function connect(){
  if((moving||busy||stopping)&&live)throw Error("Stop motion before switching stations.");
  const address=stationOrigin($('url').value);
  if(live&&address!==base&&query.has('station'))history.replaceState(null,'',location.pathname);
  release();generation++;actionEpoch++;statusEpoch++;
  const version=generation;
  live=false;modelReady=false;session=null;current=null;lastFrame=stamp=0;
  trail.length=0;stopShown=false;poseTime=0;
  stopSnapshot=null;lost=false;verified='';warning=dismissed=errorText='';caps=null;dropTiles();
  $('name').value=defaultModelId;$('protocol').value='codex';$('endpoint').value='';
  $('runs').replaceChildren();$('search').value='';show('historyEmpty',true);
  $('camera').replaceChildren();$('operator').close();
  URL.revokeObjectURL($('image').src);$('image').removeAttribute('src');
  show('monitor',false);show('activity',false);show('noticeBar',false);
  write('profile','Station');write('motion','');write('taskState','');
  clear();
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
      $('connect').close();show('monitor',true);show('agentDetails',false);
      write('profile',profileName(status.profile));write('badge','Read-only');controls();openDialog('telemetry');
      return;
    }
    if(!caps.connected&&!(caps.review_connected&&!caps.ok)){
      disconnect(true);
      return;
    }
    if(typeof caps.simulated!=='boolean'||!caps.cameras.length)throw Error();
    session=(await post('session')).session;
    localStorage.setItem('station',base);
    if(!discoveryPorts.includes(Number(new URL(base).port)))localStorage.setItem('customStation',base);
    $('camera').replaceChildren(...caps.cameras.map(c=>new Option(!c.label||c.label===c.id?c.id:c.label+' · '+c.id,c.id)));
    {
      const preferred=preferredReviewCamera(caps.cameras.map(c=>({...c,...caps.motion_gate?.cameras?.[c.id]})));
      if(preferred)$('camera').value=preferred;
    }
    $('tools').replaceChildren(...caps.tools.map(t=>{
      const p=document.createElement('p');
      p.textContent=t.name+' · '+t.description+' '+Object.entries(t.parameters).map(([k,v])=>parameterName(k,v.unit,t.name)+' '+(v.min!=null?v.min+'…'+v.max:v.type)+' '+(v.unit||'')).join(', ');
      return p;
    }));
    $('actions').replaceChildren(...Array.from($('tools').children,el=>el.cloneNode(true)));
    if(!caps.tools.length)write('actions','No actions available.');
    write('poseProfile',profileName(caps.profile));write('mode',modeLabel());
    write('profile',profileName(caps.profile));write('badge',caps.simulated?'Simulated':'Hardware · Review only');
    show('operatorOpen',!!caps.commissioned);show('binding',false);
    write('gateTitle',caps.commissioned?'Motion blocked':caps.simulated?'Simulation':'Hardware · Review only');$('gate').classList.remove('ready');
    if(caps.commissioned){
      $('primitive').replaceChildren(...caps.tools.map(toolOption),new Option('Reviewed rollout','rollout'));
      $('primitive').onchange();
    }
    pill('robot','Connected',true);$('connect').close();show('work',true);show('agentDetails',true);
    emergency(false);$('stop').disabled=false;live=true;feedback(caps);frame();
  }catch{
    if(version!==generation)return;
    disconnect();
    if(address==='http://127.0.0.1:8120')notice('Browser access blocked or station offline. Run roborun dashboard --t701-read-only and connect to http://127.0.0.1:18130.');
    return;
  }
  const epoch=actionEpoch;
  try{await recent()}catch{if(version===generation)write('runs','Run history unavailable.')}
  if(epoch!==actionEpoch)return;
  const last=localStorage.getItem('run:'+base+':'+caps.profile);
  if(last&&/^[a-f0-9]{32}$/.test(last)){
    try{const run=await api('runs/'+last);if(epoch!==actionEpoch)return;display(run)}catch{if(version!==generation)return;notice('Saved run unavailable on this station.')}
  }
  let m;
  try{m=await api('agent/model')}catch(error){if(version===generation)notice(error);return}
  if(epoch!==actionEpoch)return;
  $('endpoint').value=m.endpoint||'';$('name').value=m.model||defaultModelId;$('protocol').value=m.protocol||'codex';
  savedModel=m.model?JSON.stringify(config()):'';
  verified='';controls();
  shareText();
  if(m.model){
    try{await check()}catch(error){if(version===generation&&epoch===actionEpoch)notice(error)}
  }else pill('model','Offline');
}
$('station').onsubmit=handle(connect);
function parameterName(key,unit,tool){
  if(!tool)return titleCase(key);
  const suffix=unit&&'_'+unit.toLowerCase();
  const lower=key.toLowerCase();
  if(unit&&lower===unit.toLowerCase())key=tool;
  const name=suffix&&lower.endsWith(suffix)?key.slice(0,-suffix.length):key;
  return name.replaceAll('_',' ').replace(/^./,letter=>letter.toUpperCase());
}
function action(r){
  if(!r.proposal)return '';
  const p=r.proposal,params=r.tools?.find(t=>t.name===p.tool)?.parameters||{};
  return p.tool+'('+Object.entries(p.arguments).map(([k,v])=>k+'='+v+(params[k]?.unit?' '+params[k].unit:'')).join(', ')+')';
}
function runLabel(r){
  if(r.validation_error||r.state==='invalid')return 'Invalid';
  return ({done:'Executed',aborted:'Stopped',running:'Executing'})[r.state]||titleCase(r.state||'Review');
}
function resetPreview(){
  for(const id of ['verdict','guards','binding'])show(id,false);
  for(const id of ['preview','deltas','caveat','plan','explanation'])write(id,'');
  $('planDetails').open=false;
}
function verdict(r,ready){
  const plan=r.plan,review=!caps.simulated&&!caps.commissioned;
  const reasons=r.guard_reasons||[];
  const blocked=reasons.length>0||!!plan&&(!plan.executable||!clearForPlan(caps.motion_gate,plan));
  const expired=plan&&plan.expires_at<=Date.now()/1000;
  const allow=plan&&!blocked&&!expired&&caps.commissioned;
  const text=review?'Will not move · Review only':expired?'Proposal expired':blocked?
    'Blocked · '+(reasons.length||1)+' station guard'+(reasons.length>1?'s':''):
    caps.simulated?'Simulation only':ready?'Ready for on-site approval':'Waiting for station checks';
  setDot('verdictDot',ready?'good':review||blocked?'warn':'');
  show('verdict',true);write('verdictText',text);
  show('guards',blocked);
  write('guards',reasons[0]||'Check the station interlocks in Diagnostics.');
  $('guards').title=reasons.join('\n');
  show('approve',!blocked&&!expired);
  show('confirmSite',allow);
  $('approve').classList.toggle('primary',!review);
  write('approve',review?'Record refusal':r.parent_id?'Approve correction':'Approve');
}
const signed=n=>(n<0?'−':'+')+Math.abs(+n.toFixed(1));
function motionInfo(r){
  const p=r?.preview,side=r?.plan?.steps?.[0]?.side||r?.proposal?.tool?.split('_')[0];
  const points=p?.points?.filter(a=>Array.isArray(a)&&a.length>=2&&a.every(Number.isFinite))||[];
  const start=points[0],end=points.at(-1);
  const delta=start?.length===3&&end.length===3?end.map((x,i)=>(x-start[i])*1000):p?.delta_m?.map?.(n=>n*1000);
  const axis=delta?.reduce((best,n,i)=>Math.abs(n)>Math.abs(delta[best])?i:best,0);
  const label=delta?.[axis]?'XYZ'[axis]+' '+signed(delta[axis])+' mm':'';
  const mm=clearance(caps.motion_gate?.joint_diagnostics?.[side]?.geometry);
  const projected=p?.projected_clearance_mm??(mm!=null&&Number.isFinite(delta?.[2])?mm+delta[2]:null);
  return {points,start,end,delta,axis,label,projected,side};
}
function runTitle(r){
  const title=r.instruction?.replace(/\b[a-f0-9]{32,}\b/gi,s=>shortId(s)+'…');
  if(r.validation_error||r.state==='invalid')return title||'Invalid proposal';
  const action=r.proposal,tool=action?.tool;
  if(!tool)return title||runLabel(r);
  if(title&&!/^operator proposal/i.test(title)&&!r.parent_id)return title;
  const entries=Object.entries(action.arguments||{});
  const moves=entries.filter(([k,v])=>/^d[xyz]$/.test(k)&&v).map(([k,v])=>signed(v*1000)+' mm '+k[1].toUpperCase());
  return moves.length?titleCase(tool.split('_')[0])+' tool '+moves.join(' · '):titleCase(tool)+' '+entries.map(([,v])=>v).join(', ');
}
function display(r,propose=false){
  if(critical)return;
  const invalid=r.validation_error||r.state==='invalid';
  if(invalid)r={...r,answer:null,proposal:null,predicted_effect:null,preview:null,feedback:null,outcome:null,plan:null};
  current=r;
  localStorage.setItem('run:'+base+':'+caps.profile,r.id);
  review(r);
  resetPreview();
  const describe=r.mode==='describe';
  pending=!invalid&&!describe&&propose&&r.state==='proposed'?r:null;
  if(pending)stopShown=false;
  drawPose(caps.telemetry||{},caps.motion_gate);
  if(r.state==='failed')write('motion','Failed');
  $('onSite').checked=false;
  const answer=typeof r.answer==='string'?r.answer.trim():'';
  const placeholder=/^(?:explanation[\s.,!]*)*$/i.test(answer);
  const prose=invalid?'Proposal invalid. No action available.':answer&&placeholder?'No substantive explanation provided.':answer;
  const structured=!describe&&!!(r.proposal||r.plan);
  const note=describe&&!invalid?(r.proposal_suppressed||r.proposal?'Read-only scene check · Unsolicited action ignored.':'Read-only scene check · No action available.'):r.state==='answered'?'No action proposed.':'';
  write('activityTitle',pending?runTitle(r):runLabel(r)+' · '+runTitle(r));
  $('activityTitle').title=$('activityTitle').textContent;
  show('unverified',!!answer&&!structured);
  write('answer',structured?'':prose);
  write('preview',structured?action(r).replace(/(\d) (?=[a-z°])/gi,'$1\u00a0'):'');
  const details=[];
  if(structured){
    const p=r.plan,info=motionInfo(r);
    if(p){
      planDuration=Math.max(1,Math.ceil(p.expires_at-Date.now()/1000));
      const id=node('div','Plan '+shortId(p.id)+' · '+(p.executable?'Executable':'Blocked'));
      id.title=p.id;$('plan').append(id);
      if(p.stop_epoch!=null)details.push('Stop epoch '+p.stop_epoch);
      if(p.instance)details.push('Instance '+shortId(p.instance));
      if(p.trajectory_digest){
        const hash=node('div','Trajectory '+shortId(p.trajectory_digest));
        hash.title=p.trajectory_digest;$('plan').append(hash);
      }
      if(p.expected_terminal_pose)details.push('Endpoint '+values(p.expected_terminal_pose));
    }
    show('binding',true);show('deadline',!!p);
    const chips=[];
    info.delta?.forEach((mm,i)=>{if(Math.abs(mm)>.001)chips.push('XYZ'[i]+' '+signed(mm)+' mm')});
    if(Number.isFinite(info.projected))chips.push('Ends '+signed(info.projected)+' mm '+(info.projected>=0?'above table':'relative to table'));
    $('deltas').replaceChildren(...chips.map(text=>node('span',text,'chip')));
    if(info.points.length)details.push(info.points.map(pt=>values(pt)).join(' → ')+' '+(r.preview.unit||'m'));
    if(r.preview?.tool_pos_m)details.push('Tool XYZ · '+values(r.preview.tool_pos_m)+' m');
    if(r.preview?.summary)details.push(r.preview.summary);
    details.push(...(r.guard_reasons||[]));
    $('plan').append(node('div',details.join('\n')));
    write('explanation',[prose?'Unverified model text · '+prose:'',r.predicted_effect?'Model prediction · '+r.predicted_effect:'',r.feedback].filter(Boolean).join('\n'));
    if(!pending&&r.state==='blocked'){
      show('verdict',true);write('verdictText','Motion refused · '+modeLabel());setDot('verdictDot','warn');
    }
  }
  write('caveat',note||(structured&&r.preview?.points?.[0]?.length===3&&/cartesian|lift|tool/i.test(r.proposal?.tool||'')?'Orientation held · IK, path and collisions unverified':''));
  $('runSummary').replaceChildren(node('p',answer?'Unverified model text · '+prose:prose),node('div',details.join('\n'),'mono'));
  const snapshot=r.stop?.task_state??(r.state==='stopped'?stopSnapshot:null);
  write('taskState',[snapshot?'Stop snapshot · '+titleCase(String(snapshot)):'',r.task_state?'Task state · '+titleCase(String(r.task_state)):''].filter(Boolean).join('\n'));
  show('activity',!$('historyDialog').open||propose);
  $('activity').scrollTop=0;
  show('quickReplay',!!r.frames?.before&&!$('replay').hidden);
  show('quickTake',!!r.frames?.before&&!$('take').hidden);
  show('historyEmpty',false);show('runOpen',true);
  for(const el of $('runs').children)el.classList.toggle('selected',el.dataset.id===r.id);
  if(propose&&$('historyDialog').open)$('historyDialog').close();
  show('decision',!!pending);show('result',true);
  write('requested',r.parent_id?'Human correction':r.instruction);
  if(!describe&&r.proposal)$('requested').append(node('span',action(r),'mono'));
  write('measured',[r.parent_id?'Correction':null,runLabel(r),r.state==='aborted'?'No motion requested from this review':r.outcome==='unknown'?'':r.outcome,r.feedback,r.state==='failed'?'Check the station and retry.':null].filter(Boolean).join(' · '));
  controls();
}
$('search').oninput=()=>{
  const query=$('search').value.toLowerCase().trim();
  for(const el of $('runs').children)el.hidden=!el.textContent.toLowerCase().includes(query);
};
function runTime(r){
  const raw=r.created_at??r.timestamp??r.created_s??r.started_at??r.created;
  const d=new Date(typeof raw==='number'&&raw<1e12?raw*1000:raw);
  return Number.isFinite(d.getTime())?d.toLocaleString(undefined,{month:'short',day:'numeric',hour:'numeric',minute:'2-digit',second:'2-digit'}):'';
}
async function recent(){
  const epoch=actionEpoch;
  const {runs}=await api('runs');
  if(epoch!==actionEpoch)return;
  $('runs').replaceChildren(...runs.map(r=>{
    const button=document.createElement('button');
    button.className='history-entry';button.dataset.id=r.id;
    button.classList.toggle('selected',current?.id===r.id);
    const row=node('span','','row'),label=runLabel(r);
    const tone=['Executed','Answered'].includes(label)?'good':['Failed','Invalid','Stopped'].includes(label)?'bad':label==='Blocked'?'warn':'';
    row.append(node('i','','dot '+tone),label,node('time',runTime(r)));
    button.append(row,node('strong',runTitle(r)));
    button.onclick=handle(async()=>{
      if(moving||busy||stopping)return;
      const version=actionEpoch,run=await api('runs/'+r.id);
      if(version!==actionEpoch||moving||busy||stopping)return;
      display(run);$('result').focus();
    });
    return button;
  }));
  $('search').oninput();
  if(!runs.length)write('runs','No runs yet. Ask about the scene to start.');
}
async function ask(instruction,mode='task'){
  if(critical)return;
  const gaps=readinessGaps;
  const epoch=actionEpoch,version=generation;
  if(mode==='task'&&caps?.review_connected&&!caps.ok)throw Error('Waiting for the robot to report in.');
  if(!instruction.trim())throw Error('Enter an instruction.');
  if(!live||!sharing||!modelReady||busy||stopping||moving)return;
  sharingPrompt=false;busy=true;pending=null;resetPreview();
  for(const id of ['decision','binding','unverified','quickTake','quickReplay','runOpen'])show(id,false);
  show('activity',true);write('activityTitle',mode==='describe'?'Scene':'Task');
  write('preview','');controls();write('answer','Waiting for the model…');
  try{
    const result=await post('ask',{instruction,mode,camera:$('camera').value},130000);
    if(epoch!==actionEpoch)return;
    if($('instruction').value.trim()===instruction.trim()){$('instruction').value='';resizeInput()}
    display({...result,instruction:result.instruction||instruction,mode},mode==='task');
    try{await recent()}catch{if(epoch===actionEpoch)write('progress','Run history unavailable.')}
  }catch(error){
    if(epoch!==actionEpoch)return;
    if(mode==='task'&&readinessGaps!==gaps)throw Error('Robot feedback interrupted. Wait for Live, then request a new proposal.');
    write('answer','No current proposal. Check the model and try again.');
    const m=await api('agent/model');
    if(epoch!==actionEpoch)return;
    if(m.status==='unavailable'){
      clear();modelReady=false;verified='';shareText();pill('model','Unavailable');panel('config',true);
      if(m.diagnostic)throw Error(m.diagnostic);
    }
    throw Error('No current proposal. Check the model and try again.');
  }finally{if(version===generation){busy=false;$('consent').checked=sharing;controls()}}
}
function submit(sceneClick=false){
  controls();
  if(!live){$('robot').click();return}
  if(!sharing){sharingPrompt=true;controls();return}
  if(sceneClick||mode==='describe'?$('scene').disabled:$('send').disabled)return;
  const input=$('instruction').value;
  if(!input.trim()){$('instruction').focus();return}
  return ask(input,mode);
}
$('task').onsubmit=handle(()=>submit());
for(const id of ['ask','scene'])$(id).onclick=handle(()=>{
  mode=id==='ask'?'task':'describe';
  $('ask').setAttribute('aria-pressed',String(id==='ask'));
  $('scene').setAttribute('aria-pressed',String(id==='scene'));
  controls();
  $('instruction').placeholder=id==='scene'?'Ask about the scene…':'Tell RoboRun what to do...';
  if($('instruction').value.trim())return submit(id==='scene');
  $('instruction').focus();
});
for(const op of ['approve','reject'])$(op).onclick=handle(async()=>{
  controls();
  if(!pending||moving||busy||stopping||$(op).disabled)return;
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
  const epoch=++actionEpoch,version=generation;
  statusEpoch++;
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
    if((r.state==='failed'||r.state==='blocked')&&!r.validation_error)notice(r.stop?.message||runLabel(r));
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
  }finally{if(version===generation){dispatching=false;busy=false;controls()}}
  try{await recent()}catch{if(epoch===actionEpoch)write('progress','Run history unavailable.')}
});
$('stop').onclick=handle(async()=>{
  if(stopping)return;
  stopping=true;dispatching=false;const epoch=++actionEpoch;
  statusEpoch++;panel('config',false);panel('actions',false);
  clear();write('motion','Stopping');
  let result;
  try{
    result=await api('stop',{});
    if(epoch!==actionEpoch)return;
    stopSnapshot=result.task_state;
    if(result.task_state)write('taskState','Stop snapshot · '+values(result.task_state));
    if(!result.local_aborted&&!result.confirmed)throw Error();
    if(result.confirmed&&current?.task_id)stoppedTask=current.task_id;
    if(result.confirmed){emergency(false);stopShown=true}
    moving=false;
    write('motion',result.local_aborted?'Review only':'Stopped');
    notice(result.message||'Stop confirmed. Renew sharing before asking again.');
    if(!critical&&(result.local_aborted||busy))write('answer',result.message||'Request stopped.');
  }catch{
    write('motion','Stop unconfirmed');
    notice('Use the physical emergency stop immediately.',{critical:true});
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
  const epoch=actionEpoch,status=++statusEpoch;
  polling=true;
  try{
    const previous=pending;
    const s=await api('status',undefined,3000);
    if(version!==generation||epoch!==actionEpoch||status!==statusEpoch)return;
    if(!live){hardwareStatus(s);return}
    if((!s.connected&&!(s.review_connected&&!s.ok))||s.instance!==caps.instance){disconnect(true);return}
    feedback(s);
    if(previous===pending&&pending&&(s.revision!==pending.revision||s.pending_proposal_id!==pending.proposal_id)){
      if(s.review_connected){
        pending=null;show('decision',false);controls();
        notice('Review expired. Wait for Live and request a new preview.');
        return;
      }
      clear();
      if(current?.plan){
        const expired=await api('runs/'+current.id);
        if(epoch!==actionEpoch||expired.id!==current?.id)return;
        display(expired);
      }
      notice('Proposal expired or the robot moved. Sharing was cleared — allow it again to ask.');
    }
    if(activeRun(current)){
      const r=await api('runs/'+current.id);
      if(epoch!==actionEpoch||r.id!==current?.id)return;
      if(!activeRun(r)){
        moving=!!s.moving;
        if(r.stop){clear();notice(r.stop.message)}
        write('motion',moving?'Executing':r.stop?.confirmed?'Stopped':runLabel(r));
        display(r);await recent();
      }else if(r.plan){
        write('measured','Executing · '+(r.phase||'')+' · '+r.task_id+' · '+(r.samples?.length||0)+' measurements');
      }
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
  if(!single&&run.delta){
    write('tracking',Object.entries(run.delta).map(([side,d])=>{
      if(!d?.tool_pos_m&&!d?.joints_rad&&d?.gripper_rad==null)return 'Δ '+titleCase(side)+' · '+values(d);
      return [titleCase(side),d.tool_pos_m?'Δ tool (m) '+values(d.tool_pos_m):'',
        d.joints_rad?'Δ joints (rad) '+values(d.joints_rad):'',
        d.gripper_rad!=null?'Δ gripper (rad) '+d.gripper_rad:''].filter(Boolean).join(' · ');
    }).join('\n'));
  }else if(!single&&run.plan)write('tracking',run.feedback||'Station plan · '+runLabel(run));
  const duplicate=run.frames.before.sha256&&run.frames.before.sha256===run.frames.after?.sha256;
  $('frames').replaceChildren(...Object.entries(run.frames).filter(([name])=>name!=='after'||!duplicate).map(([name,f])=>{
    const figure=document.createElement('figure'),img=new Image(),caption=document.createElement('figcaption');
    img.onerror=()=>{img.hidden=true};img.crossOrigin='anonymous';img.alt=run.camera+' '+name+' motion';img.src=base+f.url;
    caption.textContent=(duplicate&&name==='before'?'Before & after':titleCase(name))+' · '+run.camera;
    caption.title=[f.sha256,f.stamp!=null?f.stamp+' ns':''].filter(Boolean).join(' · ');
    figure.append(img,caption);return figure;
  }));
  show('replay',!!run.frames.during||!run.simulated&&!!run.frames.after);
  show('take',!!run.proposal&&(run.state==='done'||!run.simulated&&['blocked','rejected','aborted','stopped'].includes(run.state))&&caps.tools.length>0&&caps.tools.some(t=>t.name===run.proposal.tool));
  if(run.parent_id&&run.proposal){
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
  [...$('steps').children].forEach((el,i)=>el.classList.toggle('good',!!a[['export','train','eval'][i]]));
  $('scores').replaceChildren();
  if(a.eval){
    const scores=[a.eval.baseline_mse,a.eval.mse];
    if(scores.every(Number.isFinite))scores.forEach((score,i)=>{
      const bar=node('div',(i?'Candidate':'Baseline')+' · '+score);
      bar.style.setProperty('--score',100*score/(Math.max(...scores)||1)+'%');
      $('scores').append(bar);
    });
  }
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
  if(!rows?.length)throw Error('No replay frames were recorded.');
  const slider=$('timeline');
  slider.max=rows.length-1;slider.value=0;
  slider.oninput=()=>{
    const row=rows[slider.value];
    $('recorded').src='data:image/jpeg;base64,'+row.front_jpeg;
    const elapsed=row.sim_time_s-rows[0].sim_time_s;
    const offset=(row.capture_monotonic_ns-rows[0].capture_monotonic_ns)/1e9;
    const timing=row.label?[titleCase(row.label),Number.isFinite(offset)?'+'+offset.toFixed(2)+' s':'']:
      [Number.isFinite(elapsed)?elapsed.toFixed(2)+' s':'',telemetry(row)];
    write('metrics',['Frame '+(1+Number(slider.value))+' of '+rows.length,...timing].filter(Boolean).join(' · '));
  };
  show('player',true);slider.oninput();slider.focus();
});
$('take').onclick=()=>{
  $('correct').dataset.revision=caps.revision;
  const liveCamera=$('camera').value;
  write('correctionSource','Review correction will capture a new '+current.camera+' frame, matching the saved run. '+(liveCamera!==current.camera?'The live view is '+liveCamera+'. Switch to '+current.camera+' to inspect that view first.':'The live view matches.'));
  $('tool').replaceChildren(...caps.tools.map(toolOption));
  $('tool').value=current.proposal.tool;
  if(!$('tool').value)$('tool').selectedIndex=0;
  show('correct',true);$('tool').onchange();$('tool').focus();
};
$('tool').onchange=()=>{
  const tool=caps.tools.find(t=>t.name===$('tool').value);
  $('args').replaceChildren(...Object.entries(tool.parameters).map(([key,p])=>
    inputField(key,p,tool.name===current.proposal.tool?current.proposal.arguments[key]:p.default,tool.name)));
};
$('correct').onsubmit=handle(async()=>{
  if(busy||moving||stopping||waitingForFeedback())return;
  controls();
  if($('reviewCorrection').disabled)return;
  const epoch=actionEpoch,version=generation,original=current;
  const args=Object.fromEntries([...$('args').querySelectorAll('input')].map(i=>[i.dataset.key,argumentValue(i)]));
  busy=true;controls();
  try{
    const run=await api('runs/'+current.id+'/correction',{revision:$('correct').dataset.revision,action:{tool:$('tool').value,arguments:args}});
    if(epoch!==actionEpoch||original!==current)return;
    display(run,true);
  }finally{if(version===generation){busy=false;controls()}}
  $('approve').focus();
});
if(query.has('station')||localStorage.getItem('station'))connect().catch(notice);
else {openDialog('connect');discover()}
controls();
