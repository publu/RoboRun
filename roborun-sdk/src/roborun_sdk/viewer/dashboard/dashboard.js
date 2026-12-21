'use strict';
const $ = id => document.getElementById(id);
const show = (id,visible) => $(id).hidden = !visible;
const write = (id,value) => $(id).textContent = value;
const query = new URLSearchParams(location.search);
const data = ['jpeg','instruction','tools'];
let base, session, caps, pending, current, lastFrame=0, stamp=0, busy=false, moving=false, modelReady=false, live=false;
let contact=null, frameAge=0, stopping=false, dispatching=false, actionEpoch=0;
const terminal=r=>r?.active===false||['done','stopped','failed'].includes(r?.task_state);
const activeRun=r=>r?.state==='executing'||r?.state==='running';
const agentStation=c=>c?.simulated===true||c?.simulated===false&&c.agent_review===true;
const isCodex=()=>$('protocol').value==='codex';
const defaultModelId='gpt-6.3-astra';
let verified='', mode='task', modelChoice='codex', statusEpoch=0;
let stopSnapshot=null,loopComplete=false,checkedChoice='',unavailableChoice='';
const requestFacts=new Map();
function provenance(r){
  const info=requestFacts.get(r.id);
  const model=r.selected_model||r.model?.model||info?.model;
  const seconds=r.elapsed_s??r.latency_s??r.timing?.total_s??(r.latency_ms!=null?r.latency_ms/1000:info?.elapsed);
  const camera=r.camera||info?.camera;
  write('provenance',[model|| (r.parent_id?'Human correction':r.plan?'Operator preview':''),
    Number.isFinite(seconds)?seconds.toFixed(1)+' s':'',
    camera?(model?'1 image, ':'')+titleCase(camera):''].filter(Boolean).join(' · '));
}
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
new ResizeObserver(([e])=>$('stage').style.setProperty('--tiles-h',e.target.offsetHeight+'px')).observe($('tiles'));
new ResizeObserver(([e])=>{
  if(e.contentRect.width)$('poseViz').style.setProperty('--svg-font',10.5*288/e.contentRect.width+'px');
}).observe($('poseViz'));
function anchor(){
  const box=$('model').getBoundingClientRect(),panel=$('config');
  if(innerWidth<=700){
    panel.style.cssText='';
    return;
  }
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
window.visualViewport?.addEventListener('resize',resizeInput);
$('caption').onclick=()=>{if(!modelReady){$('model').click();return}sharingPrompt=true;controls();$('consent').focus()};
$('retryStop').onclick=$('composerStop').onclick=()=>$('stop').click();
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
  if(id==='config'){if(open)anchor();updateSharing()}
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
  if(id==='operator')$('operatorReview').append($('activityBody'));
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
  $('activityLinks').before($('activityBody'));
};
$('operatorOpen').onclick=()=>openDialog('operator');
$('telemetryOpen').onclick=$('details').onclick=$('diagnostics').onclick=()=>openDialog('telemetry');
$('runOpen').onclick=()=>{if(current)historyRun(current);openDialog('historyDialog')};
$('historyOpen').onclick=()=>openDialog('historyDialog');
$('quickReplay').onclick=()=>{historyRun(current);openDialog('historyDialog');$('replay').click()};
$('quickTake').onclick=()=>{historyRun(current);openDialog('historyDialog');$('take').click()};
$('poseOpen').onclick=$('poseClose').onclick=()=>{
  poseVisible($('pose').hidden);renderNotice();
};
$('fit').onclick=()=>{
  const fill=$('image').classList.toggle('fill');
  $('fit').setAttribute('aria-label',fill?'Fit view':'Fill view');$('fit').setAttribute('aria-pressed',String(fill));
};
$('actionsOpen').onclick=()=>panel('actions',$('actions').hidden);
document.addEventListener('click',event=>{
  if(!event.target.closest('#config,#model,#configure,#caption'))panel('config',false);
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
    $('activity').style.setProperty('--time',Math.min(100,100*left/planDuration)+'%');
    write('deadline',state==='armed'?left+' s remaining':state==='proposed'?'Closed':titleCase(state));
  }
  if(moving||dispatching||stopping||critical)show('noticeBar',false);
  const phase=stopping?'Stopping':dispatching?'Dispatching':moving?'Executing':'';
  const uncertain=critical||lost;
  if(uncertain)write('motion','Stop unconfirmed');
  else if(phase)write('motion',phase+'…');
  else if(stopShown)write('motion','Stopped');
  else if($('motion').textContent==='Stopped')write('motion','');
  $('operatorReview').style.setProperty('--time',$('activity').style.getPropertyValue('--time'));
  write('operatorPhase',uncertain?'Stop not confirmed':phase?phase+'…':'');
  $('phase').dataset.state=$('motion').textContent.toLowerCase();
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
let attending=false,stoppedTask=null,attendanceEnded=null;
function observeTask(status,run){
  if(run?.task_id&&terminal(status)&&(!status.task_id||status.task_id===run.task_id))attendanceEnded=run.task_id;
}
setInterval(async()=>{
  if(!live||!caps?.commissioned||!activeRun(current)||terminal(current)||!current.task_id||current.task_id===attendanceEnded||current.task_id===stoppedTask||document.hidden||attending||stopping)return;
  attending=true;
  const version=generation,run=current;
  try{
    const result=await post('attend',{task_id:run.task_id},600);
    if(version===generation&&run===current)observeTask(result,run);
  }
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
  if(field.type==='number'){
    const stepper=node('span','','stepper'),increment=field.step==='any'?1:Number(field.step);
    const step=by=>{
      const button=node('button',by<0?'−':'+');button.type='button';
      button.setAttribute('aria-label',(by<0?'Decrease ':'Increase ')+key+' by '+increment+' '+unit);
      button.onclick=()=>field.value=Math.min(field.max===''?Infinity:+field.max,Math.max(field.min===''?-Infinity:+field.min,(+field.value||0)+by*increment));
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
  $('station').querySelector('button').classList.add('primary');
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
      const label=node('strong',name);
      button.append(node('i','','dot '+(online?'good':'')),label);
      if(!name.endsWith(':'+port))button.append(node('span',':'+port));
      if(online){
        const chip=node('span',c.simulated?'Simulated':c.commissioned?'Commissioned':'Review only','chip');
        chip.dataset.mode=c.simulated?'sim':c.commissioned?'commissioned':'review';
        button.append(chip);
      }
      button.append(node('span',online?'Connect':'Retry','connect-pill'));
      button.onclick=handle(async()=>{$('url').value=address;await connect()});
      stations.set(port,{button,online,address,label,name,sim:!!c?.simulated,alias:c?.station_name||c?.world});
      const entries=discoveryPorts.map(p=>stations.get(p)).filter(Boolean);
      const up=entries.filter(e=>e.online).sort((a,b)=>a.sim-b.sim),down=entries.filter(e=>!e.online);
      const rows=[],names=new Set();
      for(const [i,e] of up.entries()){
        if(!i||e.sim!==up[i-1].sim)rows.push(node('small',e.sim?'Simulations':'Robots'));
        let label=e.name,n=1;
        if(names.has(label)&&typeof e.alias==='string')label+=' · '+e.alias;
        while(names.has(label))label=e.name+' · '+(++n);
        names.add(label);e.label.textContent=label;
        e.button.classList.toggle('primary',i===0);
        rows.push(e.button);
      }
      $('station').querySelector('button').classList.toggle('primary',!up.length);
      $('stations').replaceChildren(...rows);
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
  if(!response.ok){
    const {error_code,readiness_reason,validation_error,diagnostic}=result;
    throw Object.assign(Error(result.error||'Request failed.'),{error_code,readiness_reason,validation_error,diagnostic});
  }
  contact=new Date();
  return result;
}
const post=(name,b={},timeout)=>api('agent/'+name,b,timeout);
function renderNotice(){
  const covered=!$('activity').hidden&&$('activity').hasAttribute('data-blocked');
  const relevant=waitingForFeedback()||$('pose').hidden||warning.includes('Motion blocked');
  const showWarning=live&&!covered&&relevant&&!critical&&!moving&&!stopping&&warning&&warning!==dismissed;
  show('noticeBar',showWarning);
  write('notice',showWarning?warning:'');
  show('dismiss',!waitingForFeedback());
}
function emergency(enabled){
  critical=enabled;
  show('retryStop',enabled);
  $('pose').toggleAttribute('data-critical',enabled);
  for(const id of ['stop','pose','phase'])$(id).classList.toggle('unconfirmed',enabled);
  $('activity').classList.toggle('critical',enabled);
  $('activity').setAttribute('role',enabled?'alert':'status');
  $('answer').setAttribute('aria-live',enabled?'off':'polite');
  if(!enabled){
    stopFailure='';
    for(const el of document.querySelectorAll('.dialog-message.critical')){
      el.hidden=true;el.classList.remove('critical');el.setAttribute('role','status');
    }
  }
}
function notice(error,options={}){
  if(options.critical){
    if(critical&&stopFailure===String(error)){controls();return}
    stopFailure=String(error);resetPreview();
    emergency(true);
    panel('config',false);poseVisible(!compact.matches&& !$('pose').hidden);
    show('activity',true);show('activityClose',false);
    write('activityTitle','Stop not confirmed');
    write('answer',stopFailure);
    write('motion','Stop unconfirmed');
    write('stopText','Retry Stop');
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
    if(ok&&verified)write('modelName',verified);
    $('modelName').classList.toggle('hint',!ok);
    state=({Unchecked:'Model not checked yet','Not checked':'Model not checked yet',Unsaved:'Unsaved changes',
      Unavailable:isCodex()?'Model unavailable — check Codex sign-in on the station':'Model unavailable'})[state]||state;
    $('model').title=state;
    if(!errorText)write('modelStatus',ok?'':state);
  }
}
function updateSharing(){
  const visible=live&&sharingPrompt&&modelReady&&!sharing&&$('config').hidden&&!moving&&!stopping&&!critical;
  if($('shareBar').hidden===!!visible){show('shareBar',visible);resizeInput()}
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

  modelChoice=choice();
  for(const [id,key] of [['astraModel','codex'],['localModel','local'],['httpModel','http']]){
    const family={codex:'codex',local:'offline',http:'byo'}[key];
    const spec=caps?.compatible_models?.find(m=>m.family===family);
    $(id).disabled=locked||!!caps?.compatible_models?.length&&!spec;
    if(modelChoice===key)$('saveModel').disabled=$(id).disabled;
    const status=caps?.compatible_models?.length&&!spec?'Not compatible with this robot':checkedChoice===key&&modelReady?'Verified':unavailableChoice===key?'Unavailable':'Not checked';
    const tags=spec?[(spec.cameras||[]).length+' camera'+(spec.cameras?.length===1?'':'s'),(spec.modes||[]).map(titleCase).join(' · '),(spec.actions||[]).length+' tool'+(spec.actions?.length===1?'':'s')]:[];
    const signature=JSON.stringify([status,...tags]);
    if($(id).dataset.status!==signature){
      $(id).dataset.status=signature;
      $(id).querySelector('.compat')?.remove();
      const meta=node('span','','compat'),state=node('b',status);
      state.prepend(node('i','','dot '+(status==='Verified'?'good':status==='Unavailable'?'warn':'')));
      meta.append(state,...tags.filter(Boolean).map(t=>node('span',t)));
      $(id).append(meta);
    }
    $(id).setAttribute('aria-pressed',String(modelChoice===key));
  }
  $('endpoint').disabled=isCodex()||locked;
  $('endpoint').required=!isCodex();
  for(const id of ['protocolField','urlField','httpNote'])show(id,modelChoice==='http');
  show('codexNote',isCodex());
  $('consent').disabled=$('modelConsent').disabled=locked||!modelReady||!live;
  $('modelConsent').checked=$('consent').checked;
  show('modelShare',live&&modelReady);show('checkHint',!live||!modelReady);
  updateSharing();renderNotice();
  show('activityClose',!locked&&!pending);
  const dirty=JSON.stringify(config())!==savedModel;
  $('saveModel').classList.toggle('primary',dirty);write('saveModel',dirty?'Save & check':'Re-check');
  poseStatus();
  $('stop').disabled=!live;
  for(const button of document.querySelectorAll('.stop-button')){
    button.disabled=!live;button.classList.toggle('stopping',stopping);
    if(button!==$('stop'))button.lastChild.textContent=critical?'Retry Stop':stopping?'Stopping…':'Stop';
  }
  write('stopText',critical?'Retry Stop':stopping?'Stopping…':'Stop');
  $('telemetryOpen').disabled=!live&&$('monitor').hidden;
  $('historyOpen').disabled=!live;
  show('operatorOpen',live&&caps?.commissioned);
  const age=lastFrame?(elapsed/1000).toFixed(1)+' s':'unavailable';
  const state=lost?'Connection lost':live?(fresh?'Live':'Stale'):($('monitor').hidden?'Offline':'Read-only');
  write('fresh',contact?state+' · Frame age '+age+' · Last contact '+Math.max(0,Math.floor((Date.now()-contact)/1000))+' s ago':'');
  show('image',fresh);show('empty',!fresh);
  write('empty',lost?'Connection lost'+(lastFrame?' · Last frame '+Math.floor(elapsed/1000)+' s ago':''):live?(failed?'Camera offline':'Waiting for a verified frame…'):$('monitor').hidden?'Connect a station to see its cameras':'Read-only · Open Diagnostics for status');
  setDot('feedDot',fresh?'good':'warn');
  write('cameraName',$('camera').value);
  write('feed-age',lost?'Connection lost':fresh?'Live · '+age:failed?'Offline':'Waiting');
  const reviewing=caps?.commissioned&&pending;
  const prompt=live&&!sharing&&!critical&&!moving&&!stopping&&!reviewing;
  $('caption').disabled=!prompt;
  write('caption',critical?'Esc retries Stop':moving||stopping?'Esc stops':reviewing?'Review the proposal above':
    !modelReady?'Check the model to start':!sharing?'Allow sharing with '+verified+' to start':'Enter to send · Esc stops');
  show('firstLoop',live&&!locked&&!loopComplete&&!pending&&$('activity').hidden&&$('shareBar').hidden);
  [...$('firstLoop').children].forEach((el,i)=>el.classList.toggle('active',i===(!modelReady?0:!sharing?1:2)));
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
  const source=caps.measurement_source==='fixture'?'Simulated owner':caps.simulated?'Simulation':'Real robot';
  const destination=isCodex()?'OpenAI via signed-in Codex app-server':(choice()==='local'?'Local on this computer · ':'BYO endpoint · ')+$('endpoint').value;
  describe('Share with '+verified+' · '+destination,
    source+' · One camera image from '+titleCase($('camera').value)+' per request, with camera ID and provenance.',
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
    if(modelReady){verified=m.selected_model||m.model;checkedChoice=choice();unavailableChoice=''}
    else unavailableChoice=choice();
    if(!modelReady)notice(m.diagnostic||(isCodex()?'Check Codex sign-in and model access.':'Check the model ID and inference URL.'));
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
  if(!live||moving||busy||stopping||lost||critical||$('saveModel').disabled)return;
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
    const offline=lost||c.state==='failed';
    if(c.width&&c.height)entry.tile.style.setProperty('--cam-ar',c.width+'/'+c.height);
    entry.img.onload=()=>entry.tile.style.setProperty('--cam-ar',entry.img.naturalWidth+'/'+entry.img.naturalHeight);
    entry.tile.querySelector('.tile-label').textContent=titleCase(c.id)+(lost?' · Connection lost':offline?' · Offline':'');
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
const distance=mm=>mm==null?'—':(+mm.toFixed(1)<0?'−':'+')+Math.abs(mm).toFixed(1)+' mm';
const values=v=>Array.isArray(v)?v.map(n=>Number.isFinite(n)?+n.toFixed(3):n).join(', '):typeof v==='object'&&v?Object.entries(v).map(([k,n])=>k+' '+values(n)).join(' · '):String(v);
function snapScale(limit){
  const unit=10**Math.floor(Math.log10(limit));
  return [5,2,1].find(v=>v*unit<=limit)*unit;
}
// A common origin and a single pixels-per-metre conversion for both axes.
function projection(points,left,top,width,height){
  const range=i=>{
    const values=points.map(p=>p[i]);
    return [Math.min(...values),Math.max(...values)];
  };
  const [x0,x1]=range(0),[y0,y1]=range(1);
  const scale=snapScale(Math.min(width/Math.max(.1,x1-x0),height/Math.max(.1,y1-y0)));
  return ([x,y])=>[left+width/2+(x-(x0+x1)/2)*scale,top+height/2-(y-(y0+y1)/2)*scale];
}
function drawPose(t,gate){
  const run=pending||(moving?current:null);
  const {points,start,end,delta,label,projected,side,cm,deg}=motionInfo(run);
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
  if(base){
    const {x,y,yaw}=base;
    if(![x,y,yaw].every(Number.isFinite))return;
    use('roverGrid');
    trail.push([x,y]);if(trail.length>60)trail.shift();
    // Only world coordinates participate in fitting. Wheel targets cannot change the zoom.
    const bounds=i=>{
      const a=[...trail,...points].map(p=>p[i]);
      return [Math.min(...a),Math.max(...a)];
    };
    const [l,r]=bounds(0),[b,h]=bounds(1);
    const scale=snapScale(Math.min(288/Math.max(2,r-l+1),150/Math.max(2,h-b+1)));
    const project=([a,c])=>[144+(a-(l+r)/2)*scale,75-(c-(h+b)/2)*scale];
    const origin=project([x,y]);
    const at=(angle,d)=>[origin[0]+d*Math.cos(angle),origin[1]-d*Math.sin(angle)];
    line(trail.map(project));
    use('roverMark',0,0,{transform:'translate('+origin+') rotate('+(-yaw*180/Math.PI)+')'});
    if(points.length>1)vector(points.map(project));
    else if(Number.isFinite(cm)){
      line([origin,at(yaw,scale*cm/100)],purple,{class:'route forward'});
    }else if(Number.isFinite(deg)){
      line(Array.from({length:33},(_,i)=>at(yaw+i*deg*Math.PI/5760,18)),purple,{class:'route turn'});
    }
    line([[10,141],[10+scale,141]],white,{class:'metre'});
    text(21,136,'1 m');
    return;
  }
  const endpoint=run?.plan?.expected_terminal_pose;
  const xyz=p=>Array.isArray(p)&&p.length===3&&p.every(Number.isFinite);
  const bodies=(arms?['right','left']:['left']).map(key=>{
    const a=arms?.[key],g=a?.geometry;
    const chain=t.link_points_m?.[key];
    const links=chain?.length===4&&chain.every(xyz)?chain:[];
    const target=!arms||key===(endpoint?.side||side);
    const pos=[links[3],t[key]?.tool_pos_m,tools?.[key],target&&tools,target&&start].find(xyz);
    const ghost=target?[endpoint?.tool_xyz_m,end].find(xyz):null;
    return {key,a,g,links,pos,ghost,target,mm:arms?clearance(g):pos?.[2]*1000};
  });
  const reference=bodies.find(v=>v.pos&&Number.isFinite(v.mm));
  const table=t.table_z_m??(reference?reference.pos[2]-reference.mm/1000:0);
  for(const v of bodies){
    v.point=v.pos||[0,v.key==='right'?-.15:.15,table+(v.mm||0)/1000];
  }
  const all=bodies.flatMap(v=>[...v.links,v.point,...(v.ghost?[v.ghost]:[])]);
  const horizontal=p=>p[arms?1:0],front=p=>[horizontal(p),p[2]],top=p=>[-p[1],p[0]];
  const width=arms?176:288;
  const loupe=!!label&&bodies.some(v=>v.target&&v.ghost);
  const bounds=all.map(front);
  bounds.push([bounds[0][0],table],[bounds[0][0],table-.035]);
  const elevation=projection(bounds,42,30,width-84-(!arms&&loupe?74:0),98);
  const planView=projection([...all.map(top),[0,0]],194,loupe?89:30,84,loupe?49:106);
  const project=p=>elevation(front(p)),overhead=p=>planView(top(p));
  const tableY=elevation([0,table])[1],limit=elevation([0,table-.035])[1];
  function plate(x,w,name){
    add('rect',{x,width:w,height:150,rx:9,fill:'#ffffff06',stroke:'#ffffff14'});
    add('rect',{x:x+3,y:3,width:46,height:17,rx:5,fill:'#262626cc'});
    text(x+26,15,name);
  }
  plate(0,width,arms?'FRONT':'SIDE');
  add('rect',{y:tableY,width,height:150-tableY,fill:'url(#hatch)'});
  add('path',{d:'M0 '+tableY+'h'+width,stroke:'#ffffff50'});
  if(arms){
    plate(184,104,'PLAN');
    add('path',{d:'M0 '+limit+'h176',stroke:amber,'stroke-dasharray':'3 3',opacity:.65});
    text(88,146,'−35 mm');
    const [u,v]=planView([0,0]);
    add('rect',{x:u-7,y:v-4,width:14,height:8,rx:3,fill:'#ffffff38'});
    if(bodies.every(v=>v.links.length))line(bodies.map(v=>project(v.links[0])));
  }
  const labels=[];
  for(const {key,a,g,links,point,pos,mm,target,ghost} of bodies){
    const [x,y]=project(point),color=mm<0?amber:white;
    if(links.length){
      for(const view of arms?[project,overhead]:[project]){
        const nodes=links.map(view);
        line(nodes,white,{'stroke-width':2.25,class:'bone'});
        nodes.forEach((p,i)=>{
          circle(p,2.5,white,'#19191b');
          if(a?.checks?.[[1,3,6][i]]?.command_ok===false)circle(p,5,amber);
        });
        const [u,v]=nodes[3],spread=t.gripper_rad?.[key]??t[key]?.gripper_rad;
        if(Number.isFinite(spread))line([[u-spread*2,v+5],[u,v],[u+spread*2,v+5]],white);
      }
    }else{
      line([[x,y],[x,tableY]],color);
      use('diamond',x,y,{stroke:color,fill:waitingForFeedback()||!Number.isFinite(mm)||arms&&g?.state!=='measured'?'none':color});
      if(arms&&pos)circle(overhead(pos));
      else if(arms)text(key==='right'?204:268,113,key[0].toUpperCase());
    }
    if(arms&&Number.isFinite(mm)){
      const right=key==='right'||!arms;
      const xs=all.map(p=>project(p)[0]);
      const edge=right?Math.min(...xs):Math.max(...xs);
      const u=right?Math.min(x-9,edge-8):Math.max(x+9,edge+8);
      labels.push(()=>add('text',{class:'clearance',x:Math.max(32,Math.min(width-32,u)),y:Math.max(31,Math.min(134,y+3)),
        'text-anchor':right?'end':'start',fill:color},signed(Math.round(mm))));
    }
    if(!arms)['pad_a','pad_b'].forEach((pad,i)=>{
      const f=t.force_n?.[pad],u=x+(i?18:-18);
      if(Number.isFinite(f)){
        const height=1.4*Math.max(0,Math.min(f,10));
        add('rect',{x:u,y:y-height,width:3,height,fill:'#7bdd98'});
        text(u,Math.min(145,y+17),f.toFixed(1));
      }
    });
    if(!target||!ghost)continue;
    const tone=projected<0?amber:purple;
    const [gx,gy]=project(ghost);
    if(pos&&label&&Math.hypot(gx-x,gy-y)>.1)vector([[x,y],[gx,gy]],tone);
    use('diamond',gx,gy,{class:'endpoint',stroke:tone,fill:'none','stroke-dasharray':'2 2'});
    if(arms){
      if(pos&&label&&Math.hypot(delta[0],delta[1])>.1)vector([overhead(pos),overhead(ghost)],tone);
      else circle(overhead(ghost),4,tone);
    }
    if(!caps.simulated&&(!caps.commissioned||run.guard_reasons?.length||run.plan&&!run.plan.executable))line([[x-3,y],[x+3,y]],amber);
    if(loupe){
      const u=236;
      add('path',{d:'M'+x+' '+y+' L'+(u-42)+' 51',class:'leader',stroke:'#ffffff30','stroke-width':.75,'stroke-dasharray':'1 3',fill:'none'});
      add('rect',{class:'loupe',x:u-42,y:22,width:84,height:56,rx:9,fill:'#1b1b1b',stroke:'#c3a9e566'});
      text(u,36,label).setAttribute('fill',tone);
      let dx=delta[arms?1:0],dy=-delta[2];
      if(!dx&&!dy)dy=-delta[arms?0:1];
      const factor=13/Math.hypot(dx,dy);
      const mm=snapScale(20/factor);
      line([[u-35,70],[u-35+mm*factor,70]],white);
      text(u+18,73,+mm.toPrecision(2)+' mm');
      vector([[u-dx*factor,53-dy*factor],[u+dx*factor,53+dy*factor]],tone);
    }
  }
  labels.forEach(draw=>draw());
}
function poseStatus(){
  const age=(performance.now()-poseTime)/1000;
  $('pose').toggleAttribute('data-lost',lost);
  $('poseViz').toggleAttribute('data-stale',age>1);
  show('noPose',lost);
  if(lost)$('drawing').replaceChildren();
  show('lastKnown',lost);
  write('lastKnown','Last known · '+Math.floor(age)+' s ago');
  write('poseState',lost?'Connection lost':waitingForFeedback()?'Waiting':age>1?'Stale '+age.toFixed(1)+' s':'Live');
}
const fixed=(n,d)=>(Number(n.toFixed(d))||0).toFixed(d);
const withoutSide=s=>String(s).replace(/^(left|right)(?:\s*[:·])?\s+/i,'');
function reasonText(s){
  return titleCase(withoutSide(s).replace(/\bJ(\d+)\b/gi,'Joint $1')
    .replace(/[-−]?\d+(?:\.\d+)?\s*mm\b/gi,n=>{
      const mm=parseFloat(n.replace('−','-'));
      return mm===-35?'−35 mm':distance(mm).replace(/^\+/,'');
    }));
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
      const detail=node('span',reasonText(reason),'arm-reason warn');detail.title=reason;row.append(detail);
    }
    const header=node('div','','arm-summary');
    const verdict=node('strong',titleCase(side)+' · '+(fault?'Needs review':'Checks pass'),tone);
    verdict.prepend(node('i','','dot '+tone));
    header.append(verdict,node('span',distance(mm)+(mm< -35?' · below the −35 mm limit':''),'mono'),node('span',can));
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
    if(t.base)add('Base','x '+fixed(t.base.x,2)+' m · y '+fixed(t.base.y,2)+' m · '+Math.round(t.base.yaw*180/Math.PI)+'°');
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
    titleCase(c.id),titleCase(c.state||'Available'),[Number.isFinite(c.age_s)?c.age_s.toFixed(1)+' s':'',Number.isFinite(c.fps)?c.fps.toFixed(1)+' fps':''].filter(Boolean).join(' · ')||'—',
    [c.width&&c.height?c.width+' × '+c.height:'',c.calibration?titleCase(values(c.calibration)):'—'].filter(Boolean).join(' · ')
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
    const group=(label,list)=>{
      const unique=list?.filter(s=>!redundant(s));
      if(unique?.length)reasons.push(label+' · '+unique.join(' · '));
    };
    const redundant=s=>/clearance.*mm/i.test(s)&&arms.some(([side,r])=>
      s.toLowerCase().includes(side)&&clearance(r.geometry)!=null);
    group('Station veto',gate.operator_guards);
    group('Global',gate.global_interlocks?.filter(reason=>!gate.operator_guards?.includes(reason)));
    for(const [side,list] of Object.entries(gate.arm_interlocks||{}))
      group(titleCase(side),list.filter(s=>!redundant(side+' '+s)).map(reasonText));
    if(!gate.arm_interlocks&&!reasons.length)group('Interlocks',gate.interlocks?.filter(s=>!redundant(s)));
    show('gateTitle',!arms.length&&!!caps.commissioned);
    group('Advisories',advisory);
    write('reasons',reasons.join('\n')||(moving?'Supervise the active task.':pending?'Review the exact plan.':'Request a fresh station preview.'));
    $('geometry').replaceChildren(...arms.filter(([side,r])=>{
      const detail=r.geometry?.detail;
      return detail&&!redundant(side+' '+detail)&&!gate.arm_interlocks?.[side]?.some(reason=>withoutSide(reason)===withoutSide(detail))&&
        !reasons.some(text=>text.includes(detail));
    }).map(([side,r])=>node('div',titleCase(side)+' · '+withoutSide(r.geometry.detail),r.geometry.state!=='measured'?'warn':'')));
    $('diagnosis').replaceChildren(...arms.map(([side,r])=>{
      const section=node('div',titleCase(side)+(r.detail&&!redundant(side+' '+r.detail)?' · '+r.detail:''));
      const joints=node('div','','joints mono');
      for(const j of r.checks||[]){
        const cell=node('span','J'+j.joint+'\n'+fixed(j.encoder_rad,5),j.command_ok?'':'warn');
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
    lines.push('Odometry '+Object.entries(t.base).map(([k,v])=>k+' '+fixed(v,3)+(k==='yaw'?' rad':' m')).join('  '));
  if(caps.sensors.includes('joint_tracking')&&t.tracking_error)
    lines.push('Joint error '+t.tracking_error.map(v=>fixed(v,3)).join(' / '));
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
    lost=true;renderCameras();modelReady=false;verified='';shareText();
    clear();pill('robot','Connection lost');write('motion','Unknown');
    setDot('healthDot','warn');
    notice('Station unreachable. Use the physical emergency stop immediately.',{critical:true});
    return;
  }
  if(!critical)show('activity',false);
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
  trail.length=0;attendanceEnded=stoppedTask=null;stopShown=false;poseTime=0;
  checkedChoice=unavailableChoice='';requestFacts.clear();clearHistory();write('modelName','Choose model');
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
      p.append(node('span',t.name,'mono'),node('span',(t.description||titleCase(t.name))+' '+Object.entries(t.parameters||{}).map(([k,v])=>parameterName(k,v.unit,t.name)+' '+(v.min!=null?v.min+'…'+v.max:v.type)+' '+(v.unit||'')).join(', ')));
      return p;
    }));
    $('actions').replaceChildren(...caps.tools.map(t=>{
      const row=node('p'),ranges=new Set();
      for(const [k,p] of Object.entries(t.parameters||{})){
        if(p.min==null||p.max==null)continue;
        const scale=p.unit==='m'?1000:p.unit==='rad'?180/Math.PI:1;
        const unit=({m:'mm',rad:'°'})[p.unit]||p.unit||'';
        const fmt=v=>String(+fixed(v*scale,2)).replace('-','−');
        const range=p.min===-p.max?'±'+fmt(p.max):fmt(p.min)+'…'+fmt(p.max);
        ranges.add((/^d[xyz]$/.test(k)?range+' '+unit+' per axis':parameterName(k,p.unit,t.name)+' '+range+' '+unit));
      }
      const move=t.name.match(/^(left|right)_move_cartesian$/);
      const title=move?'Move '+move[1]+' tool':t.description||titleCase(t.name);
      row.append(node('span',t.name,'mono'),node('span',[title,...ranges].join(' · ')));
      return row;
    }));
    if(!caps.tools.length)write('actions','No tools available.');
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
  }else pill('model','Not checked');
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
  const p=r.proposal,params=(r.tools||caps.tools)?.find(t=>t.name===p.tool)?.parameters||{};
  return p.tool+'('+Object.entries(p.arguments||{}).map(([k,v])=>{
    const unit=params[k]?.unit||(/^(mm|cm|deg|rad)$/.test(k)?k:'');
    return k+'='+values(v)+(unit&&unit!==k?' '+unit:'');
  }).join(', ')+')';
}
function runLabel(r){
  if(invalidRun(r))return 'Invalid';
  return ({done:'Executed',aborted:'Stopped',running:'Executing'})[r.state]||titleCase(r.state||'Review');
}
function resetPreview(){
  for(const id of ['verdict','guards','binding'])show(id,false);
  for(const id of ['preview','deltas','caveat','plan','explanation'])write(id,'');
  $('planDetails').open=false;
  $('answer').classList.remove('mono');
  $('activity').removeAttribute('data-blocked');
  $('activityTitle').removeAttribute('title');
  write('provenance','');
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
  $('activity').toggleAttribute('data-blocked',blocked);
  show('deadline',!!plan&&!blocked&&!expired);
  const target=plan?.expected_terminal_pose?.side||motionInfo(r).side;
  const key=JSON.stringify([target,...reasons]);
  if($('guards').dataset.key!==key){
    $('guards').dataset.key=key;
    const list=reasons.map(raw=>{
      const side=raw.match(/^(left|right)\b/i)?.[0].toLowerCase();
      return {text:(side?titleCase(side)+' · ':'')+reasonText(raw),priority:side===target?0:1};
    }).sort((a,b)=>a.priority-b.priority).map(r=>node('div',r.text));
    if(!list.length)list.push(node('div','Check the station interlocks in Diagnostics.'));
    $('guards').replaceChildren(...list.slice(0,4));
    if(list.length>4){
      const more=node('details');more.append(node('summary','+'+(list.length-4)+' more'),...list.slice(4));
      $('guards').append(more);
    }
  }
  show('approve',!blocked&&!expired);
  show('confirmSite',allow);
  $('approve').classList.toggle('primary',!review);
  write('approve',review?'Record refusal':r.parent_id?'Approve correction':'Approve');
}
const signed=n=>(+n.toFixed(1)<0?'−':'+')+Math.abs(+n.toFixed(1));
function motionInfo(r){
  const p=r?.preview,side=r?.plan?.steps?.[0]?.side||r?.proposal?.tool?.split('_')[0];
  const metric=(p?.unit||'m')==='m';
  const points=metric&&Array.isArray(p?.points)?p.points.filter(a=>Array.isArray(a)&&a.length>=2&&a.every(Number.isFinite)):[];
  const start=points[0],end=points.at(-1);
  const delta=!metric?null:start?.length===3&&end.length===3?end.map((x,i)=>(x-start[i])*1000):p?.delta_m?.map?.(n=>n*1000);
  const axis=delta?.reduce((best,n,i)=>Math.abs(n)>Math.abs(delta[best])?i:best,0);
  const label=delta?.[axis]?'XYZ'[axis]+' '+signed(delta[axis])+' mm':'';
  const mm=clearance(caps.motion_gate?.joint_diagnostics?.[side]?.geometry);
  const projected=p?.projected_clearance_mm??(mm!=null&&Number.isFinite(delta?.[2])?mm+delta[2]:null);
  const action=r?.proposal;
  const cm=action?.tool==='forward'?action.arguments?.cm:null;
  const deg=action?.tool==='turn'?action.arguments?.deg:null;
  return {points,start,end,delta,axis,label,projected,side,cm,deg};
}
function rollout(r){
  const p=r.plan,end=p?.expected_terminal_pose;
  if(!p?.rollout_id)return;
  const count=p.step_count??p.steps?.length;
  const label=count!=null?count+' step'+(count===1?'':'s'):'Endpoint';
  const arm=end?.side||p.steps?.[0]?.side;
  const name=arm?titleCase(arm):'Robot';
  const duration=p.duration_s??end?.t_s;
  return {title:'Rollout · '+name+(arm?' arm':'')+' · '+label,chips:[
    end?.tool_xyz_m?name+' tool → '+end.tool_xyz_m.map(v=>fixed(v,2)).join(', ')+' m':'',
    Number.isFinite(end?.gripper_rad)?'Gripper '+fixed(end.gripper_rad,1)+' rad':'',
    label+(Number.isFinite(duration)?' · '+duration+' s':'')].filter(Boolean)};
}
function measuredChips(r){
  const result=[],a=r.before,b=r.measured;
  const moved=(n,unit,axis='',goal)=>{
    if(!Number.isFinite(n)||!+n.toFixed(1))return;
    const actual=(n<0?'−':'+')+Math.abs(n).toFixed(1);
    const stopped=r.state==='stopped'&&Number.isFinite(goal)&&goal!==0;
    result.push((stopped?'Stopped at ':'Moved ')+actual+(stopped?' of '+ +goal.toFixed(1):'')+unit+(axis?' '+axis:''));
  };
  const args=r.proposal?.arguments||{};
  const outcome=typeof r.outcome==='object'?r.outcome:null;
  if(Array.isArray(outcome?.delta_mm)){
    outcome.delta_mm.forEach((mm,i)=>moved(mm,' mm','XYZ'[i],args['d'+'xyz'[i]]*1000||(i===2?args.mm:null)));
    if(result.length)return result;
  }
  function tool(d,side=''){
    d?.forEach((n,i)=>moved(n*1000,' mm',side+'XYZ'[i],args['d'+'xyz'[i]]*1000||(i===2?args.mm:null)));
  }
  for(const side of ['right','left']){
    const d=r.delta?.[side];
    tool(d?.tool_pos_m,side===r.proposal?.tool?.split('_')[0]?'':titleCase(side)+' ');
    moved(d?.gripper_rad*180/Math.PI,'°',titleCase(side)+' gripper');
  }
  if(!result.length&&Array.isArray(a?.tool_pos_m)&&Array.isArray(b?.tool_pos_m))
    tool(b.tool_pos_m.map((v,i)=>v-a.tool_pos_m[i]));
  if(a?.base&&b?.base){
    const delta=b.base.yaw-a.base.yaw;
    moved(Math.hypot(b.base.x-a.base.x,b.base.y-a.base.y)*1000,' mm','travel');
    moved(Math.atan2(Math.sin(delta),Math.cos(delta))*180/Math.PI,'°','yaw');
  }
  moved((b?.gripper_rad-a?.gripper_rad)*180/Math.PI,'°','gripper');
  return result;
}
function feedbackText(r){
  const message=r.feedback;
  if(typeof message!=='string')return '';
  if(/peak final joint error/i.test(message))return 'Joint tracking recorded in Run details.';
  if(/station confirmed stop/i.test(message))return 'Stop confirmed by the station.';
  return message;
}
function runTitle(r){
  if(rollout(r))return rollout(r).title;
  const title=r.instruction?.replace(/\b[a-f0-9]{32,}\b/gi,s=>shortId(s)+'…');
  if(r.validation_error||r.state==='invalid')return title||'Invalid proposal';
  const action=r.proposal,tool=action?.tool;
  if(!tool)return title||runLabel(r);
  if(title&&!/^operator proposal/i.test(title)&&!r.parent_id)return title;
  const entries=Object.entries(action.arguments||{});
  const moves=entries.filter(([k,v])=>/^d[xyz]$/.test(k)&&v).map(([k,v])=>signed(v*1000)+' mm '+k[1].toUpperCase());
  const params=(r.tools||caps.tools)?.find(t=>t.name===tool)?.parameters;
  const args=entries.map(([k,v])=>{
    const unit=params?.[k]?.unit||(/^(mm|cm|deg|rad)$/.test(k)?k:/gripper/.test(tool)?'rad':'');
    return values(v)+(unit==='deg'?'°':unit?' '+unit:'');
  });
  return moves.length?titleCase(tool.split('_')[0])+' tool '+moves.join(' · '):titleCase(tool)+(/gripper/.test(tool)?' → ':' ')+args.join(', ');
}
function display(r,propose=false){
  if(critical)return;
  const invalid=invalidRun(r);
  if(invalid)r={...r,answer:null,proposal:null,predicted_effect:null,preview:null,feedback:null,outcome:null,plan:null};
  current=r;
  localStorage.setItem('run:'+base+':'+caps.profile,r.id);
  historyRun(r);
  resetPreview();
  const describe=r.mode==='describe';
  pending=!invalid&&!describe&&propose&&r.state==='proposed'?r:null;
  if(pending)stopShown=false;
  drawPose(caps.telemetry||{},caps.motion_gate);
  if(r.state==='failed')write('motion','Failed');
  $('onSite').checked=false;
  const answer=typeof r.answer==='string'?r.answer.trim():'';
  const placeholder=/^(?:explanation[\s.,!]*)*$/i.test(answer);
  const prose=invalid?validationText(r.validation_error):answer&&placeholder?'No substantive explanation provided.':answer;
  const closed=['done','stopped','aborted','failed','rejected','expired','blocked'].includes(r.state);
  const structured=!describe&&!!(r.proposal||r.plan||closed&&!invalid);
  const note=describe&&!invalid?(r.proposal_suppressed||r.proposal?'Read-only scene check · Unsolicited action ignored.':'Read-only scene check · No action available.'):r.state==='answered'?'No action proposed.':'';
  const title=runTitle(r);
  write('activityTitle',invalid?'Invalid proposal':pending||activeRun(r)||title===runLabel(r)?title:runLabel(r)+' · '+title);
  $('answer').classList.toggle('mono',invalid);
  provenance(r);
  $('activityTitle').title=$('activityTitle').textContent;
  show('unverified',!!answer&&!structured);
  write('answer',structured?'':prose);
  write('preview',structured&&!closed?action(r).replace(/(\d) (?=[a-z°])/gi,'$1\u00a0'):'');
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
    show('binding',true);show('deadline',!!p&&r.state!=='blocked'&&!r.guard_reasons?.length&&r.state!=='proposed');
    const chips=closed?measuredChips(r):rollout(r)?.chips||[];
    if(!closed&&!rollout(r)){
      if(Number.isFinite(info.cm))chips.push('Forward '+info.cm+' cm');
      if(Number.isFinite(info.deg))chips.push('Turn '+String(info.deg).replace('-','−')+'°');
      if(!/gripper/.test(r.proposal?.tool||'')){
        info.delta?.forEach((mm,i)=>{if(Math.abs(mm)>.001)chips.push('XYZ'[i]+' '+signed(mm)+' mm')});
        if(Number.isFinite(info.projected))chips.push('Ends '+signed(info.projected)+' mm '+(info.projected>=0?'above table':'relative to table'));
      }
    }
    if(closed&&['done','stopped'].includes(r.state))chips.unshift(chips.length?'Measured':'No measured change reported');
    $('deltas').replaceChildren(...chips.map(text=>node('span',text,'chip')));
    $('deltas').toggleAttribute('data-outcome',closed);
    if(info.points.length)details.push(info.points.map(pt=>values(pt)).join(' → ')+' '+(r.preview.unit||'m'));
    if(r.preview?.tool_pos_m)details.push('Tool XYZ · '+values(r.preview.tool_pos_m)+' m');
    if(r.preview?.summary)details.push(r.preview.summary);
    details.push(...(r.guard_reasons||[]));
    $('plan').append(node('div',details.join('\n')));
    write('explanation',[prose?'Unverified model text · '+prose:'',r.predicted_effect?'Model prediction · '+r.predicted_effect:'',feedbackText(r)].filter(Boolean).join('\n'));
    if(!pending&&r.state==='blocked'&&r.guard_reasons?.length){
      verdict(r,false);
    }else if(!pending&&r.state==='blocked'){
      show('verdict',true);write('verdictText','Motion refused · '+modeLabel());setDot('verdictDot','warn');
    }
  }
  write('caveat',note||(!closed&&structured&&r.preview?.points?.[0]?.length===3&&/cartesian|lift|tool/i.test(r.proposal?.tool||'')?'Orientation held · IK, path and collisions unverified':''));
  const snapshot=r.stop?.task_state??(r.state==='stopped'?stopSnapshot:null);
  write('taskState',[snapshot?'When Stop was requested · '+titleCase(String(snapshot)):'',r.task_state?'Final status · '+titleCase(String(r.task_state)):''].filter(Boolean).join('\n'));
  show('activity',!$('historyDialog').open||propose);
  $('activity').scrollTop=0;
  show('quickReplay',!!r.frames?.before&&!$('replay').hidden);
  show('quickTake',!!r.frames?.before&&!$('take').hidden);
  show('runOpen',true);
  if(propose&&$('historyDialog').open)$('historyDialog').close();
  show('decision',!!pending);
  controls();
}
let selectedRun=null,selection=0;
let summaries=[];
const evaluations=new Map();
function clearHistory(){
  selectedRun=null;selection++;summaries=[];evaluations.clear();comparisonTable();
  $('historyTechnical').open=$('evalPanel').open=false;
}
function historyRun(r){
  if(!r)return;
  const invalid=invalidRun(r);
  if(invalid)r={...r,answer:null,proposal:null,original:null,plan:null,feedback:null,outcome:null};
  selectedRun=r;selection++;
  show('result',true);show('historyEmpty',false);
  for(const el of $('runs').children)el.classList.toggle('selected',el.dataset.id===r.id);
  write('requested',r.parent_id?'Human correction':runTitle(r));
  const label=runLabel(r);
  const outcome=typeof r.outcome==='string'&&!['unknown','success',r.state,label.toLowerCase()].includes(r.outcome)?r.outcome:'';
  write('measured',invalid?'Invalid proposal':[label,r.state==='aborted'?'No motion requested from this review':outcome,
    r.state==='stopped'?'':feedbackText(r)].filter(Boolean).join(' · '));
  $('historyChips').replaceChildren(...measuredChips(r).map(t=>node('span',t,'chip')));
  $('historyAnswer').classList.toggle('mono',invalid);
  write('historyAnswer',invalid?validationText(r.validation_error):r.answer?'Unverified model text · '+r.answer:'');
  $('historyTechnical').open=false;
  write('runSummary',[r.mode!=='describe'&&r.proposal?action(r):'',r.plan?.id?'Plan '+r.plan.id:'',r.plan?.stop_epoch!=null?'Stop epoch '+r.plan.stop_epoch:'',
    r.plan?.instance?'Instance '+r.plan.instance:'',r.plan?.trajectory_digest?'Trajectory '+r.plan.trajectory_digest:'',
    ...r.guard_reasons||[]].filter(Boolean).join('\n'));
  write('tracking','');review(r);rememberEval(r);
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
  summaries=runs;runs.forEach(rememberEval);comparisonTable();
  $('runs').replaceChildren(...runs.map(r=>{
    const button=document.createElement('button');
    button.className='history-entry';button.dataset.id=r.id;button.dataset.state=r.state==='aborted'?'stopped':r.state;
    button.classList.toggle('selected',selectedRun?.id===r.id);
    const row=node('span','','row'),label=runLabel(r);
    const tone=['Executed','Answered'].includes(label)?'good':['Failed','Invalid','Stopped'].includes(label)?'bad':label==='Blocked'?'warn':'';
    row.append(node('i','','dot '+tone),label,node('time',runTime(r)));
    button.append(row,node('strong',runTitle(r)));
    button.onclick=handle(async()=>{
      if(moving||stopping)return;
      const version=actionEpoch,ticket=++selection,run=await api('runs/'+r.id);
      if(version!==actionEpoch||ticket!==selection||moving||stopping)return;
      historyRun(run);$('result').focus();
    });
    return button;
  }));
  $('search').oninput();
  if(!runs.length)write('runs','No runs yet. Ask about the scene to start.');
}
// Only station validation diagnostics are eligible for invalid proposals.
const invalidRun=r=>!!(r.validation_error||r.error_code==='invalid_proposal'||r.state==='invalid'||r.raw_omitted===true);
function validationText(value){
  return typeof value==='string'&&value.trim()&&value.length<=500?value.trim():'Did not match the tool schema.';
}
function requestFailure(error,gap){
  if(critical)return;
  const code=error.error_code||(gap?'readiness_dropped':'');
  const messages={
    readiness_dropped:['Robot not ready','The robot stopped reporting for a moment. Wait for Live, then ask again.'+
      (typeof error.readiness_reason==='string'?' '+error.readiness_reason:'')],
    revision_changed:['Robot moved','The pose changed while the model was thinking. Ask again.'],
    consent_missing:['Sharing is off','Allow sharing to ask.'],
    invalid_proposal:['Invalid proposal',validationText(error.validation_error)],
    model_unavailable:['Model unavailable',error.diagnostic||'Check the model and try again.']
  };
  const [title,body]=Object.hasOwn(messages,code)?messages[code]:
    ['Request failed','The station refused the request. Open Diagnostics.'];
  panel('config',false);
  if(code==='consent_missing'){clear();sharingPrompt=true}
  if(code==='model_unavailable'){
    unavailableChoice=choice();clear();modelReady=false;verified='';shareText();pill('model','Unavailable');
    write('modelStatus',body);panel('config',true);
  }
  resetPreview();show('activity',true);show('unverified',false);
  write('activityTitle',title);$('activityTitle').title=title;
  $('answer').classList.toggle('mono',code==='invalid_proposal');
  write('answer',body);
}
async function ask(instruction,mode='task'){
  if(critical)return;
  const gaps=readinessGaps;
  const epoch=actionEpoch,version=generation;
  if(mode==='task'&&caps?.review_connected&&!caps.ok)throw Error('Waiting for the robot to report in.');
  if(!instruction.trim())throw Error('Enter an instruction.');
  if(!live||!sharing||!modelReady||busy||stopping||moving)return;
  const started=performance.now(),camera=$('camera').value,model=verified;
  sharingPrompt=false;busy=true;pending=null;resetPreview();
  for(const id of ['decision','binding','unverified','quickTake','quickReplay','runOpen'])show(id,false);
  show('activity',true);write('activityTitle',mode==='describe'?'Scene':'Task');
  write('preview','');controls();write('answer','Waiting for the model…');
  try{
    const result=await post('ask',{instruction,mode,camera:$('camera').value},130000);
    if(epoch!==actionEpoch)return;
    if($('instruction').value.trim()===instruction.trim()){$('instruction').value='';resizeInput()}
    if(result.error_code&&result.error_code!=='invalid_proposal'){
      requestFailure(result,false);provenance({selected_model:model,camera,elapsed_s:(performance.now()-started)/1000});return;
    }
    if(!invalidRun(result))loopComplete=true;
    requestFacts.set(result.id,{model,camera,elapsed:(performance.now()-started)/1000});
    display({...result,instruction:result.instruction||instruction,mode},mode==='task');
    try{await recent()}catch{if(epoch===actionEpoch)write('progress','Run history unavailable.')}
  }catch(error){
    if(epoch!==actionEpoch)return;
    requestFailure(error,mode==='task'&&readinessGaps!==gaps);
    provenance({selected_model:model,camera,elapsed_s:(performance.now()-started)/1000});
  }finally{if(version===generation){busy=false;$('consent').checked=sharing;controls()}}
}
function submit(sceneClick=false){
  controls();
  if(!live){$('robot').click();return}
  if(!modelReady){panel('config',true);return}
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
    if(result.task_state)write('taskState','When Stop was requested · '+values(result.task_state));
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
    if(caps.commissioned)observeTask(s,current);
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
      if(caps.commissioned)observeTask(r,current);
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
  write('replay','Replay');$('replay').disabled=false;show('frames',true);
  write('scope',run.measurement_source==='fixture'?'Offline simulated-owner harness':run.simulated?'Simulation only · excluded from physical accuracy':'Hardware');
  show('review',!!run.frames?.before);
  for(const id of ['correct','player','learning'])show(id,false);
  write('progress','');
  if(!run.frames?.before)return;
  const single=run.state==='aborted'&&Object.keys(run.frames).length===1;
  if(single)write('measured',runLabel(run)+' · Only the pre-decision frame was captured.');
  write('tracking',single?'Review aborted before approval. Only the pre-decision frame was captured, so no replay timeline is available.':run.measured?telemetry(run.measured):run.simulated?'Pre-motion record':'Review captures only · No physical motion');
  if(!single&&run.delta){
    write('tracking',Object.entries(run.delta).map(([side,d])=>{
      if(!d?.tool_pos_m&&!d?.joints_rad&&d?.gripper_rad==null)return 'Δ '+titleCase(side)+' · '+values(d);
      return [titleCase(side),d.tool_pos_m?'Δ tool (m) '+values(d.tool_pos_m):'',
        d.joints_rad?'Δ joints (rad) '+values(d.joints_rad):'',
        d.gripper_rad!=null?'Δ gripper (rad) '+d.gripper_rad:''].filter(Boolean).join(' · ');
    }).join('\n'));
  }else if(!single&&run.plan)write('tracking',feedbackText(run)||'Station plan · '+runLabel(run));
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
const mse=n=>Number.isFinite(n)?n.toExponential(2):'—';
const winner=e=>e.mse===e.baseline_mse?'Equal error':e.mse>e.baseline_mse?'Baseline wins':'Candidate wins';
function rememberEval(r){
  const e=r.artifacts?.eval;
  if(![e?.mse,e?.baseline_mse].every(Number.isFinite))return;
  const source=r.simulated||r.measurement_source==='fixture'?'Sim':r.plan&&r.state==='done'?'Physical':'Review';
  evaluations.set(r.id,{title:runTitle(r),source,e});
  if($('evalPanel').open)comparisonTable();
}
function comparisonTable(){
  const table=node('table');
  function row(items,tag){
    const tr=node('tr');
    items.forEach((value,i)=>tr.append(node(tag,value,tag==='td'&&(i===2||i===3)?'mono':'')));
    table.append(tr);
  }
  row(['Run','Source','Baseline','Candidate','Frames','Verdict'],'th');
  for(const [id,{title,source,e}] of evaluations){
    row([title+' · '+shortId(id),source,mse(e.baseline_mse),mse(e.mse),e.frames,winner(e)+' · Not activated'],'td');
  }
  $('comparisons').replaceChildren(evaluations.size?table:node('p','No evaluated candidates in the loaded runs.'));
}
$('evalPanel').ontoggle=async()=>{
  const version=generation;
  comparisonTable();
  for(const r of summaries){
    if(!$('evalPanel').open||!$('historyDialog').open||version!==generation||moving||stopping)return;
    if(!r.parent_id||evaluations.has(r.id)||r.state!=='done')continue;
    try{rememberEval(await api('runs/'+r.id))}catch{if(version!==generation)return}
  }
};
function reports(a,done){
  const e=a.eval;
  const steps=[
    ['export','Export LeRobot v2.1',a.export?.frames+' frames'],
    ['train','Train offline policy','MSE '+mse(a.train?.mse)],
    ['eval','Evaluate candidate',e&&winner(e)]
  ];
  steps.forEach(([id,title,summary],i)=>{
    const complete=!!a[id],button=$(id);
    button.disabled=complete||!(i?a[steps[i-1][0]]:done);
    button.classList.toggle('good',complete);
    write(id,(complete?'✓ ':i+1+'. ')+title);
    if(complete)button.append(node('span',summary,'mono'));
  });
  const scores=$('scores');scores.replaceChildren();
  if([e?.baseline_mse,e?.mse].every(n=>Number.isFinite(n)&&n>=0)){
    const low=Math.min(e.baseline_mse,e.mse),high=Math.max(e.baseline_mse,e.mse);
    const ratio=low>0&&high>low?' · '+(e.mse===high?'candidate':'baseline')+' error is '+ +(high/low).toPrecision(3)+'× higher':'';
    scores.append(node('strong',winner(e)+ratio+' · not activated'),
      node('p','Held-out MSE · lower is better · '+e.frames+' frames · Log scale'));
    const floor=Math.log10(low||high||1)-1;
    [e.baseline_mse,e.mse].forEach((n,i)=>{
      const row=node('div',i?'Candidate':'Baseline',n===low&&low<high?'winner':'');
      row.append(node('span',mse(n),'mono'));
      row.style.setProperty('--score',n?100*(Math.log10(n)-floor)/(Math.log10(high)-floor)+'%':'0%');
      scores.append(row);
    });
  }
  write('report',[a.export?.dataset,a.train?.recipe,a.train?.digest?'Weights SHA-256 · '+a.train.digest:''].filter(Boolean).join('\n'));
}
function operation(op,fn){
  $(op).onclick=handle(async()=>{
    const run=selectedRun;
    if(op==='replay'&&!$('player').hidden){
      show('player',false);show('frames',true);write('replay','Replay');return;
    }
    if(op!=='replay'&&(busy||moving||stopping||critical))return;
    $(op).disabled=true;write('progress','Working…');
    try{
      const result=await api('runs/'+run.id+'/'+op,{},60000);
      if(selectedRun!==run)return;
      fn(result,run);write('progress','');
    }catch(error){
      if(selectedRun===run)write('progress','Could not finish. Check station storage and dataset dependencies, then retry.');
      throw error;
    }finally{if(op==='replay'||selectedRun===run&&!run.artifacts?.[op])$(op).disabled=false}
  });
}
for(const op of ['export','train','eval'])operation(op,(result,run)=>{
  run.artifacts??={};run.artifacts[op]=result;reports(run.artifacts,true);rememberEval(run);
});
operation('replay',({rows})=>{
  if(!rows?.length)throw Error('No replay frames were recorded.');
  const slider=$('timeline');
  slider.max=rows.length-1;slider.value=0;
  slider.oninput=()=>{
    const row=rows[slider.value];
    $('recorded').onload=()=>{
      const img=$('recorded'),ratio=img.naturalWidth/img.naturalHeight;
      const fit=ratio*img.clientHeight/img.clientWidth;
      img.style.objectFit=fit>.85&&fit<1.15?'cover':'contain';
    };
    $('recorded').src='data:image/jpeg;base64,'+row.front_jpeg;
    const elapsed=row.sim_time_s-rows[0].sim_time_s;
    const offset=(row.capture_monotonic_ns-rows[0].capture_monotonic_ns)/1e9;
    const timing=row.label?[titleCase(row.label),Number.isFinite(offset)?'+'+offset.toFixed(2)+' s':'']:
      [Number.isFinite(elapsed)?elapsed.toFixed(2)+' s':'',telemetry(row)];
    write('metrics',['Frame '+(1+Number(slider.value))+' of '+rows.length,...timing].filter(Boolean).join(' · '));
  };
  show('frames',false);show('player',true);write('replay','Show captures');slider.oninput();slider.focus({preventScroll:true});$('player').scrollIntoView({block:'nearest'});
});
$('take').onclick=()=>{
  $('correct').dataset.revision=caps.revision;
  const liveCamera=$('camera').value;
  $('correctionSource').classList.toggle('warn',liveCamera!==selectedRun.camera);
  write('correctionSource','Review correction will capture a new '+selectedRun.camera+' frame, matching the saved run. '+(liveCamera!==selectedRun.camera?'The live view is '+liveCamera+'. Switch to '+selectedRun.camera+' to inspect that view first.':'The live view matches.'));
  $('tool').replaceChildren(...caps.tools.map(toolOption));
  $('tool').value=selectedRun.proposal.tool;
  if(!$('tool').value)$('tool').selectedIndex=0;
  show('correct',true);$('tool').onchange();$('tool').focus();
};
$('tool').onchange=()=>{
  const tool=caps.tools.find(t=>t.name===$('tool').value);
  $('args').replaceChildren(...Object.entries(tool.parameters).map(([key,p])=>
    inputField(key,p,tool.name===selectedRun.proposal.tool?selectedRun.proposal.arguments[key]:p.default,tool.name)));
};
$('correct').onsubmit=handle(async()=>{
  if(busy||moving||stopping||waitingForFeedback())return;
  controls();
  if($('reviewCorrection').disabled)return;
  const epoch=actionEpoch,version=generation,original=selectedRun;
  const args=Object.fromEntries([...$('args').querySelectorAll('input')].map(i=>[i.dataset.key,argumentValue(i)]));
  busy=true;controls();
  try{
    const run=await api('runs/'+selectedRun.id+'/correction',{revision:$('correct').dataset.revision,action:{tool:$('tool').value,arguments:args}});
    if(epoch!==actionEpoch||original!==selectedRun)return;
    display(run,true);
  }finally{if(version===generation){busy=false;controls()}}
  $('approve').focus();
});
if(query.has('station')||localStorage.getItem('station'))connect().catch(notice);
else {openDialog('connect');discover()}
controls();
