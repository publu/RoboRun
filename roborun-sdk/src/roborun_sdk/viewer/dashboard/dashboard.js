'use strict';
const UI_VERSION="0.1.18";
function refreshAssets(){
  if(getComputedStyle(document.documentElement).getPropertyValue('--ui').trim().replace(/["']/g,'')===UI_VERSION)return false;
  const url=new URL(location.href),key='roborun.ui.'+UI_VERSION;
  if(url.searchParams.has('uiRefresh'))return false;
  try{
    if(sessionStorage.getItem(key))return false;
    sessionStorage.setItem(key,'1');
  }catch{/* The URL is also a one-shot guard. */}
  url.searchParams.set('uiRefresh',UI_VERSION+'-'+Date.now());
  location.replace(url.href);
  return true;
}
const refreshing=refreshAssets();
const $ = id => document.getElementById(id);
const show = (id,visible) => $(id).hidden = !visible;
const write = (id,value) => $(id).textContent = value;
const query = new URLSearchParams(location.search);
const data = ['jpeg','instruction','tools'];
let base, session, caps, pending, current, lastFrame=0, stamp=0, busy=false, moving=false, modelReady=false, live=false;
let freshFramesNeeded=0;
let contact=null, frameAge=0, stopping=false, dispatching=false, actionEpoch=0;
const terminal=r=>r?.active===false||['done','stopped','failed'].includes(r?.task_state);
const activeRun=r=>r?.state==='executing'||r?.state==='running';
const agentStation=c=>c?.simulated===true||c?.simulated===false&&c.agent_review===true;
const isCodex=()=>config().protocol==='codex';
const defaultModelId='gpt-6.3-astra';
function modelDisplay(id){
  if(id===defaultModelId)return 'GPT-6.3 Astra';
  if(id===offlineModel||/^qwen3-vl-2b$/i.test(id))return 'Qwen3-VL-2B';
  return id;
}
function formatLatency(ms,millisecondsOnly=false){
  if(!Number.isFinite(ms)||ms<0)return '—';
  if(ms>=1000&&!millisecondsOnly)return (ms/1000).toFixed(1)+' s';
  if(ms>0&&ms<.01)return '<0.01 ms';
  return +ms.toFixed(ms<1?2:ms<20?1:0)+' ms';
}
function catalogState(state){
  const labels={
    in_use:'In use',active:'Active',verified:'Verified',not_checked:'Not checked',
    key_not_set:'Key not set',not_detected:'Not detected',not_installed:'Not installed',
    needs_consent:'Needs consent',not_activated:'Not activated',train_from_runs:'Train from runs',
    connect_endpoint:'Connect endpoint',connected_not_activated:'Connected · not activated',unavailable:'Unavailable'
  };
  return Object.hasOwn(labels,state)?labels[state]:'Unknown state';
}
let verified='', statusEpoch=0;
let stopSnapshot=null,loopComplete=false,unavailableChoice='';
const requestFacts=new Map();
function provenance(r,view){
  const info=requestFacts.get(r.id);
  const model=r.selected_model||r.model?.model||info?.model;
  const seconds=r.elapsed_s??r.latency_s??r.timing?.total_s??(r.latency_ms!=null?r.latency_ms/1000:info?.elapsed);
  const camera=r.camera||info?.camera;
  // Compare station monotonic stamps only. The live JPEG's age anchors
  // the estimate, independently of model latency or the browser wall clock.
  const before=r.frames?.before;
  const source=before?.stamp??before?.capture_monotonic_ns;
  const estimate=view?.id===camera&&lastFrame&&stamp&&Number.isFinite(source)&&source>0?
    view.elapsed+(stamp-source)/1e9:null;
  const reported=before?.age_s??r.frame_age_s;
  const age=Number.isFinite(estimate)&&estimate>=0?'≈'+ageLabel(estimate)+' ago':
    Number.isFinite(reported)&&reported>=0?ageLabel(reported)+' at preview':'';
  const text=[modelDisplay(model)||(r.parent_id?'Human correction':r.plan?'Station plan':''),
    Number.isFinite(seconds)?formatLatency(seconds*1000):'',
    camera?(age?'Source · ':model?'1 image, ':'')+titleCase(camera):'',age].filter(Boolean).join(' · ');
  if($('provenance').textContent!==text)write('provenance',text);
}
let readinessGaps=0,critical=false,stopShown=false,stopFailure='',poseTime=0,planDuration=1;
const trail=[],checkedModels=new Map();
let describeDraft=null,retry=null,drops=0,draftStation='',evalData=null,comparison=null,editNumber=0;
function draft(save){
  if(!draftStation)return;
  const key='roborun.draft.'+draftStation;
  try{
    if(save)sessionStorage.setItem(key,$('instruction').value);
    else $('instruction').value=sessionStorage.getItem(key)||'';
  }catch{/* Storage may be disabled. */}
}
function bannerHeight(){
  $('stage').style.setProperty('--critical-h',(critical?$('activity').offsetHeight:0)+'px');
}
new ResizeObserver(bannerHeight).observe($('activity'));
const shortId=s=>String(s).slice(0,8);
const profileName=s=>({t701_ht:'T701-HT','t701-ht':'T701-HT',mujoco_arm:'MuJoCo arm',mujoco_rover:'MuJoCo rover'})[s?.toLowerCase()]||(s?titleCase(s):'Station');
const compact=matchMedia('(max-width:1199px), (max-height:699px)');
function poseVisible(visible){
  show('pose',visible);show('poseOpen',!visible);
  $('stage').style.setProperty('--pose-h',$('pose').offsetHeight+'px');
}
compact.onchange=()=>poseVisible(!compact.matches);
compact.onchange();
new ResizeObserver(()=>$('stage').style.setProperty('--pose-h',$('pose').offsetHeight+'px')).observe($('pose'));
new ResizeObserver(([e])=>$('stage').style.setProperty('--tiles-h',e.target.offsetHeight+'px')).observe($('tiles'));
function sizePoseLabels(){
  const svg=$('poseViz'),matrix=svg.getScreenCTM();
  if(matrix?.a>0)svg.style.setProperty('--svg-font',11/matrix.a+'px');
}
new ResizeObserver(sizePoseLabels).observe($('poseViz'));
new MutationObserver(sizePoseLabels).observe($('poseViz'),{attributes:true,attributeFilter:['viewBox']});
function anchor(){
  const trigger=$('actionsOpen').getBoundingClientRect();
  $('actions').style.left=Math.max(8,Math.min(trigger.left,innerWidth-466))+'px';
  const box=$('model').getBoundingClientRect(),panel=$('config');
  if(innerWidth<=700){
    panel.style.cssText='';
    return;
  }
  panel.style.right=innerWidth-box.right+'px';
  panel.style.width=Math.min(428,box.right-8)+'px';
  panel.style.bottom='calc(var(--composer-h) + 24px)';
  panel.style.setProperty('--hub-space',Math.max(100,box.top-96)+'px');
}
new ResizeObserver(([e])=>$('stage').style.setProperty('--tools-w',e.target.offsetWidth+'px')).observe(document.querySelector('.tool-row'));
function scrollCue(el){
  el.classList.toggle('has-start',el.scrollTop>4);
  const more=el.scrollHeight-el.clientHeight-el.scrollTop>4;
  el.classList.toggle('has-more',more);
  if(more&&el.matches('.history-detail,#models .dialog-body')){
    // End the fade above a control that would be cut by the bottom edge.
    const edge=el.getBoundingClientRect().bottom;
    let fold=0;
    for(const item of el.querySelectorAll('button,.chip')){
      const {top,bottom}=item.getBoundingClientRect();
      if(top<edge&&bottom>edge)fold=Math.max(fold,Math.ceil(edge-top));
    }
    el.style.setProperty('--fold',Math.min(fold,el.clientHeight/4)+'px');
  }
}
const cues=new ResizeObserver(entries=>entries.forEach(e=>scrollCue(e.target)));
for(const el of document.querySelectorAll('#cardScroll,.dialog-body,.history-detail,#runs,#pose,#quickModels,#skillScroll')){
  el.addEventListener('scroll',()=>scrollCue(el),{passive:true});
  if(el.matches('.history-detail,#models .dialog-body')){
    el.addEventListener('load',()=>scrollCue(el),true);
    el.addEventListener('toggle',()=>scrollCue(el),true);
    el.addEventListener('focusin',ev=>{
      if(ev.target.matches('button:focus-visible,[role=button]:focus-visible'))ev.target.scrollIntoView({block:'nearest'});
    });
  }
  cues.observe(el);
  new MutationObserver(()=>scrollCue(el)).observe(el,{childList:true,subtree:true});
}
window.addEventListener('resize',anchor);
new ResizeObserver(anchor).observe($('model'));
new ResizeObserver(([entry])=>$('stage').style.setProperty('--status-h',entry.target.offsetHeight+'px')).observe(document.querySelector('.status-stack'));
function inputFade(){
  const field=$('instruction');
  field.classList.toggle('has-start',field.scrollTop>0);
  field.classList.toggle('has-more',field.scrollTop+field.clientHeight<field.scrollHeight-1);
}
function resizeInput(){
  const field=$('instruction'),task=$('task'),scroll=field.scrollTop;
  // Measure the inline layout first so a reflow cannot flip the two layouts back and forth.
  task.classList.remove('multiline');
  field.style.height='34px';
  field.placeholder=field.clientWidth<370?'Ask or instruct…':'Ask about the view or tell the robot what to do…';
  const baseHeight=task.offsetHeight;
  if(field.value&&field.scrollHeight>34)task.classList.add('multiline');
  field.style.height=(field.value?Math.min(130,field.scrollHeight):34)+'px';
  field.scrollTop=scroll;
  document.body.style.setProperty('--grow',Math.max(0,task.offsetHeight-baseHeight)+'px');
  inputFade();anchor();
}
$('instruction').addEventListener('scroll',inputFade,{passive:true});
$('instruction').oninput=()=>{describeDraft=null;editNumber++;cancelRetry();draft(true);resizeInput();controls()};
window.visualViewport?.addEventListener('resize',resizeInput);
window.addEventListener('resize',resizeInput);resizeInput();
new ResizeObserver(([e])=>{
  $('stage').style.setProperty('--label-w',e.target.offsetWidth+'px');
  $('stage').style.setProperty('--label-h',e.target.offsetHeight+'px');
}).observe(document.querySelector('.view-label'));
let inputWidth=0;
new ResizeObserver(([entry])=>{
  if(entry.contentRect.width!==inputWidth){inputWidth=entry.contentRect.width;resizeInput()}
}).observe($('instruction'));
$('caption').onclick=()=>{if(retry?.until)return;if(!modelReady){if(live)checkRecommended();else $('model').click();return}controls();$('consent').focus()};
$('retryStop').onclick=$('composerStop').onclick=()=>$('stop').click();
let warning='', dismissed='', errorText='', lost=false;
const node=(tag,text='',className='')=>{
  const el=document.createElement(tag);
  el.className=className;el.textContent=text;
  return el;
};
const titleCase=s=>s.replaceAll('_',' ').replace(/^./,c=>c.toUpperCase());
const setDot=(id,tone)=>$(id).className='dot '+tone;
const modeLabel=()=>caps?.simulated?'Simulated':caps?.commissioned&&caps.motion_gate?.mode!=='review_only'?'Commissioned':'Review only';
const staleCameraId=reason=>/^camera_stale:([\w-]+)$/.exec(reason)?.[1];
const cameraHold=()=>caps?.ok===false&&staleCameraId(caps.readiness_reason);
const waitingForFeedback=()=>!!(cameraHold()||caps?.review_connected&&(!caps.ok||caps.ready===false));
function panel(id,open){
  if(open&&id==='config')panel('actions',false);
  if(id==='actions'&&open===$('actions').hidden){resetFastCheck();if(open)anchor()}
  show(id,open);
  if(id==='config'){
    if(open){anchor();$('quickModels').scrollTop=0;renderQuick();if(live)loadCatalog()}
    updateSharing();
  }
  $(id==='config'?'model':'actionsOpen').setAttribute('aria-expanded',String(open));
}
function tabs(id,target){
  const list=$(id),buttons=[...list.children];
  list.setAttribute('role','tablist');
  for(const b of buttons){
    b.setAttribute('role','tab');
    if(!target)b.addEventListener('click',()=>{
      for(const tab of buttons){tab.setAttribute('aria-selected',tab===b);tab.tabIndex=tab===b?0:-1}
      if(id==='skillTabs'){$('skillScroll').scrollTop=0;show('newSkill',b===buttons[0]&&$('skillForm').hidden&&skillsAvailable)}
    });
    if(target)b.setAttribute('aria-controls',target);
    else b.onclick=()=>{
      for(const tab of buttons){
        tab.setAttribute('aria-pressed',tab===b);
        show(tab.getAttribute('aria-controls'),tab===b);
      }
    };
    b.onkeydown=e=>{
      if(!['ArrowLeft','ArrowRight','Home','End'].includes(e.key))return;
      e.preventDefault();
      const index=e.key==='Home'?0:e.key==='End'?buttons.length-1:(buttons.indexOf(b)+(e.key==='ArrowRight'?1:-1)+buttons.length)%buttons.length;
      buttons[index].click();buttons[index].focus();
    };
  }
  if(!target)buttons[0].click();
}
let skillsAvailable=false;
tabs('skillTabs');tabs('sources','leaderboard');tabs('evalTabs','leaderboard');
let returnFocus;
function openDialog(id){
  panel('config',false);panel('actions',false);
  const dialog=$(id);
  if(dialog.open)return;
  const previous=document.querySelector('dialog[open]');
  if(id==='historyDialog'&&previous?.id!=='evals')show('backEvals',false);
  if(!previous)returnFocus=id==='models'?$('model'):document.activeElement;
  previous?.close();
  if(id==='telemetry'){
    const gate=caps?.motion_gate;
    $('checks').querySelector('details').open=!!(gate?.recovery?.length&&(gate.interlocks?.length||gate.global_interlocks?.length||Object.values(gate.arm_interlocks||{}).some(a=>a.length)));
  }
  const alert=dialog.querySelector('.dialog-message');
  alert.hidden=!critical;alert.classList.toggle('critical',critical);alert.setAttribute('role',critical?'alert':'status');
  if(critical)alert.textContent='Stop not confirmed · '+stopFailure;
  if(id==='operator'){
    $('operatorReview').append($('activityBody'));
    if($('answer').hasAttribute('data-expired'))write('answer','Request a new preview.');
  }
  const body=dialog.querySelector('.dialog-body');if(body)body.scrollTop=0;
  dialog.showModal();
  (id==='connect'?connectAction():dialog.querySelector('h2')).focus({preventScroll:true});
}
for(const dialog of document.querySelectorAll('dialog')){
  const nav=node('nav','','dialog-tabs');nav.setAttribute('aria-label','Workspace');
  for(const [name,key] of [['Diagnostics','telemetry'],['Evals','evals'],['History','history'],['Models','models'],['Operator','operator']]){
    const b=node('button',name);
    b.dataset.open=key+'Open';
    if(dialog.id===(key==='history'?'historyDialog':key))b.setAttribute('aria-current','page');
    b.onclick=()=>$(b.dataset.open).click();nav.append(b);
  }
  dialog.querySelector('.dialog-heading').append(nav);
  dialog.addEventListener('close',()=>{
    if(!document.querySelector('dialog[open]')&&!(dialog.id==='models'&&(!$('actions').hidden||document.activeElement===$('consent'))))(returnFocus?.isConnected&&returnFocus!==document.body?returnFocus:$('robot')).focus({preventScroll:true});
  });
  dialog.addEventListener('focusin',e=>{
    if(e.target.closest('.dialog-body,.history-detail,#runs'))(e.target.closest('#correct label')||e.target).scrollIntoView({block:'nearest'});
  });
  if(!['operator','compareDialog'].includes(dialog.id))dialog.onclick=e=>{
    const r=dialog.getBoundingClientRect();
    if(e.target===dialog&&(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom))dialog.close();
  };
  dialog.querySelector('.close').onclick=()=>dialog.close();
  dialog.querySelector('.dialog-stop').onclick=()=>$('stop').click();
}
$('operator').onclose=()=>{
  if($('operator').open)return;
  $('activityLinks').before($('activityBody'));
  if($('answer').hasAttribute('data-expired'))expiryCopy();
};
$('operatorOpen').onclick=()=>openDialog('operator');
$('telemetryOpen').onclick=$('details').onclick=$('diagnostics').onclick=()=>openDialog('telemetry');
$('runOpen').onclick=()=>{if(current)historyRun(current);openDialog('historyDialog')};
$('historyOpen').onclick=()=>{
  show('backEvals',false);openDialog('historyDialog');
  if(!selectedRun)$('runs').querySelector('button')?.click();
};
$('quickReplay').onclick=()=>{historyRun(current);openDialog('historyDialog');$('replay').click()};
$('quickTake').onclick=()=>{historyRun(current);openDialog('historyDialog');$('take').click()};
$('poseOpen').onclick=$('poseClose').onclick=()=>{
  poseVisible($('pose').hidden);renderNotice();
};
$('fit').onclick=()=>{
  const fill=$('image').classList.toggle('fill');write('fitLabel',fill?'Fit':'Fill');localStorage.setItem('roborun.fill',String(fill));
  $('fit').setAttribute('aria-label',fill?'Fit view':'Fill view');$('fit').setAttribute('aria-pressed',String(fill));
};
if(localStorage.getItem('roborun.fill')==='true')$('fit').click();
$('actionsOpen').onclick=()=>{
  panel('actions',$('actions').hidden);
  if(!$('actions').hidden)loadSkills();
};
[...$('firstLoop').children].forEach((el,i)=>el.onclick=()=>{
  if(!i||i===1&&!modelReady)$('model').click();
  else $(i===1&&!sharing?'consent':'instruction').focus();
});
document.addEventListener('click',event=>{
  if(!event.target.closest('#config,#model,#configure,#caption,#compareOpen,#evalCompare,#anotherModel,#firstLoop,#fastSharing'))panel('config',false);
  if(!event.target.closest('#actions,#actionsOpen,[data-action="use_for_fast_check"]'))panel('actions',false);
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
  cancelRetry();show('activity',false);errorText='';stopShown=false;controls();
};
$('modelClose').onclick=()=>panel('config',false);
$('instruction').onfocus=controls;
$('instruction').onkeydown=e=>{
  if(e.key==='Enter'&&!e.shiftKey&&!e.isComposing){e.preventDefault();$('task').requestSubmit()}
};
// The endpoint editor never doubles as the active model or the sharing grant.
const offlineEndpoint='http://127.0.0.1:18080/v1/chat/completions';
const offlineModel='Qwen/Qwen3-VL-2B-Instruct';
const localUrl=port=>'http://127.0.0.1:'+port+'/v1/chat/completions';
let selectedSpec=null;
const config=()=>selectedSpec?{...selectedSpec}:{protocol:'codex',endpoint:'',model:defaultModelId};
const modelKey=s=>JSON.stringify({protocol:s.protocol,model:s.model,endpoint:s.endpoint||''});
function verifiedReply(m,s){
  const modelProvider=m.modelProvider??m.model_provider??m.provider;
  return m.status==='ready'&&(m.selected_model||m.model)===s.model&&
    (!m.protocol||m.protocol===s.protocol)&&(m.endpoint==null||m.endpoint===(s.protocol==='codex'?'':s.endpoint))&&
    (s.protocol!=='codex'||(modelProvider===undefined||modelProvider==='openai')&&m.protocol==='codex'&&m.selected_model===s.model&&m.transport==='stdio');
}
function loopback(endpoint){
  try{return ['localhost','127.0.0.1','[::1]'].includes(new URL(endpoint).hostname)}catch{return false}
}
function allowedEndpoint(value){
  if(typeof value!=='string'||value.length>512||!/^https?:\/\/[^?#@\s]+$/i.test(value))return false;
  try{
    const u=new URL(value);
    return !u.username&&!u.password&&!u.search&&!u.hash&&!value.includes('?')&&
      !(loopback(value)&&['8080','8120'].includes(u.port))&&
      (u.protocol==='https:'||u.protocol==='http:'&&loopback(value));
  }catch{return false}
}
function plannerSpec(e){
  const protocol=e.protocol==='signed_in'||e.family==='codex'?'codex':e.protocol||'openai';
  const endpoint=protocol==='codex'?'':e.endpoint||(e.legacy&&e.family==='offline'?offlineEndpoint:'');
  const model=e.model||e.default_model||e.suggested_model;
  if(!model||!['openai','anthropic','codex'].includes(protocol)||protocol!=='codex'&&!allowedEndpoint(endpoint))return null;
  return {protocol,endpoint,model};
}
function samePlanner(e,spec=selectedSpec){
  const candidate=plannerSpec(e);
  return !!candidate&&!!spec&&modelKey(candidate)===modelKey(spec);
}
function isPlanner(e){return e.category==='planner'||e.category==='local'}
function compatibleCamera(e){
  return !e.cameras?.length||e.cameras.some(c=>(c.id||c)===$('camera').value);
}
const categories=['planner','local','fast_check','policy'];
const categoryLabels=['Vision-language planners','Runs on this computer','Fast checks · review only','Robot policies and fine-tunes'];
const catalogCache=new Map();
let catalog=null,summaryTag='',catalogTicket=0,catalogLoading=false,legacyCatalog=false;
let localEntries=[],section='planner',detailId='',detailFocus,scanPending=false,scanTicket=0;
let quickSignature='',catalogBusy=false,selectedId='',catalogHiddenTicket=0,catalogToast;
const catalogBody=$('models').querySelector('.dialog-body');
function resetCatalog(){
  catalogTicket++;scanTicket++;catalogHiddenTicket++;
  clearTimeout(catalogToast);
  catalogCache.clear();catalog=null;scanOnLoad=false;summaryTag=selectedId=quickSignature='';
  selectedSpec=null;localEntries=[];catalogBusy=scanPending=catalogLoading=legacyCatalog=false;
  section='planner';closeModelDetails(false);
  $('quickModels').replaceChildren();$('catalogRows').replaceChildren();$('modelSearch').value='';
  $('incompatible').open=false;show('incompatible',false);write('catalogStatus','');
  if($('models').open)$('models').close();
}
function summaryEntries(){
  const rows=[];
  for(const item of caps?.compatible_models||[]){
    const f=item.family;
    const category=item.category||(f==='offline'?'local':'planner');
    if(!categories.includes(category)||item.compatible===false||item.state==='not_compatible')continue;
    const model=item.model||item.default_model;
    const e={...item,category,model,legacy:true,protocol:item.protocol||item.protocols?.[0],
      id:item.id||'summary:'+f,display_name:item.display_name||modelDisplay(model)||titleCase(f||'Model'),
      state:item.state||'not_checked'};
    if(f==='byo'&&!model&&!item.endpoint)e.display_name=item.display_name||'Your GPU endpoint';
    // Capability actions are tool names, not catalog permissions.
    e.actions=f==='byo'&&!model?['setup']:['check','use','compare'];
    rows.push(e);
  }
  return rows.concat(localEntries);
}
function entries(){return catalog?.entries??summaryEntries()}
function categoryRows(kind){
  const rows=entries().filter(e=>e.category===kind);
  function order(e){
    if(kind==='policy')return e.kind==='family'?2:e.active?0:1;
    if(kind==='planner')return e.family==='codex'||e.protocol==='signed_in'?0:e.kind==='custom'||e.id.includes(':custom')?2:1;
    if(kind==='local')return e.port||e.family!=='offline'?e.state==='not_detected'||!e.model?2:1:0;
    return 0;
  }
  return rows.sort((a,b)=>order(a)-order(b));
}
function stationEntries(list){
  if(!Array.isArray(list))throw Error('Catalog unavailable.');
  const seen=new Set();
  return list.filter(e=>{
    if(!e||typeof e.id!=='string'||!e.id||seen.has(e.id)||!categories.includes(e.category)||e.compatible===false||e.state==='not_compatible')return false;
    seen.add(e.id);return true;
  });
}
function catalogURL(hidden=false){
  const query=new URLSearchParams();
  if($('camera').value)query.set('camera',$('camera').value);
  if(hidden)query.set('include','hidden');
  return 'agent/catalog'+(query.size?'?'+query:'');
}
async function catalogRead(hidden=false){
  const ticket=catalogTicket,path=catalogURL(hidden),cached=catalogCache.get(path);
  const options={etag:cached?.etag};
  const payload=await api(path,undefined,6000,'GET',options);
  if(options.unchanged)return cached.payload;
  if(!payload||payload.schema&&payload.schema!=='roborun.catalog/1')throw Error('Unsupported catalog.');
  const result={...payload,entries:stationEntries(payload.entries)};
  if(options.received&&path===catalogURL(hidden)&&ticket===catalogTicket)catalogCache.set(path,{etag:options.received,payload:result});
  return result;
}
async function loadCatalog(){
  if(!live||lost||!session||catalogLoading||catalogBusy||scanPending)return;
  const version=generation,ticket=++catalogTicket;
  let changed=false;
  catalogLoading=true;
  try{
    const payload=await catalogRead();
    if(ticket!==catalogTicket||version!==generation||!live||lost)return;
    changed=payload!==catalog;catalog=payload;legacyCatalog=false;
    if(changed&&$('models').open&&$('catalogStatus').dataset.offline){
      delete $('catalogStatus').dataset.offline;write('catalogStatus','');
    }
  }catch(error){
    if(ticket!==catalogTicket||version!==generation)return;
    legacyCatalog=[404,405,501].includes(error.status);
    changed=true;catalog=null;
    if($('models').open){
      $('catalogStatus').dataset.offline='true';
      write('catalogStatus',legacyCatalog?'Showing the station’s model summary.':'Catalog unavailable. Showing the station’s model summary.');
    }
  }finally{
    if(ticket===catalogTicket&&version===generation){
      catalogLoading=false;
      if(changed)catalogChanged();
      if($('models').open&&section==='local'&&scanOnLoad)rescanLocal();
    }
  }
}
function catalogChanged(){
  quickSignature='';
  if(!$('config').hidden)renderQuick();
  if($('models').open){
    renderCatalog();
    if(detailId&&!entries().some(e=>e.id===detailId))closeModelDetails();
  }
  if(verified)shareText();
}
function entryName(e){
  if(e.category==='policy'&&e.checkpoint){
    const cp=e.checkpoint;
    const record=evalData?.policies?.find(p=>p.id===cp.id&&(!cp.source||p.source===cp.source)&&(!cp.run_id||cp.run_id===p.run_id));
    return policyTitle({...cp,...record,display_name:e.display_name});
  }
  const label=e.display_name||e.name||e.model||e.provider||'Model';
  return modelDisplay(label);
}
function entryState(e){
  if(catalogState(e.state)==='Unknown state')return 'unknown';
  if(e.category==='policy'){
    if(e.kind==='family'&&(e.active||e.checkpoint||e.execution&&e.execution!=='none'||!['train_from_runs','connect_endpoint','connected_not_activated','unavailable'].includes(e.state)))return 'unknown';
    if(e.active===true&&e.kind!=='family')return 'active';
    if(['active','in_use'].includes(e.state))return 'unknown';
    return e.state;
  }
  if(e.requires?.key_present===false&&e.requires.key_env)return 'key_not_set';
  if(isPlanner(e)){
    const matches=samePlanner(e);
    if(['not_installed','not_detected','unavailable'].includes(e.state))return e.state;
    if(matches&&modelReady&&(!selectedId||e.id===selectedId))return 'in_use';
    if(matches&&unavailableChoice===modelKey(config()))return 'unavailable';
    if(e.legacy&&plannerSpec(e)&&checkedModels.has(modelKey(plannerSpec(e))))return 'verified';
    if(e.active===true&&(!selectedSpec||matches)&&['in_use','verified','active'].includes(e.state))return 'in_use';
    if(['in_use','active'].includes(e.state))return e.checked_at?'verified':'not_checked';
    if(e.state==='verified'&&!e.checked_at&&!e.legacy)return 'not_checked';
  }
  return e.state;
}
function outsideView(e){
  const cal=e.calibration;
  return cal?.applies_to_this_view===false||!!(cal?.view&&cal.view!==$('camera').value);
}
function stateLabel(e){
  const state=entryState(e);
  if(e.category==='fast_check'&&state!=='unknown'&&state!=='not_installed'){
    if(fastMethod(e)==='telemetry'&&state==='not_checked'&&rowAction(e))return 'Ready';
    if(outsideView(e))return 'Not for this view';
  }
  return catalogState(state);
}
function stateTag(e){
  const state=entryState(e),label=stateLabel(e),tag=node('span',label,'state-tag');
  tag.dataset.state=state;
  const tone=label==='Not for this view'?'':label==='Ready'||['in_use','verified','active'].includes(state)?'good':
    ['needs_consent','key_not_set','unavailable'].includes(state)?'warn':'';
  tag.prepend(node('i','','dot '+tone));
  return tag;
}
function modelProvenance(e){
  const local=e.runs==='this_computer'||e.category==='local'||loopback(e.endpoint);
  if(e.category==='fast_check'){
    const source=fastMethod(e)==='telemetry'?'Robot stack · no image':
      local?'This computer · one image per check':'Station · one image per check';
    return [source,'Review only',e.scope?.motor_access===false?'No motor access':''].filter(Boolean).join(' · ');
  }
  if(e.category==='policy'){
    const p=e.checkpoint;
    if(e.kind==='family')return e.endpoint_supported&&!e.trainable?'Compatible family · inference on a GPU endpoint':'Compatible family · no checkpoint for this robot';
    if(p?.id==='hold-v1'||e.display_name==='Baseline')return 'Built in · this robot';
    if(p)return [p.source?titleCase(p.source):'This robot',Number.isFinite(p.frames)?p.frames+' frames':'',p.trained_at?'Trained '+relativeTime(p.trained_at).toLowerCase():''].filter(Boolean).join(' · ');
    return 'Built in · this robot';
  }
  if(e.family==='codex'||e.protocol==='signed_in')return 'OpenAI · signed in on this station · images go to OpenAI';
  if(local){
    let server=e.provider||e.server||'Local endpoint',port=e.port;
    if(!port&&e.endpoint)try{port=new URL(e.endpoint).port}catch{}
    if(e.family==='offline'&&!e.port||e.kind==='builtin')server='Built in';
    else if(port)server+=' · :'+port;
    return server+' · images stay on this computer';
  }
  const destination=friendlyDestination(e.image_destination||e.provider||e.endpoint||'that server');
  return (e.provider?'Cloud endpoint':e.protocol==='anthropic'?'Anthropic-compatible URL':'OpenAI-compatible URL')+' · images go to '+destination;
}
function quickProvenance(e){
  if(e.family==='codex'||e.protocol==='signed_in')return 'OpenAI · signed in on this station';
  if(e.category==='local'||loopback(e.endpoint)){
    if(e.family==='offline'&&!e.port)return 'Built in · this computer';
    return [e.provider||e.server||'Local server',e.port?':'+e.port:'','This computer'].filter(Boolean).join(' · ');
  }
  return 'Images go to '+friendlyDestination(e.image_destination||e.provider||e.endpoint);
}
function plannerStats(e){
  const timing=e.latency;
  if(timing?.source==='measured'){
    const median=Number.isFinite(timing.median_ms);
    const value=median?timing.median_ms:timing.last_ms;
    if(Number.isFinite(value))return formatLatency(value)+(timing.operation==='check'?' check':median?' median':' last');
  }
  return '';
}
function verifiedWithoutRequests(e){
  return ['in_use','verified'].includes(entryState(e))&&!(e.requests??e.latency?.n)&&
    (!plannerStats(e)||e.latency?.operation==='check');
}
function catalogLine(e){
  const state=entryState(e);
  if(e.category==='fast_check'){
    const ms=e.latency?.source==='measured'?e.latency.last_ms:null,cal=e.calibration;
    const calibration=outsideView(e)?"Not calibrated for this view · answers can't tell":
      cal?.calibrated&&cal.applies_to_this_view===true&&cal.domain?
        'Calibrated for '+String(cal.domain).replaceAll('_',' ')+' · '+titleCase(cal.view||$('camera').value)+' view':'';
    return [calibration,Number.isFinite(ms)?formatLatency(ms,true)+' last':'Not run yet',
      Number.isFinite(ms)&&Number.isFinite(e.budget_ms)&&ms>e.budget_ms?'over '+formatLatency(e.budget_ms,true)+' budget':''].filter(Boolean).join(' · ');
  }
  if(e.category==='policy'){
    const p=e.checkpoint;
    if(e.kind==='family'){
      if(e.trainable&&Number.isFinite(e.required_runs)&&e.eligible_runs<e.required_runs)return 'Needs corrected runs · '+e.eligible_runs+' of '+e.required_runs;
      return state==='connected_not_activated'?'Endpoint connected · no motion':e.endpoint_supported?'Connect a policy endpoint for review.':'Review corrected runs in History.';
    }
    if(!Number.isFinite(p?.heldout_mse))return 'Not evaluated';
    const frames=Number.isFinite(p.frames)?p.frames+' held-out frame'+(p.frames===1?'':'s'):'';
    if(baseline(p)||e.display_name==='Baseline')return ['Reference',frames].filter(Boolean).join(' · ');
    const ratio=p.vs_baseline??(p.baseline_mse>0?p.heldout_mse/p.baseline_mse:null);
    const verdict=policyComparison(ratio);
    return [verdict||'Evaluated',p.trust==='too_few_frames'?'Too few to trust':''].filter(Boolean).join(' · ');
  }
  if(state==='key_not_set')return validVariable(e.requires?.key_env)?'Set '+e.requires.key_env+' on the station, then check':'Set credentials on the station.';
  if(state==='not_installed')return 'Install on the station before checking.';
  if(!compatibleCamera(e))return 'Choose a supported camera to use this model.';
  if(e.error_code==='endpoint_not_bound')return 'Bind the key variable to this endpoint on the station.';
  if(!plannerSpec(e))return e.category==='local'?'Start the local server and rescan.':'Set up a model on your server.';
  const count=e.requests??e.latency?.n;
  if(verifiedWithoutRequests(e)){
    const age=relativeTime(e.checked_at).toLowerCase();
    return 'Verified'+(e.checked_at?' '+age:'')+' · no requests yet';
  }
  return ['Proposals only',plannerStats(e),count?count+' request'+(count===1?'':'s'):''].filter(Boolean).join(' · ');
}

const actionNames={check:'Check',use:'Use',copy_key_name:'Copy name',setup:'Set up',open_history:'Open History',
  open_evals:'Open in Evals ›',use_for_fast_check:'Use for Fast check'};
function validVariable(name){
  return typeof name==='string'&&/^[A-Z][A-Z0-9_]{0,95}$/.test(name)&&!/^SK_/.test(name);
}
function rowAction(e){
  const state=entryState(e),can=act=>Array.isArray(e.actions)&&e.actions.includes(act);
  if(['unknown','not_installed','not_detected'].includes(state))return '';
  if(e.category==='policy'){
    if(e.kind!=='family')return can('open_evals')?'open_evals':'';
    if(e.endpoint_supported&&state==='connect_endpoint'&&can('set_up'))return 'setup';
    if(e.trainable&&can('open_history'))return 'open_history';
    return '';
  }
  if(e.category==='fast_check'){
    const available=e.requires?.installed!==false&&state!=='unavailable'&&!outsideView(e);
    return available&&compatibleCamera(e)&&can('use_for_fast_check')&&fastMethod(e)&&
      e.scope?.motor_access===false&&e.scope.review_only===true?'use_for_fast_check':'';
  }
  if(e.scope?.motor_access===true||state==='in_use')return '';
  if(state==='key_not_set')return can('copy_key_name')&&validVariable(e.requires?.key_env)?'copy_key_name':'';
  if(!compatibleCamera(e))return '';
  if(!plannerSpec(e)||can('set_up')&&!can('check'))return can('setup')||can('set_up')||can('configure')?'setup':'';
  if(state==='verified'&&can('use'))return 'use';
  return can('check')?'check':'';
}
function fastMethod(e){
  const value=e.backend||e.family;
  const methods={telemetry:'telemetry',predicate:'telemetry',clip:'clip',vlm:'vlm',smolvlm2:'vlm',local_logprobs:'local_logprobs'};
  return Object.hasOwn(methods,value)?methods[value]:'';
}
function actionButton(e,act,quick=false){
  const b=node('button',actionNames[act],'catalog-action');
  b.type='button';b.dataset.action=act;
  b.setAttribute('aria-label',actionNames[act]+' · '+entryName(e));
  b.onclick=()=>catalogAction(e.id,act,b,quick);
  return b;
}
function rowFor(e,quick=false){
  const state=entryState(e),row=node('div','','catalog-row'+(quick?' model-row':''));
  row.dataset.id=e.id;row.dataset.state=state;
  if(e.kind==='family')row.classList.add('family');
  if(e.category==='local'&&!e.model&&['not_detected','unavailable'].includes(state)){
    const line=node('span',entryName(e)+(e.port?' · :'+e.port:''),'hint');
    row.classList.add('offline-server');row.append(line,stateTag(e));return row;
  }
  const info=node('div','','catalog-info'),title=node('strong',entryName(e));
  info.append(title);
  row.append(info,stateTag(e));
  if(state==='unknown')return row;
  info.setAttribute('role','button');info.tabIndex=0;
  const act=rowAction(e);
  info.onclick=()=>{
    if(quick){
      if(state==='in_use'){panel('config',false);$('instruction').focus();return}
      if(act==='check'||act==='use'){catalogAction(e.id,act,info,true);return}
    }
    openModelDetails(e.id,info);
  };
  info.onkeydown=event=>{
    if(event.key==='Enter'||event.key===' '){event.preventDefault();info.click()}
  };
  const note=node('span',quick?quickProvenance(e):modelProvenance(e),'catalog-origin');
  const line=node('span',catalogLine(e),'catalog-line');
  if(e.latency?.source==='measured'&&Number.isFinite(e.latency.last_ms)&&Number.isFinite(e.budget_ms)&&e.latency.last_ms>e.budget_ms)line.classList.add('warn');
  if(e.category==='fast_check'&&(e.latency?.source!=='measured'||!Number.isFinite(e.latency.last_ms)))line.classList.add('muted');
  info.append(note,line);
  if(act)row.append(actionButton(e,act,quick));
  return row;
}
function recommend(container){
  // A search may hide the selected row without changing the active model.
  if(container.querySelector('.catalog-row:is([data-state="in_use"],[data-state="active"])'))return;
  const planners=container===$('quickModels')||section==='planner'||section==='local';
  if(entries().some(e=>(planners?isPlanner(e):e.category===section)&&
    (e.active===true||e.state==='in_use'||['in_use','active'].includes(entryState(e)))))return;
  for(const action of ['use','check','use_for_fast_check']){
    const next=container.querySelector('.catalog-action[data-action="'+action+'"]:enabled');
    if(next){next.classList.add('primary');return}
  }
}
function quickEntries(){
  const choices=[...categoryRows('planner'),...categoryRows('local')].filter(e=>compatibleCamera(e)&&
    (entryState(e)==='in_use'||['check','use'].includes(rowAction(e))));
  const available=choices.sort((a,b)=>rank(a)-rank(b));
  function rank(e){
    if(entryState(e)==='in_use')return 0;
    if(!modelReady&&samePlanner(e,config())&&entryState(e)!=='unavailable')return .5;
    if(entryState(e)==='verified')return 1;
    return e.family==='codex'?2:e.category==='local'?3:4;
  }
  const seen=new Set();
  return available.filter(e=>{
    const spec=plannerSpec(e),key=spec?modelKey(spec):e.id;
    if(seen.has(key))return false;
    seen.add(key);return true;
  }).slice(0,available.some(e=>entryState(e)==='in_use')?4:3);
}
function renderQuick(){
  const list=quickEntries(),box=$('quickModels');
  const key=JSON.stringify(list.map(e=>[e.id,entryState(e),entryName(e),modelProvenance(e),catalogLine(e),rowAction(e)]));
  if(quickSignature===key)return;
  quickSignature=key;
  box.replaceChildren(...list.map(e=>rowFor(e,true)));
  box.querySelector('[data-state="in_use"]')?.classList.add('selected');
  recommend(box);
  if(!list.length)box.append(node('p',catalogLoading?'Checking available models…':'No ready planners reported.','hint'));
  const note=isCodex()?'OpenAI processes images. Proposals only.':loopback(config().endpoint)?
    'Images stay on this computer. Proposals only.':'Your endpoint processes images. Proposals only.';
  write('codexNote',modelReady?note:'');
}
function updateCatalogControls(locked){
  const unavailable=!live||lost;
  $('modelsOpen').disabled=unavailable;
  if(!$('config').hidden)renderQuick();
  const preventSwitch=locked||unavailable||catalogBusy||!!pending;
  for(const b of document.querySelectorAll('.catalog-action')){
    const writeAction=['setup','check','use','use_for_fast_check'].includes(b.dataset.action);
    b.disabled=writeAction?preventSwitch:unavailable;
  }
  $('rescan').disabled=locked||unavailable||catalogBusy||scanPending;
  $('saveModel').disabled=preventSwitch;
  $('settings').inert=preventSwitch;
}
function renderCatalog(){
  const rows=$('catalogRows'),filter=$('modelSearch').value.trim().toLowerCase();
  const returned=catalog?.robot;
  const cameras=returned?.cameras||caps?.cameras?.filter(c=>c.state!=='failed')||[];
  const mode=returned?.simulated?'Simulated':returned?.review_only?'Review only':modeLabel();
  const title=returned?.name||profileName(returned?.profile||caps?.display_name||caps?.profile);
  const names=cameras.map(c=>titleCase(c.id||c)).join(', ');
  write('catalogContext',[entries().length?'Compatible with '+title:title,names?names+(cameras.length===1?' camera':' cameras'):'',mode].filter(Boolean).join(' · '));
  for(const tab of $('catalogTabs').children){
    const selected=tab.dataset.category===section;
    tab.setAttribute('aria-pressed',String(selected));tab.setAttribute('aria-selected',String(selected));tab.tabIndex=selected?0:-1;
    tab.querySelector('span').textContent=categoryRows(tab.dataset.category).length;
    if(selected)rows.setAttribute('aria-labelledby',tab.id);
  }
  show('rescan',section==='local');write('rescan',scanPending?'Scanning…':'Rescan');
  const visible=categoryRows(section).filter(e=>!filter||[entryName(e),e.family,e.provider,e.model,stateLabel(e)].join(' ').toLowerCase().includes(filter));
  const list=document.createDocumentFragment();
  // When no checkpoint precedes the families, use the existing context line
  // for their heading instead of displacing the first catalog row.
  let divided=section==='policy'&&visible.length>0&&visible.every(e=>e.kind==='family');
  show('familyContext',divided);
  for(const e of visible){
    if(section==='policy'&&e.kind==='family'&&!divided){
      divided=true;list.append(node('p','Compatible families','family-label'));
    }
    list.append(rowFor(e));
  }
  if(!visible.length){
    const empty=node('div','','catalog-empty'),button=node('button',filter?'Clear search':'Refresh');
    empty.append(node('p',filter?'No models match this search.':catalogLoading?'Checking the station…':'This station has no entries in this category.'),button);
    button.onclick=()=>{if(filter){$('modelSearch').value='';renderCatalog();$('modelSearch').focus()}else loadCatalog()};
    list.append(empty);
  }
  const focus=document.activeElement,focusId=focus?.closest('.catalog-row')?.dataset.id;
  rows.replaceChildren(list);
  const cards=[...rows.querySelectorAll('.catalog-row')];
  const active=cards.find(c=>['active','in_use'].includes(c.dataset.state));
  active?.classList.add('selected');
  if(!detailId)recommend(rows);
  if(focusId)cards.find(c=>c.dataset.id===focusId)?.querySelector(focus.matches('button')?'.catalog-action':'.catalog-info')?.focus({preventScroll:true});
  const hidden=catalog?.hidden_incompatible;
  show('incompatible',Number.isInteger(hidden)&&hidden>0);
  $('incompatible').querySelector('summary').textContent=hidden+' model'+(hidden===1?'':'s')+' hidden · not compatible with this robot ›';
  updateCatalogControls(busy||moving||stopping||critical);
}
$('incompatible').ontoggle=async()=>{
  if(!$('incompatible').open||!live||lost)return;
  const ticket=++catalogHiddenTicket,version=generation,p=$('incompatible').querySelector('p');
  p.textContent='Checking the station…';
  try{
    const payload=await catalogRead(true);
    if(ticket!==catalogHiddenTicket||version!==generation)return;
    const hidden=payload.hidden_entries||payload.hidden||payload.incompatible||[];
    p.textContent=Array.isArray(hidden)?[...new Set(hidden.map(item=>item.reason).filter(Boolean))].map(humanReason).join(' · '):'';
    if(!p.textContent)p.textContent='No further details reported.';
  }catch{if(ticket===catalogHiddenTicket&&version===generation)p.textContent='Could not load the station’s reasons.'}
};
let scanOnLoad=false;
function showModels(kind='planner'){
  if(!live||lost)return;
  openDialog('models');
  $('modelSearch').value='';setSection(kind);
  if(kind!=='local')loadCatalog();
}
function setSection(kind){
  clearTimeout(catalogToast);
  section=kind;scanOnLoad=false;
  delete $('catalogStatus').dataset.offline;
  write('catalogStatus','');$('incompatible').open=false;
  if(detailId)closeModelDetails(false);
  renderCatalog();catalogBody.scrollTop=0;
  if(kind==='local')rescanLocal();
}
tabs('catalogTabs','catalogRows');
for(const tab of $('catalogTabs').children)tab.onclick=()=>{
  if(section!==tab.dataset.category)setSection(tab.dataset.category);
  tab.scrollIntoView({block:'nearest',inline:'nearest'});
};
$('modelSearch').oninput=()=>{renderCatalog();catalogBody.scrollTop=0};
$('modelsOpen').onclick=()=>showModels();
$('rescan').onclick=()=>rescanLocal();
async function rescanLocal(){
  if(scanPending||catalogBusy||!live||lost||critical||stopping||moving||busy)return;
  if(catalogLoading){scanOnLoad=true;return}
  scanOnLoad=false;scanPending=true;
  const ticket=++scanTicket,version=generation,epoch=actionEpoch;
  renderCatalog();
  try{
    if(catalog){
      const result=await post('catalog/rescan');
      if(version!==generation||ticket!==scanTicket||epoch!==actionEpoch)return;
      const local=stationEntries(Array.isArray(result)?result:result.entries||result.local);
      catalog.entries=catalog.entries.filter(e=>e.category!=='local').concat(local.filter(e=>e.category==='local'));
      catalogCache.clear();
    }else if(legacyCatalog){
      const {servers}=await api('agent/local-models');
      if(version!==generation||ticket!==scanTicket||epoch!==actionEpoch)return;
      localEntries=[];
      for(const s of servers){
        if(![11434,8000,1234].includes(+s.port)||s.endpoint!==localUrl(s.port)||s.protocol!=='openai')continue;
        const info={...s,category:'local',family:'byo',legacy:true,actions:['check','use']};
        if(!s.reachable||!s.models?.length)localEntries.push({...info,id:'local:'+s.port,state:'not_detected',display_name:s.name||'Local server'});
        else for(const model of s.models)localEntries.push({...info,id:'local:'+s.port+':'+model,model,display_name:model,state:'not_checked'});
      }
    }else await Promise.reject(Error());
    if(section==='local'){
      const message='Local models updated.';
      clearTimeout(catalogToast);
      write('catalogStatus',message);
      catalogToast=setTimeout(()=>{
        if($('catalogStatus').textContent===message)write('catalogStatus','');
      },2000);
    }
  }catch{
    if(version===generation&&ticket===scanTicket&&section==='local')write('catalogStatus','Could not rescan local servers. Try again.');
  }finally{
    if(ticket===scanTicket&&version===generation){scanPending=false;catalogChanged()}
  }
}

function closeModelDetails(restore=true){
  const was=detailId;
  detailId='';catalogBody.inert=false;show('modelDrawer',false);show('modelShade',false);
  $('settings').reset();show('settings',false);$('saveModel').classList.remove('primary');
  $('modelActions').replaceChildren();write('modelFeedback','');
  if(restore&&was&&$('models').open){
    renderCatalog();
    const row=[...$('catalogRows').children].find(r=>r.dataset.id===was);
    (row?.querySelector('.catalog-info')||detailFocus||$('modelSearch')).focus({preventScroll:true});
  }
  detailFocus=null;
}
function openModelDetails(id,trigger,edit=false){
  const e=entries().find(x=>x.id===id);
  if(!e||!$('models').open||entryState(e)==='unknown')return;
  detailId=id;detailFocus=trigger;
  const drawer=$('modelDrawer'),box=$('modelDetail'),actions=$('modelActions'),act=rowAction(e);
  const policy=e.category==='policy',custom=e.family==='byo'&&(!e.provider||e.id.includes('custom'));
  const preset=e.id.startsWith('planner:preset:')||!!e.preset;
  const setup=(act==='setup'||edit)&&!policy&&e.category==='planner';
  $('saveModel').classList.remove('primary');
  const sentence=policy?'Review only. No policy can be activated here.':e.category==='fast_check'?
    (fastMethod(e)==='telemetry'?'This check reads telemetry only. No image is shared.':'Review only. Allow one image in Skills before checking.'):
    'You choose whether to share the instruction, one camera image and the tool definitions with this model for this session.';
  const details=node('dl');
  const field=(name,value)=>{
    if(value!=null&&value!=='')details.append(node('dt',name),node('dd',value));
  };
  field('State',stateLabel(e));
  field('Cameras',e.cameras?.map(c=>titleCase(c.id||c)).join(', '));
  if(e.checked_at)field('Checked',relativeTime(e.checked_at));
  if(isPlanner(e)){
    if(e.model&&modelDisplay(e.model)!==entryName(e))field('Model',modelDisplay(e.model));
    if(Number.isFinite(e.requests))field('Requests',e.requests);
    if(e.latency?.source==='measured'){
      if(Number.isFinite(e.latency.last_ms))field(e.latency.operation==='check'?'Last check':'Last response',formatLatency(e.latency.last_ms));
      if(e.latency.operation==='request'&&Number.isFinite(e.check_latency_ms))field('Model check',formatLatency(e.check_latency_ms));
    }
    if(validVariable(e.requires?.key_env))field('Key variable',e.requires.key_env);
    const fast=e.fast_check;
    if(fast?.backend==='local_logprobs'&&fast.latency?.source==='measured'&&Number.isFinite(fast.latency.last_ms)){
      field('Last Fast check',formatLatency(fast.latency.last_ms,true));
      if(Number.isInteger(fast.requests))field('Fast checks',fast.requests);
    }
  }
  if(e.category==='fast_check'){
    if(e.latency?.source==='measured'&&Number.isFinite(e.latency.last_ms))field('Last check',formatLatency(e.latency.last_ms,true));
    if(Number.isFinite(e.budget_ms))field('Frame budget',formatLatency(e.budget_ms,true));
    field('Motor access','None');
  }
  if(policy&&e.kind==='family'){
    if(Number.isFinite(e.eligible_runs))field('Corrected runs',e.eligible_runs);
    if(Number.isFinite(e.required_runs))field('Runs needed',e.required_runs);
  }
  if(e.checkpoint){
    field('Checkpoint',e.checkpoint.id);
    field('Held-out MSE',mse(e.checkpoint.heldout_mse));
    if(Number.isFinite(e.checkpoint.baseline_mse))field('Baseline MSE',mse(e.checkpoint.baseline_mse));
    field('Frames',e.checkpoint.frames);field('Trained',e.checkpoint.trained_at?relativeTime(e.checkpoint.trained_at):e.checkpoint.id==='hold-v1'?'Built-in':'—');
  }
  if(e.calibration?.applies_to_this_view===true&&!outsideView(e)&&e.calibration.domain)field('Calibration',titleCase(e.calibration.domain));
  write('modelDetailKind',categoryLabels[categories.indexOf(e.category)]);
  write('modelDetailTitle',entryName(e));
  box.replaceChildren(node('p',modelProvenance(e)));
  if(setup){
    const more=node('details');more.append(node('summary','Station details'),details);box.append(more);
  }else{
    if(!isPlanner(e)||!verifiedWithoutRequests(e))box.append(node('p',catalogLine(e),'hint'));
    box.append(details);
  }
  box.append(node('p',sentence,'hint'));
  if(e.reason&&typeof e.reason==='string')box.append(node('p',humanReason(e.reason),'hint'));
  if(e.endpoint&&allowedEndpoint(e.endpoint)&&!setup){
    const technical=node('details');technical.append(node('summary','Endpoint details'),node('p',e.endpoint,'mono'));box.append(technical);
  }
  actions.replaceChildren();write('modelFeedback','');
  show('settings',setup);
  if(setup){
    const fixed=preset&&!custom&&!policy;
    $('settings').reset();
    $('protocol').value=e.protocol==='anthropic'?'anthropic':'openai';
    $('endpoint').value=e.endpoint||'';
    $('name').value=e.model||e.suggested_model||'';
    $('keyEnv').value=validVariable(e.requires?.key_env)?e.requires.key_env:'';
    $('protocol').disabled=fixed; $('endpoint').readOnly=fixed; $('keyEnv').readOnly=fixed;
    show('protocolField',!fixed);show('modelField',true);
    show('keyField',!fixed&&!e.legacy);$('name').required=!$('modelField').hidden;
    $('settings').dataset.id=e.id;
  }else{
    if(act&&act!=='setup')actions.append(actionButton(e,act));
    if(policy&&act==='setup'){
      const learn=node('button','Open in Evals ›','text-button');
      learn.onclick=()=>openModelEvals(e);actions.append(learn);
    }
    if(act==='setup')box.append(node('p',policy?'Connect an inference endpoint on the station. This family has no checkpoint here.':'Start the local model server on this computer and choose Rescan.','hint'));
    if(isPlanner(e)&&(custom||preset&&e.provider==='OpenRouter')&&act!=='copy_key_name'){
      const change=node('button',custom?'Edit endpoint':'Edit model ID');
      change.onclick=()=>openModelDetails(id,trigger,true);actions.append(change);
    }
  }
  if(isPlanner(e)&&!setup){
    const spec=plannerSpec(e);
    if(spec&&['in_use','verified'].includes(entryState(e))&&checkedModels.has(modelKey(spec))){
      const compare=node('button','Compare on a frame','primary');
      compare.disabled=checkedModels.size<2||!compatibleCamera(e);
      if(compare.disabled){
        compare.title=compatibleCamera(e)?'Check a second compatible model to compare on one frame.':'Choose a camera supported by this model.';
        box.append(node('p',compare.title,'hint'));
      }
      compare.onclick=()=>openCompare(null,spec);
      actions.append(compare);
    }
    const evals=node('button','Open in Evals ›','text-button');evals.onclick=()=>openModelEvals(e);actions.append(evals);
  }
  if(!setup&&!actions.querySelector('.primary'))recommend(actions);
  catalogBody.inert=true;show('modelDrawer',true);show('modelShade',true);
  renderCatalog();drawer.scrollTop=0;
  const focus=setup?($('endpoint').readOnly?$('name'):$('endpoint')):$('modelDrawerClose');
  focus.focus({preventScroll:true});
}
new ResizeObserver(()=>$('models').style.setProperty('--sheet-top',catalogBody.offsetTop+'px')).observe(catalogBody);
$('modelDrawerClose').onclick=$('modelShade').onclick=()=>closeModelDetails();
$('models').addEventListener('close',()=>{if(!$('models').open)closeModelDetails(false)});
function openModelEvals(e){
  evalTab=e.category==='policy'?'policies':'models';
  if(e.checkpoint?.source)evalSource=e.checkpoint.source==='simulated'?'simulated':'physical';
  $('evalsOpen').click();
}
function messageForModels(message){
  if(!$('models').open){write('modelStatus',message);return}
  delete $('catalogStatus').dataset.offline;
  write(detailId?'modelFeedback':'catalogStatus',message);
}
function safeEndpointFields(e){
  const endpoint=$('endpoint').value.trim(),model=$('name').value.trim(),key_env=$('keyEnv').value.trim();
  const secret=/(?:\bsk-|bearer\s|(?:secret|token|key|authorization)\s*[:=]|-----BEGIN)/i;
  if([endpoint,model,key_env].some(s=>secret.test(s))||key_env&&!validVariable(key_env))throw Error('credentials');
  if(!allowedEndpoint(endpoint)||!/^[a-z0-9][a-z0-9_.:/-]{0,159}$/i.test(model))throw Error('fields');
  const preset=e.preset||(/^planner:preset:/.test(e.id)?e.id.split(':').at(-1):'custom');
  if(!['custom','anthropic','openai','openrouter'].includes(preset))throw Error('fields');
  return {preset,endpoint,protocol:$('protocol').value,model,key_env:key_env||null};
}
$('settings').onsubmit=event=>{
  event.preventDefault();
  const e=entries().find(x=>x.id===detailId&&x.id===$('settings').dataset.id);
  if(!e||!$('models').open||$('settings').hidden||$('saveModel').disabled)return;
  try{performModelAction(e,'save',false,safeEndpointFields(e))}
  catch(error){
    const reason=error.message==='credentials'?'Enter the variable name only. Set credentials on the station. Never paste keys here.':
      'Enter a model ID and a full HTTPS or local endpoint URL without credentials or query parameters.';
    messageForModels(reason);
  }
};
function catalogAction(id,act,b,quick=false){
  const e=entries().find(x=>x.id===id);
  if(!e||rowAction(e)!==act||b.disabled||!live||lost)return;
  if(act==='open_history'){$('historyOpen').click();return}
  if(act==='open_evals'){openModelEvals(e);return}
  if(act==='copy_key_name'){
    const key=e.requires.key_env;
    if(!navigator.clipboard?.writeText){messageForModels('Set '+key+' in the station environment.');return}
    navigator.clipboard.writeText(key).then(()=>{
      b.textContent='Copied ✓';setTimeout(()=>b.textContent=actionNames[act],1600);
    }).catch(()=>messageForModels('Set '+key+' in the station environment.'));
    return;
  }
  if(catalogBusy||busy||critical||stopping||moving||pending)return;
  if(act==='use_for_fast_check'){
    const method=fastMethod(e);
    if(!method)return;
    $('models').close();$('skillTabs').firstElementChild.click();
    panel('actions',true);resetFastCheck(method);loadSkills();
    $('fastBackend').focus({preventScroll:true});return;
  }
  if(act==='setup'){openModelDetails(id,b,true);return}
  if(isPlanner(e))performModelAction(e,act,quick);
}

// Only a station-confirmed selection may become the destination of a sharing grant.
function acceptSelection(reply,spec,id=''){
  if(!verifiedReply(reply,spec))throw Error('identity');
  selectedSpec={...spec};selectedId=id;
  verified=spec.model;modelReady=true;unavailableChoice='';
  syncChecked(reply);rememberChecked(spec);
  pill('model','Verified · in use',true);shareText();
}
function replaceEntry(next){
  if(!catalog||!stationEntries([next]).length)throw Error('entry');
  const i=catalog.entries.findIndex(e=>e.id===next.id);
  if(i===-1)catalog.entries.push(next);else catalog.entries[i]=next;
  catalogCache.clear();
}
function resetSelection(){
  clear();verified='';modelReady=false;selectedId='';
  write('modelName','Choose model');shareText();
}
function checkRecommended(){
  const e=quickEntries()[0];
  if(!e){panel('config',true);return}
  const act=rowAction(e);
  if(act==='check'||act==='use')performModelAction(e,act,true);
  else panel('config',true);
}
async function performModelAction(entry,act,quick,fields){
  if(!live||lost||busy||catalogBusy||stopping||moving||pending||critical)return;
  const epoch=actionEpoch,version=generation;
  const valid=()=>epoch===actionEpoch&&version===generation&&live&&!lost&&!critical&&!stopping;
  if(!isPlanner(entry)||fields&&entry.category!=='planner')return;
  const use=act==='use'||!modelReady||act==='save';
  let target=entry,selecting=false;
  catalogTicket++;catalogLoading=false;scanTicket++;scanPending=false;
  catalogBusy=busy=true;
  messageForModels(act==='use'?'Switching models…':act==='save'?'Saving endpoint…':'Checking '+entryName(entry)+'…');
  controls();
  try{
    if(fields){
      // Changing a binding invalidates the old destination even if its model ID is unchanged.
      if(samePlanner(entry)||samePlanner(fields))resetSelection();
      if(entry.legacy){
        if(fields.key_env)throw Error('legacy');
        target={...entry,...fields,state:'not_checked'};
      }else{
        const result=await post('catalog/endpoint',fields);
        if(!valid())return;
        target=result.entry||result;
        if(target.category!==entry.category||target.id!==entry.id||!samePlanner(target,fields))throw Error('identity');
        replaceEntry(target);
        if(entryState(target)==='key_not_set'||target.error_code==='endpoint_not_bound'){
          messageForModels(catalogLine(target));return;
        }
      }
    }
    if(!isPlanner(target)||!compatibleCamera(target)||target.scope?.motor_access===true)throw Error('entry');
    let spec=plannerSpec(target);
    if(!spec)throw Error('entry');
    if(act!=='use'){
      if(target.legacy){
        const checked=await post('model/check',spec,40000);
        if(!valid())return;
        if(!verifiedReply(checked,spec))throw Error('identity');
        syncChecked(checked);rememberChecked(spec);
      }else{
        const response=await post('catalog/check',{id:target.id},40000);
        if(!valid())return;
        const checked=response.entry||response;
        if(checked.id!==target.id||checked.category!==target.category||!samePlanner(checked,spec))throw Error('identity');
        replaceEntry(checked);target=checked;
        if(!['verified','in_use'].includes(checked.state)||!checked.checked_at||checked.scope?.motor_access===true)throw Error('check');
        if(!use){
          const status=await api('agent/model');
          if(!valid())return;
          syncChecked(status);
        }
      }
      if(!use){
        if(detailId===entry.id)openModelDetails(target.id,detailFocus);
        messageForModels(entryName(target)+' verified for comparison.');
        return;
      }
    }
    if(!valid()||moving||pending||!compatibleCamera(target))return;
    if(!target.legacy&&!target.actions?.includes('use'))throw Error('check');
    if(!samePlanner(target)||!modelReady||act==='save'){
      selecting=true;resetSelection();
      let saved=await post('model',target.legacy?spec:{id:target.id});
      if(!valid())return;
      if(saved.status==='unchecked'&&saved.model===spec.model&&saved.protocol===spec.protocol&&
          (saved.endpoint||'')===spec.endpoint){
        saved=await post('model/check',{},40000);
        if(!valid())return;
      }
      acceptSelection(saved,spec,target.id);
    }
    if($('models').open)$('models').close();
    panel('config',false);controls();
    if(!sharing)$('consent').focus({preventScroll:true});
  }catch(error){
    if(!valid())return;
    if(selecting){selectedSpec=null;resetSelection();pill('model','Unavailable')}
    const message=error.message==='credentials'||error.error_code==='key_in_request'?'Set credentials on the station. Never paste keys here.':
      error.message==='legacy'?'This station does not support named key variables.':
      error.message==='identity'?'The station did not verify this model and destination.':
      'Could not check this model. Check the station setup and retry.';
    if(quick&&!$('models').open)panel('config',true);
    messageForModels(message);
  }finally{
    if(generation===version){
      catalogBusy=busy=false;catalogChanged();controls();
      if(valid()&&!entry.legacy)loadCatalog();
    }
  }
}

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
function planState(camera=cameraState()){
  const run=current,plan=run?.plan;
  const armed=plan&&pending===run;
  const left=armed?Math.max(0,Math.ceil(plan.expires_at-Date.now()/1000)):0;
  const eligible=!!(live&&caps?.commissioned&&armed&&left&&!emptyPlan(plan)&&plan.executable&&
    run.guard_reasons?.length===0&&clearForPlan(caps.motion_gate,plan)&&!lost&&!moving&&!busy&&!stopping);
  const ready=eligible&&!waitingForFeedback()&&approvalCameraReady(camera);
  if(plan){
    const state=armed?(left?'armed':'expired'):run.state;
    $('deadline').dataset.state=state;
    $('deadline').classList.toggle('urgent',armed&&left<=7);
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
    if(!eligible)$('onSite').checked=false;
  }else $('onSite').disabled=true;
  if(pending&&!critical)verdict(pending,ready,eligible&&!ready);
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
  const scale=({m:1000,'rad/s':180/Math.PI,rad:180/Math.PI,radian:180/Math.PI,radians:180/Math.PI})[p.unit]||1;
  const unit=displayUnit(p.unit);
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
  if(p.min!=null&&p.max!=null)label.append(node('span',String(+(p.min*scale).toFixed(1)).replace('-','−')+' to '+String(+(p.max*scale).toFixed(1)).replace('-','−')+(unit==='°'?'':' ')+unit,'range'));
  return label;
}
const argumentValue=i=>i.type==='checkbox'?i.checked:i.type==='number'?i.valueAsNumber/Number(i.dataset.scale):i.value;
function toolLabel(t){
  const key=(typeof t==='string'?t:t.name).trim().toLowerCase().replace(/\s+/g,'_');
  const move=key.match(/^(left|right)_move_cartesian$/);
  return move?'Move '+move[1]+' tool':titleCase(key);
}
function displayUnit(unit){
  return ({m:'mm','rad/s':'°/s','deg/s':'°/s',rad:'°',radian:'°',radians:'°',deg:'°',degrees:'°',degree:'°'})[unit]||unit||'';
}
function unitText(text){
  return String(text).replace(/([−+-]?(?:\d*\.)?\d+)(?:\s*([–…])\s*([−+-]?(?:\d*\.)?\d+))?\s*(deg(?:rees?)?|rad(?:ians?)?)(\/s)?\b/gi,
    (_,start,join,end,unit,rate)=>{
      const convert=n=>String(+(Number(n.replace('−','-'))*(/^rad/i.test(unit)?180/Math.PI:1)).toFixed(1)).replace('-','−');
      return convert(start)+(join?join+convert(end):'')+'°'+(rate||'');
    });
}
function humanReason(raw){
  const text=unitText(raw);
  const gripper=/^(left|right) gripper absolute motor angle,\s*([+-]?\d+(?:\.\d+)?) closed,\s*([+-]?\d+(?:\.\d+)?) open\.?$/i.exec(text);
  if(gripper)return titleCase(gripper[1])+' gripper · '+unitText(gripper[2]+' rad closed to '+gripper[3]+' rad open');
  if(/\b(?:low|table)[ _-]+z\b/i.test(text.replaceAll('_',' '))){
    return 'Table clearance unknown · table height not reported';
  }
  return text.replace(/\bxyz delta in (?:the )?base frame\b/gi,'X, Y, Z change, orientation kept')
    .replace(/\bbase frame\b/gi,'robot coordinates')
    .replace(/\b(?:rad(?:ians?)?|deg(?:rees?)?)(\/s)?\b/gi,(_,rate)=>'°'+(rate||''));
}
function toolDescription(tool){
  const xyz=/\bxyz delta in (?:the )?base frame\b/i.test(tool.description||'');
  const description=xyz?'X, Y, Z change, orientation kept':humanReason(tool.description||'');
  if(description.startsWith(toolLabel(tool)+' · ')&&description.endsWith('° open'))return description;
  const bounds=toolRanges(tool);
  return [toolLabel(tool),description,xyz?bounds.replace(/ per axis$/,''):bounds].filter(Boolean).join(' · ');
}
function stationDescriptions(gate){
  const reports=Object.values(gate?.joint_diagnostics||{});
  const lines=[...caps.tools.map(t=>t.description),...reports.flatMap(r=>[r.detail,r.geometry?.detail]),
    ...(gate?.interlocks||[]),...(gate?.global_interlocks||[]),...Object.values(gate?.arm_interlocks||{}).flat(),
    ...(gate?.advisories||[]),...(gate?.recovery||[])].filter(s=>typeof s==='string'&&s&&s!==humanReason(s));
  show('stationDescriptions',lines.length>0);
  write('stationCopy',[...new Set(lines)].join('\n'));
}
function toolRanges(t){
  const ranges=new Set();
  for(const [key,p] of Object.entries(t.parameters||{})){
    if(p.min==null||p.max==null)continue;
    const scale=p.unit==='m'?1000:/^rad(ians?)?(\/s)?$/.test(p.unit)?180/Math.PI:1,unit=displayUnit(p.unit);
    const fmt=n=>String(+fixed(n*scale,1)).replace('-','−');
    const range=(p.min===-p.max?'±'+fmt(p.max):fmt(p.min)+'…'+fmt(p.max))+(unit==='°'?'':' ')+unit;
    ranges.add(/^d[xyz]$/.test(key)?range+' per axis':(Object.keys(t.parameters).length===1?'':parameterName(key,p.unit,t.name)+' ')+range);
  }
  return [...ranges].join(' · ');
}
const toolOption=t=>new Option(toolLabel(t),t.name);
function insertPrompt(text){
  if(!live||moving||stopping||busy||critical||pending)return;
  panel('actions',false);$('instruction').value=text;$('instruction').oninput();$('instruction').focus();
}
// Only the station supplies measurements. No decision result enters the plan pipeline.
const stationChecks=[
  {id:'ready',type:'bool',question:'ready'},
  {id:'fresh',type:'bool',question:'camera_fresh'},
  {id:'clear',type:'bool',question:'clearance_mm >= 15'}
];
const imageChecks=[
  {id:'visible',type:'bool',question:'Is the workspace visible?'},
  {id:'view',type:'choice',question:'How clear is the view?',options:['Clear','Partly blocked','Blocked']},
  {id:'sharpness',type:'score',question:'Image sharpness',low_anchor:'Blurred',high_anchor:'Sharp'}
];
const checkLabels={ready:'Station ready',fresh:'Camera fresh',clear:'Clearance ≥ 15 mm',
  visible:'Workspace visible',view:'View',sharpness:'Sharpness'};
const visionHelp='Install optional vision weights or use Telemetry.';
let fastEpoch=0,fastPending=false;
function resetFastCheck(method='telemetry'){
  fastEpoch++;fastPending=false;
  $('fastBackend').value=method;$('fastConsent').checked=false;
  show('fastAsk',false);write('fastOutput','');
  fastControls();
}
function fastControls(){
  const backend=$('fastBackend').value,camera=titleCase($('camera').value);
  const vision=backend==='clip'||backend==='vlm',server=backend==='local_logprobs';
  const local=server&&modelReady&&sharing&&verified&&verified===config().model&&
    config().protocol==='openai'&&[11434,8000,1234].some(port=>config().endpoint===localUrl(port));
  const locked=!live||lost||busy||moving||stopping||critical||!!pending||!!retry?.until||fastPending;
  $('fastAsk').disabled=locked;
  $('fastBackend').disabled=$('fastConsent').disabled=fastPending;
  $('fastCheck').disabled=locked||!$('camera').value||vision&&!$('fastConsent').checked||server&&!local;
  show('fastPermission',vision);show('fastSharing',server&&!local);
  const method=$('fastBackend').selectedOptions[0].text;
  write('fastScope','Let '+method+' check one image from the '+camera+' camera on this station.');
  write('fastHint',server&&!local?'Check a local server model and allow sharing first.':
    vision||server?'Visibility, obstructions and sharpness'+(server?' · '+camera+' image to '+modelDisplay(verified):''):
    'Readiness, camera freshness and clearance · No image');
}
function fastMeter(label,value,winner=false,score=false){
  const row=node('div','','fast-meter'),bar=node('meter');
  bar.value=value;bar.setAttribute('aria-label',label);
  row.append(node('span',label,winner?'winner':''),bar,node('b',score?value.toFixed(2):+(value*100).toFixed(1)+'%'));
  return row;
}
function fastResults(reply,queries,elapsed){
  const fragment=document.createDocumentFragment(),meta=node('div','','fast-meta');
  const timed=Number.isFinite(reply.latency_ms)&&reply.latency_ms>=0,ms=timed?reply.latency_ms:elapsed;
  meta.append(node('span',reply.calibrated===true?'No motor access':'Review only · No motor access'),node('span',formatLatency(ms,true)+(timed?'':' round trip')));
  fragment.append(meta);
  const preset=reply.preset_name??reply.preset;
  if(reply.calibrated===true||reply.calibrated==null&&preset){
    const chip=node('span',reply.calibrated===true?'Calibrated · review only':'Review preset','chip calibrated');
    if(typeof preset==='string')chip.title='Review preset · '+titleCase(preset.toLowerCase());
    fragment.append(chip);
  }
  const source=node('div','','fast-source');
  const cam=$('camera').value;
  const evidence=Object.values(reply.results||{}).find(r=>r?.reason==='camera_stale:'+cam);
  const state=cameraState(cam);
  if(state.stationStale||evidence||reply.results?.fresh?.value===false&&!reply.results.fresh.abstain){
    source.textContent='Station reports '+titleCase(cam)+' stale ('+ageWithLimit(state.stationAge)+')';
    fragment.append(source);
  }
  const unit=n=>Number.isFinite(n)&&n>=0&&n<=1;
  let unknown=0;
  const checks=document.createDocumentFragment(),reasons=new Set();
  for(const q of queries){
    const r=reply.results?.[q.id],label=node('div',checkLabels[q.id],'fast-label');
    if(!r||typeof r.abstain!=='boolean'||!unit(r.confidence))throw Error();
    checks.append(label);
    if(r.abstain||r.escalate_to||r.confidence<0.6){
      unknown++;label.append(node('strong',"Can't tell",'unknown'));
      const reason=feedbackLabel(r.reason)||(r.reason==='outside_calibration'?'This view is outside the calibrated range':
        r.reason==='insufficient_calibration'?'Insufficient calibration for this check':
        r.reason==='stale'?'Station feedback is stale':r.reason==='low_confidence'?'Low confidence':
        r.reason==='missing_image'?'No image available':/^(telemetry_)?blocked$/.test(r.reason)?'Station interlock active':
        q.id==='fresh'?'Telemetry has no camera timestamp':'No telemetry for this check');
      reasons.add(reason);checks.append(node('div',reason,'fast-meta'));
      continue;
    }
    if(q.type==='bool'&&typeof r.value==='boolean'&&unit(r.probability)){
      if(q.id==='fresh'&&!r.value)label.textContent='Camera fresh in telemetry';
      label.append(node('strong',r.value?'Yes':'No'));
      checks.append(fastMeter('Confidence',r.confidence));
    }else if(q.type==='choice'&&q.options.includes(r.choice)&&q.options.every(o=>unit(r.probabilities?.[o]))){
      label.append(node('strong',r.choice));
      for(const option of q.options)checks.append(fastMeter(option,r.probabilities[option],option===r.choice));
    }else if(q.type==='score'&&unit(r.score)){
      checks.append(fastMeter('Score',r.score,false,true));
    }else throw Error();
  }
  if(unknown===queries.length){
    fragment.append(node('div',"Can't tell · "+[...reasons].join(' · '),'fast-meta'));
  }else fragment.append(checks);
  $('fastOutput').replaceChildren(fragment);show('fastAsk',unknown>0);
}
$('fastBackend').onchange=()=>resetFastCheck($('fastBackend').value);
$('fastConsent').onchange=fastControls;
$('fastSharing').onclick=()=>{$('model').click()};
$('fastAsk').onclick=()=>{
  if($('fastAsk').disabled||$('fastAsk').hidden)return;
  const prompt='Describe the '+titleCase($('camera').value)+' camera view. What is visible, and what can’t be verified from this image?';
  insertPrompt(prompt);describeDraft=prompt;
};
$('fastCheck').onclick=async()=>{
  fastControls();
  if($('fastCheck').disabled)return;
  const backend=$('fastBackend').value,camera=$('camera').value,telemetry=backend==='telemetry';
  const epoch=++fastEpoch,version=generation,action=actionEpoch;
  const currentCheck=()=>epoch===fastEpoch&&version===generation&&action===actionEpoch&&camera===$('camera').value;
  const queries=telemetry?stationChecks:imageChecks;
  fastPending=true;fastControls();show('fastAsk',false);write('fastOutput','Checking…');
  try{
    if(backend==='clip'||backend==='vlm'){
      const grant=await post('consent',{decision_backend:backend,cameras:[camera],data:['jpeg','instruction','queries'],simulated:caps.simulated});
      if(!currentCheck())return;
      if(grant.cameras?.length!==1||grant.cameras[0]!==camera||grant.decision_backend!==backend||
        !$('fastConsent').checked||busy||pending||moving||stopping||critical){
        write('fastOutput','Camera sharing was not confirmed.');return;
      }
    }
    const start=performance.now();
    const reply=await post('decide',telemetry?{camera,queries}:{backend,camera,queries},telemetry?5000:40000);
    if(!currentCheck())return;
    if(reply.review_only!==true||reply.motor_access!==false||reply.simulated!==undefined&&reply.simulated!==caps.simulated)throw Error();
    if(['predicate','telemetry'].includes(reply.backend)){
      if(!telemetry){write('fastOutput',visionHelp);return}
    }else if(telemetry||reply.backend!==backend)throw Error();
    fastResults(reply,queries,performance.now()-start);
  }catch(e){
    if(currentCheck())write('fastOutput',!telemetry&&e.error_code==='model_unavailable'?visionHelp:
      e.status===404||e.status===405||e instanceof SyntaxError?'Fast check is unavailable on this station.':
      e.error_code==='consent_missing'?'Allow camera sharing for this check.':
      !telemetry&&e.status?visionHelp:'Could not verify this check. Try again.');
  }finally{
    if(epoch===fastEpoch){
      if(!currentCheck())resetFastCheck();
      else{fastPending=false;$('fastConsent').checked=false;fastControls()}
    }
  }
};
function copyRow(text){
  const row=node('div','','cmd');
  row.append(node('code',text),node('button','Copy','copy'));return row;
}
function showSkills(items,custom=[]){
  const rows=$('skillRows');rows.replaceChildren();
  for(const item of [...items,...custom]){
    if(!item.instruction)continue;
    const row=node('div','','skill-row'),b=node('button',custom.includes(item)?item.name:toolLabel(item.name));
    b.title=humanReason(item.instruction);b.append(node('span',humanReason(item.description||item.instruction),'hint'));
    b.onclick=handle(async()=>{
      if(busy||moving||stopping||pending||critical||!live)return;
      insertPrompt(item.instruction);
      if(item.kind==='describe')describeDraft=item.instruction;
      if(sharing&&modelReady)await submit();
    });
    row.append(b);
    if(custom.includes(item)){
      const edit=node('button','Edit','text-button');
      edit.onclick=()=>{
        const form=$('skillForm');
        form.dataset.id=item.id;form.dataset.kind=item.kind;
        $('skillName').value=item.name;$('skillDescription').value=item.description||'';
        $('skillInstruction').value=item.instruction;
        show('skillForm',true);show('newSkill',false);$('skillName').focus();
      };
      row.append(edit);
      const del=node('button','Delete','text-button');
      del.onclick=handle(async()=>{
        del.disabled=true;
        try{await api('agent/skills/'+encodeURIComponent(item.id),undefined,5000,'DELETE');
          if($('skillForm').dataset.id===item.id)$('cancelSkill').click();
          await loadSkills()}
        finally{del.disabled=false}
      });
      row.append(del);
    }
    rows.append(row);
  }
}
async function loadSkills(){
  if(!live)return;
  const version=generation;skillsAvailable=false;
  const builtins=[{name:'Inspect workspace',kind:'describe',instruction:'Describe the visible workspace without proposing motion.'},
    ...caps.tools.map(t=>({name:toolLabel(t),instruction:humanReason(t.description||toolLabel(t))})),
    ...(Array.isArray(caps.rollouts)?caps.rollouts:[]).filter(r=>r.instruction)];
  showSkills(builtins);write('skillStatus','');show('newSkill',false);
  $('agentHelp').replaceChildren(node('p',modeLabel()+' · '+(caps.commissioned?'Motion requires on-site confirmation and approval.':caps.simulated?'Approvals affect the simulation only.':'Review only. No motion available.')),
    node('small','HTTP · Read only'),...['capabilities','status','cameras'].map(path=>copyRow(base+'/v1/'+path)),
    node('small','Python SDK'),copyRow('from roborun_sdk.client import Robot\nrobot = Robot(api='+JSON.stringify(base)+')\nprint(robot.status())'),
    node('p','Model requests require a station session and explicit sharing consent.'));
  try{
    const result=await api('agent/skills');
    if(!Array.isArray(result.builtins)||!Array.isArray(result.custom))throw Error();
    skillsAvailable=true;showSkills(result.builtins,result.custom);show('newSkill',!$('skillList').hidden&&$('skillForm').hidden);
  }catch{if(generation===version)write('skillStatus','Station tools only. Custom skills unavailable.')}
}
$('cancelSkill').onclick=()=>{
  const form=$('skillForm');form.reset();delete form.dataset.id;delete form.dataset.kind;
  show('skillForm',false);show('newSkill',true);
};
$('newSkill').onclick=()=>{show('skillForm',true);show('newSkill',false);$('skillName').focus()};
$('skillForm').onsubmit=handle(async()=>{
  const form=$('skillForm'),save=form.querySelector('[type=submit]');
  if(!live||save.disabled)return;
  save.disabled=true;
  try{
    await post('skills',{name:$('skillName').value.trim(),description:$('skillDescription').value.trim(),instruction:$('skillInstruction').value.trim(),kind:form.dataset.kind||'task',id:form.dataset.id});
    $('cancelSkill').click();await loadSkills();
  }finally{save.disabled=false}
});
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
let listenTimer,scanNumber=0,signature='',cold=false,connecting=false;
function addressOf(value){
  const v=value.trim();
  try{return stationOrigin(/^\d{1,5}$/.test(v)?'http://127.0.0.1:'+v:/^(localhost|127\.0\.0\.1):/.test(v)?'http://'+v:v)}
  catch{throw Error('Enter a port on this computer, for example 18120.')}
}
function recentAddress(key){
  try{return addressOf(localStorage.getItem(key))}catch{return ''}
}
function startKind(kind){
  const robot=kind==='robot',local=!robot&&location.hostname==='127.0.0.1';
  for(const b of $('startKind').children)b.setAttribute('aria-pressed',b.dataset.kind===kind);
  write('cmdInstall',$('cmdInstall').dataset[robot?'robot':'sim']);
  write('cmdStart','roborun sim '+kind);show('startBox',!robot);
  write('startLabel',robot?'Start your project’s station, then enter its port under Other address.':'Start the station');
  write('installLabel',local?'If needed, install the simulation extra':'Install · Python 3.12');
  $('stepStart').parentNode.prepend($(local?'stepStart':'stepInstall'));
  $('url').placeholder='127.0.0.1:'+({arm:18120,rover:18121,robot:18130})[kind]+' or a port';
  localStorage.setItem('roborun.startKind',kind);
}
for(const b of $('startKind').children)b.onclick=()=>startKind(b.dataset.kind);
startKind(localStorage.getItem('roborun.startKind')||'arm');
document.addEventListener('click',async e=>{
  const b=e.target.closest('.copy');
  if(!b)return;
  const code=b.previousElementSibling;
  try{await navigator.clipboard.writeText(code.textContent)}
  catch{getSelection().selectAllChildren(code);b.textContent='Ctrl+C';return}
  b.textContent='Copied ✓';clearTimeout(b.timer);b.timer=setTimeout(()=>b.textContent='Copy',1600);
});
$('showAddress').onclick=()=>{show('station',true);$('url').focus()};
$('showStart').onclick=()=>show('start',$('start').hidden);
function connectAction(){
  return $('stations').querySelector('button:enabled')||(!$('start').hidden&&$('start').querySelector('.copy'))||$('showStart');
}
function stationRows(up,saved){
  const sig=JSON.stringify([live,lost,base,saved,up.map(({address,c})=>[address,c.profile,c.station_name,c.world,c.simulated,c.commissioned])]);
  if(sig===signature)return;
  signature=sig;
  const none=!up.length,rows=[];
  show('more',!none);show('start',none);show('startLead',none&&!live&&!critical);
  show('station',none||!!$('url').value);
  show('network',none&&location.hostname==='app.roborun.app');
  let primary=true;
  for(const [i,{address,c}] of up.entries()){
    const here=live&&!lost&&address===base;
    if(!i||up[i-1].c.simulated!==c.simulated)rows.push(node('small',c.simulated?'Simulations':'Robots'));
    const b=node('button','','station-entry'),name=profileName(c.display_name||c.profile);
    const port=':'+new URL(address).port;
    const chip=node('span',c.simulated?'Simulated':c.commissioned?'Commissioned':'Review only','chip');
    chip.dataset.mode=c.simulated?'sim':c.commissioned?'commissioned':'review';
    b.append(node('i','','dot good'),node('strong',name),node('span',port,'station-port'),chip,node('span',here?'Connected':'Connect','connect-pill'));
    b.disabled=here;
    if(!here&&primary){b.classList.add('primary');primary=false}
    b.onclick=handle(()=>{if(!here){$('url').value=address;return connect()}});
    rows.push(b);
  }
  if(!live&&!critical&&saved&&!up.some(x=>x.address===saved))
    rows.push(node('p','Station :'+new URL(saved).port+' stopped. Reconnects when it starts.','hint'));
  $('station').querySelector('button').classList.toggle('primary',primary);
  const refocus=$('connect').open&&($('stations').contains(document.activeElement)||document.activeElement.matches('#connect .copy,#connect h2,#connect .close,#showStart'));
  $('stations').replaceChildren(...rows);
  if(refocus)connectAction().focus({preventScroll:true});
  const recent=recentAddress('customStation');
  show('recentStation',recent&&!up.some(x=>x.address===recent));
  if(recent){
    write('recentStation','Recent · '+new URL(recent).host);
    $('recentStation').onclick=handle(()=>{$('url').value=recent;return connect()});
  }
}
async function scanOnce(){
  if(!$('connect').open||document.hidden||connecting)return;
  const version=generation,scan=++scanNumber,saved=recentAddress('station');
  const addresses=new Set(discoveryPorts.filter(Boolean).map(port=>'http://127.0.0.1:'+port));
  if(saved)addresses.add(saved);
  const found=await Promise.all([...addresses].map(async address=>{
    try{
      const r=await fetch(address+'/v1/capabilities',{cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(1800)});
      const c=r.ok?await r.json():null;
      if(agentStation(c)&&c.profile&&c.connected)return {address,c};
    }catch{/* Closed port. */}
  }));
  if(scan!==scanNumber||version!==generation||!$('connect').open||document.hidden||connecting)return;
  const up=found.filter(Boolean).sort((a,b)=>Number(b.address===base)-Number(a.address===base)||a.c.simulated-b.c.simulated);
  stationRows(up,saved);
  const target=up.find(x=>x.address===saved)||(cold&&!saved&&up.length===1&&up[0]);
  cold=!up.length;
  if(!live&&!critical&&!$('url').value&&target){
    write('listenText','Found '+profileName(target.c.profile)+' · Connecting…');
    $('url').value=target.address;
    await connect().catch(notice);
  }
}
function discover(){
  clearInterval(listenTimer);signature='';cold=false;
  $('url').value='';write('listenText','Listening for local stations…');
  stationRows([],recentAddress('station'));
  scanOnce();listenTimer=setInterval(scanOnce,2500);
}
$('connect').onclose=()=>{if(!$('connect').open){scanNumber++;clearInterval(listenTimer)}};
document.addEventListener('visibilitychange',scanOnce);
$('connect').onkeydown=e=>{
  if(e.key==='Enter'&&e.target.matches('h2,dialog')){
    e.preventDefault();$('stations').querySelector('button:not(:disabled)')?.click();
  }
};

let generation=0, sharing=false, frameBusy=false, polling=false;
$('url').value=query.get('station')||'';
show('history',location.hostname==='app.roborun.app');

async function api(path,body,timeout=5000,method=body?'POST':'GET',cache=null) {
  const version=generation;
  const headers={};
  if(cache?.etag)headers['If-None-Match']=cache.etag;
  if(session) headers['X-RoboRun-Session']=session;
  if(method!=='GET' && (base?.includes('/k/')||new URL(base).port==='8120'||!agentStation(caps)))throw Error('Read-only station.');
  if(body) headers['Content-Type']='application/json';
  const response=await fetch(base+'/v1/'+path,{
    method,headers,body:JSON.stringify(body),credentials:'omit',
    cache:cache?'no-cache':'no-store',redirect:'error',targetAddressSpace:'loopback',signal:AbortSignal.timeout(timeout)
  });
  if(version!==generation)throw Error('Station changed.');
  if(cache){
    if(response.status===304&&cache.etag){cache.unchanged=true;return null}
    cache.received=response.headers.get('ETag');
  }
  const result=response.status===204?{}:await response.json().catch(()=>{
    throw Object.assign(Error('Invalid station response.'),{status:response.status});
  });
  if(version!==generation) throw Error('Station changed.');
  if(!response.ok){
    const {error_code,readiness_reason,validation_error,diagnostic,image_sent}=result;
    throw Object.assign(Error(result.error||'Request failed.'),{status:response.status,error_code,readiness_reason,validation_error,diagnostic,image_sent});
  }
  contact=new Date();
  return result;
}
const post=(name,b={},timeout)=>api('agent/'+name,b,timeout);
function renderNotice(){
  const covered=!$('activity').hidden&&$('activity').hasAttribute('data-blocked');
  const relevant=waitingForFeedback()||$('pose').hidden||warning.includes('Motion blocked');
  $('poseOpen').classList.toggle('attention',!!warning);
  const showWarning=live&&!retry&&!covered&&relevant&&!critical&&!moving&&!stopping&&warning&&warning!==dismissed;
  $('noticeBar').classList.toggle('camera-hold',!!cameraHold()&&caps.connected===false);
  show('noticeBar',showWarning);
  write('notice',showWarning?warning:'');
  show('dismiss',!waitingForFeedback());
}
function emergency(enabled){
  critical=enabled;
  if(enabled){pending=null;cancelRetry();pill('robot','Stop not confirmed')}
  else if(live)pill('robot',lost?'Connection lost':waitingForFeedback()?'Waiting':'Connected',!lost&&!waitingForFeedback());
  requestAnimationFrame(bannerHeight);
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
  if(!$('actions').hidden)write('skillStatus',errorText);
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
    if(critical){state='Stop not confirmed';ok=false}
    const tone=ok?'good':state==='Offline'?'':'warn';
    setDot('stationDot',tone);
    write('connection',state==='Connected'?'Live':state);
    $('connection').className=tone;
    $('robot').toggleAttribute('data-feedback-stale',state==='Feedback stale'||state==='Camera stale');
    $('robot').setAttribute('aria-label','Station · '+$('profile').textContent+' · '+$('connection').textContent);
  }else{
    if(ok&&verified)write('modelName',modelDisplay(verified));
    $('modelName').classList.toggle('hint',!ok);
    state=({Unchecked:'Model not checked yet','Not checked':'Model not checked yet',Unsaved:'Unsaved changes',
      Unavailable:isCodex()?'Model unavailable — check Codex sign-in on the station':'Model unavailable'})[state]||state;
    $('model').title=state;
    if(!errorText)write('modelStatus',ok?'Verified · in use':state);
  }
}
function updateSharing(){
  const visible=live&&modelReady&&!sharing&&$('config').hidden&&!moving&&!stopping&&!critical&&!pending&&!busy;
  if($('shareBar').hidden===!!visible){show('shareBar',visible);resizeInput()}
}
let approvalTimer,missedApproval;
function approvalCameraReady(view){
  // Only an attested primary image and this camera's station sample count.
  // Another camera can keep the station ready while this one is stale.
  return live&&!lost&&stamp>0&&freshAge(view.stationAge)&&
    cameraReady({named:view.id,failedAt:0},view);
}
function approvalView(view){
  clearTimeout(approvalTimer);
  const visible=pending&&!$('approve').hidden;
  const fresh=visible&&approvalCameraReady(view);
  if(fresh||pending!==missedApproval)missedApproval=null;
  const note=!visible||fresh?'':missedApproval?
    'Selected camera is stale. Wait for a fresh frame before approving.':
    titleCase(view.id)+' camera is stale — waiting for a fresh frame to approve.';
  if($('approvalNote').textContent!==note)write('approvalNote',note);
  show('approvalNote',!!note);
  if(pending)provenance(pending,view);
  if(fresh){
    // Expire the button even if the next frame and status poll are both late.
    const due=view.now+(browserLimit()-view.elapsed)*1000;
    approvalTimer=setTimeout(controls,Math.max(1,Math.ceil(due-performance.now())));
  }
  return fresh;
}
function controls(){
  const camera=cameraState(),elapsed=camera.elapsed*1000,failed=camera.failed;
  if(!lastFrame)freshFramesNeeded=0;
  else if(!freshFramesNeeded&&(!freshAge(camera.elapsed)||camera.stale&&!camera.stationStale))freshFramesNeeded=2;
  refreshRetry(camera);
  const fresh=live&&!lost&&!failed&&elapsed<3000&&lastFrame>0;
  const locked=busy||moving||stopping||critical;
  const waiting=waitingForFeedback();
  const ready=planState(camera);
  platformControls(locked,fresh);
  if(!$('actions').hidden)fastControls();
  const hold=holdDraft($('instruction').value);
  const queue=hold&&(waiting||camera.stale)&&live&&!lost;
  const questions=caps?.describe_allowed!==false&&caps?.scene_allowed!==false;
  if($('questionsOnly').hidden===waiting){show('questionsOnly',waiting);resizeInput()}
  $('questionsOnly').title=feedbackReason(camera)+' · Open Diagnostics';
  show('askQuestion',!!retry?.held&&questions);
  $('askQuestion').disabled=locked||!fresh||!sharing||!modelReady||!!pending||!questions;
  $('send').disabled=!!pending||!fresh||!sharing||!modelReady||locked||!!retry?.until||
    waiting&&!hold&&!questions;
  show('send',!moving&&!stopping);show('composerStop',live&&(moving||stopping));
  $('send').title=stopping?'Stopping':moving?'Executing':queue?'Hold until feedback returns':waiting?'Ask a question':'Send';
  $('take').disabled=$('quickTake').disabled=$('reviewCorrection').disabled=!fresh||locked||waiting;
  $('requestPreview').disabled=!fresh||locked||waiting||!!pending;
  $('reject').disabled=!live||locked||!pending;
  const viewReady=approvalView(camera);
  $('approve').disabled=$('approve').hidden||!viewReady||waiting||locked||!pending||(caps?.commissioned&&(!ready||!$('onSite').checked));
  $('camera').disabled=locked;
  document.querySelector('.camera-menu').hidden=$('camera').options.length<=3;
  $('model').disabled=live&&(critical||lost);
  for(const tile of $('tiles').querySelectorAll('.camera-tile'))tile.disabled=locked||tile.classList.contains('offline');
  updateCatalogControls(locked);
  $('consent').disabled=$('modelConsent').disabled=locked||!modelReady||!live;
  $('modelConsent').checked=$('consent').checked;
  show('modelShare',live&&modelReady);
  updateSharing();renderNotice();
  show('activityClose',!locked&&!pending);
  poseStatus(camera);
  $('stop').disabled=!live;
  for(const button of document.querySelectorAll('.stop-button')){
    button.disabled=!live;button.classList.toggle('stopping',stopping);
    if(button!==$('stop'))button.lastChild.textContent=critical?'Retry Stop':stopping?'Stopping…':'Stop';
  }
  write('stopText',critical?'Retry Stop':stopping?'Stopping…':'Stop');
  $('telemetryOpen').disabled=!live&&$('monitor').hidden;
  $('historyOpen').disabled=!live;
  show('operatorOpen',live&&caps?.commissioned);
  for(const b of document.querySelectorAll('[data-open]')){
    const trigger=$(b.dataset.open);
    b.hidden=trigger.hidden;b.disabled=trigger.disabled;
    b.parentNode.hidden=!live;
  }
  for(const tab of document.querySelectorAll('[role=tab]')){
    const chosen=tab.getAttribute('aria-pressed')==='true';
    tab.setAttribute('aria-selected',chosen);tab.tabIndex=chosen?0:-1;
  }
  const stale=!fresh||camera.stale;
  const state=lost?'Connection lost':live?(camera.stationStale?'Station: stale':stale?'Stale':'Live'):($('monitor').hidden?'Offline':'Read-only');
  const ageText=camera.stationStale?ageWithLimit(camera.stationAge):
    camera.recovering?'confirming · limit '+limitLabel(browserLimit()):
    stale?ageWithLimit(camera.age,browserLimit()):ageLabel(camera.age);
  const retained=live&&!lost&&lastFrame>0&&elapsed<5000&&(failed||elapsed>=1000);
  write('fresh',contact?state+' · '+(camera.recovering?'':'Frame age ')+ageText+' · Last contact '+ago((Date.now()-contact)/1000):'');
  show('image',fresh||retained);show('empty',!fresh&&!retained);
  $('image').classList.toggle('last-frame',!!retained);
  write('empty',lost?'Connection lost'+(lastFrame?' · Last frame '+ago(elapsed/1000):''):live?(failed?'Camera offline':'Waiting for a verified frame…'):$('monitor').hidden?'Connect a station to see its cameras':'Read-only · Open Diagnostics for status');
  setDot('feedDot',stale?'warn':'good');
  write('cameraName',$('camera').value);
  if(lost||critical)write('feed-age',lost?'Connection lost':'Stop not confirmed');
  else if(camera.stationStale||stale&&!retained&&!failed&&lastFrame){
    $('feed-age').replaceChildren(state,node('span',' · ','feed-divider'),node('span',ageText,'feed-clock'));
  }else write('feed-age',retained?'Last frame · '+ageLabel(elapsed/1000)+' ago':failed?'Offline':lastFrame?state+' · '+ageText:'Waiting');
  const note=retained&&camera.stationStale&&!critical;
  show('frameNote',note);
  if(note)write('frameNote','Last frame · '+ageLabel(elapsed/1000)+' ago');
  if(retained)setDot('feedDot','warn');
  if(retry?.revision)$('retryAsk').disabled=$('send').disabled||waiting;
  if(critical)setDot('feedDot','warn');
  const reviewing=pending;
  const prompt=live&&!sharing&&!critical&&!moving&&!stopping&&!reviewing;
  $('caption').disabled=!prompt||!!retry?.until;
  const suggested=live&&!modelReady?quickEntries()[0]:null;
  const model=modelReady?modelDisplay(verified):suggested?entryName(suggested):'a model';
  const expired=$('answer').hasAttribute('data-expired');
  if(expired&&$('answer').dataset.expired!==String(modelReady)+'/'+sharing){
    $('answer').dataset.expired=String(modelReady)+'/'+sharing;expiryCopy();
  }
  const hint=critical?'Esc retries Stop':moving||stopping?'Esc stops':retry?.until?retryMessage(retry):reviewing?'Review the proposal':
    !modelReady?'Check '+model+' to start':!sharing?'Allow sharing with '+model+' to start':
    waiting||queue?feedbackReason(camera)+'. '+(!$('askQuestion').hidden&&!$('askQuestion').disabled?'Questions work. Motion waits.':queue?'Motion waits.':questions?'Visual questions only.':'Requests wait.'):'Enter to send · Esc stops';
  write('caption',hint.includes(model)?hint:hint+' · '+model);
  $('caption').title=$('caption').textContent;
  show('firstLoop',live&&!(modelReady&&sharing)&&!locked&&!loopComplete&&!pending&&$('activity').hidden&&$('shareBar').hidden);
  [...$('firstLoop').children].forEach((el,i)=>el.classList.toggle('active',i===(!modelReady?0:!sharing?1:2)));
}
function clear(){
  resetFastCheck();
  cancelRetry();clearComparison();
  sharing=false;pending=null;
  $('consent').checked=false;
  $('onSite').checked=false;
  show('decision',false);
  controls();
}
function shareText(){
  const describe=(...lines)=>{for(const id of ['sharing','modelSharing'])$(id).replaceChildren(...lines.map((line,i)=>node(i?'span':'strong',line)))};
  if(!verified){
    describe('Configure a model first to preview what will be shared.');
    return;
  }
  const source=caps.measurement_source==='fixture'?'Simulated owner':caps.simulated?'Simulation':'Real robot';
  const active=entries().find(e=>isPlanner(e)&&samePlanner(e));
  const destination=isCodex()?'OpenAI':loopback(config().endpoint)?'This computer':active?.image_destination||config().endpoint;
  const name=modelDisplay(verified);
  describe('Share with '+name+' · '+friendlyDestination(destination),
    source+' · One '+titleCase($('camera').value)+' image, camera ID, provenance, instruction, tools and response format per request. This session only. Stop clears sharing.');
  $('sharing').replaceChildren('Share one '+titleCase($('camera').value)+' image per request with ',
    name.length<=22?node('span',name,'share-name'):name,' · '+friendlyDestination(destination));
  $('sharing').title=$('modelSharing').innerText||destination;

}
$('robot').onclick=()=>{openDialog('connect');discover()};
$('model').onclick=$('configure').onclick=()=>{
  if(!live){$('robot').click();return}
  write('modelStatus',modelReady?'Verified · in use':$('model').title);
  panel('config',$('config').hidden);controls();
};
async function check(){
  const epoch=actionEpoch, station=generation;
  busy=true;modelReady=false;verified='';controls();pill('model','Checking');
  try{
    const m=await post('model/check',{},isCodex()?40000:8000);
    if(epoch!==actionEpoch||station!==generation)return;
    modelReady=verifiedReply(m,config());
    if(modelReady){verified=m.selected_model||m.model;
      const spec={...config(),model:verified};
      syncChecked(m);rememberChecked(spec);unavailableChoice=''}
    else {unavailableChoice=modelKey(config());checkedModels.delete(modelKey(config()))}
    if(!modelReady)notice(m.diagnostic||(isCodex()?'Check Codex sign-in and model access.':'Check the model ID and inference URL.'));
    if(!modelReady)panel('config',true);
  }finally{
    if(station===generation){
      busy=false;
      pill('model',modelReady?'Ready · '+modelDisplay(verified):'Unavailable',modelReady);
      shareText();controls();
    }
  }
}
$('modelConsent').onchange=()=>{ $('consent').checked=$('modelConsent').checked;$('consent').dispatchEvent(new Event('change')) };
$('consent').onchange=handle(async()=>{
  const epoch=actionEpoch,version=generation;
  const cameras=$('consent').checked?[$('camera').value]:[];
  clear();$('consent').checked=!!cameras.length;busy=true;controls();
  try{
    const c=await post('consent',{cameras,data,model:config(),simulated:caps.simulated});
    sharing=$('consent').checked=epoch===actionEpoch&&c.cameras.includes($('camera').value);
  }finally{
    if(version===generation){
      busy=false;$('consent').checked=sharing;
      if(sharing){panel('config',false);$('instruction').focus()}
      controls();
    }
  }
});
$('camera').onchange=handle(async()=>{
  const version=generation;
  lastFrame=stamp=0;busy=true;clear();show('correct',false);
  catalogTicket++;catalogHiddenTicket++;catalogLoading=false;catalog=null;
  renderCameras();catalogChanged();shareText();
  try{await post('consent',{cameras:[],data})}
  finally{if(version===generation){busy=false;controls();frame();loadCatalog()}}
});
// Only one thumbnail request at a time. The primary never waits on it.
const thumbnails=new Map(), proofs=new Map();
const defaultPipMs=2300;
let thumbnailBusy=false,nextTile=0,pipRtt=0,pipTimer;
// Only a small, labeled preview survives a reload in this tab. It cannot renew
// a camera stamp, satisfy a readiness check, or be submitted as a capture.
const tileCacheKey='roborun.reload-tiles',previewLifetime=30000;
const tileScope=()=>JSON.stringify([base,caps?.instance,caps?.profile,caps?.simulated]);
let reloadTiles;
try{
  const saved=sessionStorage.getItem(tileCacheKey);
  sessionStorage.removeItem(tileCacheKey);
  if(saved&&performance.getEntriesByType('navigation')[0]?.type==='reload')reloadTiles=JSON.parse(saved);
}catch{/* A private tab may block storage. */}
function rememberTiles(){
  if(!live||lost||critical||!caps?.instance)return;
  const images=[],now=Date.now();
  for(const [id,{img,tile,last,stamp,cached,previewAt}] of thumbnails){
    if(tile.classList.contains('offline')||!img.naturalWidth||!img.complete)continue;
    if(!cached&&(!stamp||!last))continue;
    // Keep the original age across quick successive reloads. A tile hidden by
    // the normal preview timeout may still have a usable, labeled image.
    const at=cached?previewAt:Math.min(previewAt??now,now-(performance.now()-last));
    if(!Number.isFinite(at)||at>now||now-at>=previewLifetime)continue;
    try{
      const canvas=document.createElement('canvas'),scale=Math.min(1,280/img.naturalWidth,210/img.naturalHeight);
      canvas.width=Math.round(img.naturalWidth*scale);canvas.height=Math.round(img.naturalHeight*scale);
      canvas.getContext('2d').drawImage(img,0,0,canvas.width,canvas.height);
      images.push([id,canvas.toDataURL('image/jpeg',.78),at]);
    }catch{/* An unreadable preview must not discard the other cameras. */}
  }
  try{
    if(images.length)sessionStorage.setItem(tileCacheKey,JSON.stringify({scope:tileScope(),images}));
  }catch{/* The next page can always wait for new frames. */}
}
// Browser-initiated reloads can skip the Navigation API's navigate event.
let leavingTab=false;
window.navigation?.addEventListener('navigate',event=>{
  leavingTab=event.navigationType!=='reload';
  event.signal.addEventListener('abort',()=>{leavingTab=false},{once:true});
});
window.addEventListener('pagehide',event=>{if(!leavingTab&&!event.persisted)rememberTiles()});
function restoreTiles(){
  const saved=reloadTiles;
  if(!saved)return;
  reloadTiles=null;
  if(!caps.instance||saved.scope!==tileScope()||!Array.isArray(saved.images))return;
  const later=[],now=Date.now();
  for(const item of saved.images){
    if(!Array.isArray(item))continue;
    const [id,src,at=saved.at]=item,entry=thumbnails.get(id);
    if(!Number.isFinite(at)||at>now||now-at>=previewLifetime||id===$('camera').value)continue;
    if(!/^data:image\/jpeg;base64,[A-Za-z0-9+/=]+$/.test(src)||entry?.stamp)continue;
    if(!entry||entry.tile.classList.contains('offline')){later.push(item);continue}
    entry.cached=true;entry.previewAt=at;entry.img.src=src;entry.img.hidden=false;
    updateTile(id,entry);
  }
  if(later.length)reloadTiles={scope:saved.scope,images:later};
}
function scheduleThumbnail(delay=defaultPipMs){
  clearTimeout(pipTimer);
  pipTimer=setTimeout(refreshThumbnail,delay);
}
function dropTiles(){
  pipRtt=nextTile=0;scheduleThumbnail();
  for(const {img} of thumbnails.values())URL.revokeObjectURL(img.src);
  thumbnails.clear();proofs.clear();$('tiles').replaceChildren();
}
function updateTile(id,entry){
  const {tile,img,toggle}=entry,offline=tile.classList.contains('offline');
  const cached=entry.cached&&!offline;
  const waiting=!offline&&!cached&&(img.hidden||!entry.last);
  tile.classList.toggle('cached',!!cached);
  const dim=tile.classList.contains('dark'),camera=cameraState(id),stale=camera.stationStale;
  const collapsed=!offline&&(waiting||dim)&&!entry.expanded;
  tile.classList.toggle('waiting',waiting);
  tile.classList.toggle('expanded',!!entry.expanded);
  tile.parentElement.classList.toggle('compact-tile',collapsed);
  toggle.hidden=offline||!waiting&&!dim&&!entry.expanded;
  toggle.textContent=entry.expanded?'Collapse':'Show anyway';
  toggle.setAttribute('aria-pressed',String(!!entry.expanded));
  const state=lost?'Connection lost':offline?'Offline':stale?'Station: stale · '+ageWithLimit(camera.stationAge):cached?'Last frame':waiting?'Waiting':dim?'Dark':'';
  tile.classList.toggle('station-stale',stale);
  tile.querySelector('.tile-label').textContent=titleCase(id)+(state?' · '+state:'');
}
function renderCameras(){
  const selected=$('camera').value;
  write('capture',[proofs.get(selected)||'Waiting for a verified frame.',...Array.from(proofs,([id,text])=>id===selected?'':text)].filter(Boolean).join('\n'));
  const others=caps.cameras.filter(c=>c.id!==selected);
  for(const [id,{tile,img}] of thumbnails){
    if(!others.some(c=>c.id===id)){
      URL.revokeObjectURL(img.src);tile.parentElement.remove();thumbnails.delete(id);
    }
  }
  others.sort((a,b)=>Number(a.state==='failed')-Number(b.state==='failed'));
  for(const c of others){
    if(!thumbnails.has(c.id)){
      const tile=node('button','','camera-tile'),img=new Image();
      img.alt='';img.hidden=true;
      tile.append(img,node('span',c.id,'tile-label'));
      tile.onclick=()=>{
        if($('camera').disabled||tile.disabled)return;
        $('camera').value=c.id;$('camera').dispatchEvent(new Event('change'));
      };
      const wrap=node('div','','pip'),toggle=node('button','Show anyway','show-feed');
      const entry={tile,img,toggle,stamp:0,last:0};
      toggle.onclick=()=>{entry.expanded=!entry.expanded;updateTile(c.id,entry)};
      thumbnails.set(c.id,entry);wrap.append(tile,toggle);$('tiles').append(wrap);
    }
    const entry=thumbnails.get(c.id);
    const offline=lost||c.state==='failed';
    if(c.width&&c.height)entry.tile.style.setProperty('--cam-ar',c.width+'/'+c.height);
    entry.img.onload=()=>{
      entry.tile.style.setProperty('--cam-ar',entry.img.naturalWidth+'/'+entry.img.naturalHeight);
      const canvas=document.createElement('canvas');canvas.width=canvas.height=8;
      const ctx=canvas.getContext('2d');if(!ctx)return;
      ctx.drawImage(entry.img,0,0,8,8);
      const pixels=ctx.getImageData(0,0,8,8).data;
      let light=0;
      for(let i=0;i<pixels.length;i+=4)light+=.2126*pixels[i]+.7152*pixels[i+1]+.0722*pixels[i+2];
      entry.tile.classList.toggle('dark',light/64<26);
      updateTile(c.id,entry);
    };
    entry.tile.classList.toggle('offline',offline);
    entry.tile.title=c.id+(offline?' · Offline':' · Switch camera');
    if(offline)entry.cached=false;
    if(offline||(!entry.cached&&!entry.held&&performance.now()-entry.last>12000))entry.img.hidden=true;
    updateTile(c.id,entry);
  }
  restoreTiles();
}
function refreshThumbnail(){
  if(!live||lost||document.hidden||!lastFrame||performance.now()-lastFrame+frameAge>750)return scheduleThumbnail();
  if(thumbnailBusy||frameBusy)return scheduleThumbnail(100);
  const choices=[...thumbnails].filter(([,entry])=>!entry.tile.classList.contains('offline'));
  if(!choices.length)return scheduleThumbnail();
  frame(choices[nextTile++%choices.length][0]);
}
async function frame(secondary){
  const cam=secondary||$('camera').value, entry=secondary&&thumbnails.get(cam);
  if(!live||lost||!cam||caps.cameras.some(c=>c.id===cam&&c.state==='failed')||(secondary?!entry||thumbnailBusy:frameBusy))return;
  if(entry)thumbnailBusy=true;else frameBusy=true;
  const version=generation,started=performance.now();
  const query=entry?'?pip=1&rtt_ms='+pipRtt:'';
  let url,interval,received;
  try{
    const response=await fetch(base+'/v1/cameras/'+encodeURIComponent(cam)+'.jpg'+query,{
      cache:'no-store',credentials:'omit',redirect:'error',targetAddressSpace:'loopback',
      priority:entry?'low':'high',signal:AbortSignal.timeout(entry?1250:2500)
    });
    if(version!==generation)return;
    const header=k=>response.headers.get('X-RoboRun-'+k);
    if(entry){
      const hint=Number(header('Pip-Interval-Ms'));
      if(Number.isFinite(hint)&&hint>0)interval=Math.max(250,Math.min(8000,hint));
      // A throttle response keeps the old proof and never renews frame freshness.
      entry.held=response.status===204;
      if(entry.held)return;
    }
    const captured=Number(header('Capture-Monotonic-Ns'));
    if(!response.ok||header('Frame-Redacted')!=='true'||header('Simulated')!==String(caps.simulated)||!(captured>(entry?entry.stamp:stamp)))return;
    const bytes=await response.arrayBuffer();
    if(entry)received=performance.now();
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
    if(target===$('image')){
      const aspect=img.naturalWidth/img.naturalHeight;
      target.style.setProperty('--ar',aspect);
      $('stage').style.setProperty('--feed-ar',aspect);
    }
    URL.revokeObjectURL(target.src);target.src=url;target.hidden=false;url=null;
    card.width=img.naturalWidth;card.height=img.naturalHeight;
    const calibration=typeof card.calibration==='string'?card.calibration:card.calibration?'metadata available':'unavailable';
    const proof=cam+' · '+img.naturalWidth+' × '+img.naturalHeight+' · '+(caps.simulated?'Rendered':(card.pose_verified?'Pose available':'Pose unverified')+' · Calibration '+calibration)+' · '+captured+' ns · SHA-256 '+digest;
    proofs.set(cam,proof);
    if(entry){entry.cached=false;entry.stamp=captured;entry.last=performance.now();entry.previewAt=Date.now()-age;return}
    // Only distinct, attested primary frames count toward recovery. A poll,
    // thumbnail or re-render cannot turn a stale preview green.
    if(!freshAge(age/1000))freshFramesNeeded=2;
    else if(freshFramesNeeded)freshFramesNeeded--;
    stamp=captured;lastFrame=performance.now();contact=new Date();frameAge=age;
    if($('telemetry').open)renderCameras();
    else write('capture',proof);
  }catch{
    if(entry)entry.held=false; // Let the usual age limit apply on transport failure.
  }
  finally{
    if(url)URL.revokeObjectURL(url);
    if(entry){
      thumbnailBusy=false;
      if(version===generation){
        const now=performance.now();
        pipRtt=Math.round((received??now)-started);
        scheduleThumbnail(interval??Math.max(0,defaultPipMs-(now-started)));
      }
    }else frameBusy=false;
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
function projection(points,left,top,width,height,minimum=.1,cap=Infinity){
  const range=i=>{
    const values=points.map(p=>p[i]);
    return [Math.min(...values),Math.max(...values)];
  };
  const [x0,x1]=range(0),[y0,y1]=range(1);
  const scale=Math.min(cap,width/Math.max(minimum,x1-x0),height/Math.max(minimum,y1-y0));
  const map=([x,y])=>[left+width/2+(x-(x0+x1)/2)*scale,top+height/2-(y-(y0+y1)/2)*scale];
  map.scale=scale;
  return map;
}
function jointData(t,arm,side){
  const limits=t.joints?.[side]||t.joint_limits?.[side]||caps.joint_limits?.[side]||t[side]?.joints||t.joints||t.joint_limits||caps.joint_limits||t;
  const checks=arm?.checks||[];
  return Array.from({length:Array.isArray(limits)?limits.length:limits.q?.length||7},(_,i)=>{
    const item={...checks[i],...limits?.[i]};
    const read=k=>item[k]??limits?.[k]?.[i]??t[k]?.[side]?.[i];
    const q=read('q')??item.encoder_rad,min=read('q_min'),max=read('q_max');
    if(![q,min,max].every(Number.isFinite)||max<=min)return null;
    const fraction=(q-min)/(max-min),margin=Math.min(fraction,1-fraction);
    const resting=margin>=0&&(item.role==='gripper'||!item.role&&item.unit==='m'&&margin===0&&/^(a|b|jaw|finger)/i.test(item.name||''));
    return {q,unit:item.unit,index:i+1,position:Math.max(0,Math.min(1,fraction)),
      distance:Math.abs(margin*(max-min))*(item.unit==='m'?1000:180/Math.PI),outside:margin<0,
      color:resting?'#aaa':margin<=.050001?'#f49898':margin<=.150001?'#e3b47c':'#aaa'};
  });
}
function limitText(j){
  const d=Math.round(j.distance);
  return 'J'+j.index+' · '+(j.distance===0?'at limit':(d||'<1')+(j.unit==='m'?' mm':'°')+(j.outside?' outside':' to limit'));
}
function jointStrip(joints,side){
  const strip=node('div','','joint-strip');
  strip.append(node('span','Joints'),...joints.map(track));
  strip.style.gridTemplateColumns='auto repeat('+joints.length+',minmax(0,1fr))';
  for(const j of joints){
    if(!j||j.color==='#aaa')continue;
    const label=node('span',titleCase(side)+' '+limitText(j),'joint-label');
    label.style.color=j.color;strip.append(label);
  }
  return strip;
}
function track(joint){
  const el=node('i','','joint-track');
  if(joint){
    el.style.setProperty('--position',joint.position*100+'%');
    el.style.color=joint.color;el.title=limitText(joint);
    el.dataset.level=joint.color==='#aaa'?'normal':joint.color==='#f49898'?'critical':'near';
  }else el.classList.add('unreported');
  return el;
}
function workspace(raw,side){
  const box=raw?.[side]??raw;
  if(!box)return null;
  const pairs=Array.isArray(box)?box:box.min&&box.max?[box.min,box.max]:[box.x,box.y,box.z];
  const axes=pairs.length===2&&pairs.every(p=>Array.isArray(p)&&p.length===3)?
    pairs[0].map((v,i)=>[v,pairs[1][i]]):pairs;
  if(axes.length===3&&axes.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)&&p[1]>p[0])){
    const corners=[axes.map(p=>p[0]),axes.map(p=>p[1])];
    return {axes,corners,nearest:p=>axes.flatMap(([lo,hi],i)=>[
      {margin:p[i]-lo,axis:i,value:lo},{margin:hi-p[i],axis:i,value:hi}
    ]).sort((a,b)=>a.margin-b.margin)[0]};
  }
  const polygon=box.polygon??box.polygon_xy??(pairs.length>3?pairs:null);
  if(!Array.isArray(polygon)||polygon.length<3||!polygon.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)))return null;
  const corners=polygon.map(([x,y])=>[x,y,0]);
  return {polygon:true,corners,nearest:([x,y])=>{
    let inside=false,best={margin:Infinity};
    corners.forEach(([a,b],i)=>{
      const [c,d]=corners[(i+1)%corners.length],u=c-a,v=d-b;
      if((b>y)!==(d>y)&&x<a+u*(y-b)/v)inside=!inside;
      const k=Math.max(0,Math.min(1,((x-a)*u+(y-b)*v)/(u*u+v*v||1)));
      const margin=Math.hypot(x-a-k*u,y-b-k*v);
      if(margin<best.margin)best={margin,index:i};
    });
    if(!inside)best.margin*=-1;
    return best;
  }};
}
function drawPose(t,gate){
  const run=pending||(moving?current:null);
  const {points,start,end,delta,label,projected,side,cm,deg}=motionInfo(run);
  const root=$('drawing'),base=t.base,arms=gate?.joint_diagnostics,tools=t.tool_pos_m;
  root.replaceChildren();
  $('poseGraphic').querySelector('.loupe')?.remove();
  $('poseViz').setAttribute('preserveAspectRatio','xMinYMid meet');
  $('poseViz').setAttribute('viewBox','0 0 288 150');
  const token=run?.id||'';
  $('poseViz').classList.toggle('preview-enter',!!token&&token!==$('poseViz').dataset.run);
  $('poseViz').dataset.run=token;
  const boxes=t.workspace_source==='render_footprint'?null:t.workspace_bounds_m??caps.workspace_bounds_m??gate?.workspace_bounds_m;
  write('geometryNote','Model geometry · not contact-verified'+(boxes?'':' · Workspace limits not reported'));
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
  function ruler(scale,x,y,rover=false,max=50){
    const m=snapScale(max/scale),w=m*scale;
    line([[x,y],[x+w,y]],white,{class:'metre','data-metres':m});
    add('text',{x,y:y-4},rover?(m>=1?m+' m':+(m*100).toPrecision(3)+' cm'):+(m*1000).toPrecision(3)+' mm');
  }
  if(base){
    const {x,y,yaw}=base;
    if(![x,y,yaw].every(Number.isFinite))return;
    use('roverGrid');
    trail.push([x,y]);if(trail.length>60)trail.shift();
    const target=Number.isFinite(cm)?[x+cm/100*Math.cos(yaw),y+cm/100*Math.sin(yaw)]:null;
    const region=workspace(boxes,'base');
    const coords=[...trail,...points,...(target?[target]:[])];
    const range=i=>Math.max(...coords.map(p=>p[i]))-Math.min(...coords.map(p=>p[i]));
    const scale=snapScale(Math.min(236/Math.max(.5,range(0)),100/Math.max(.5,range(1))));
    const mid=i=>Math.min(...coords.map(p=>p[i]))+range(i)/2;
    const project=([a,c])=>[144+(a-mid(0))*scale,75-(c-mid(1))*scale];
    const origin=project([x,y]);
    const at=(angle,d)=>[origin[0]+d*Math.cos(angle),origin[1]-d*Math.sin(angle)];
    const unsafe=target&&region?.polygon&&region.nearest(target).margin<0;
    const hue=unsafe?amber:purple;
    const glyph=(pos,angle,ghost)=>use('roverMark',0,0,{
      transform:'translate('+pos+') rotate('+(-angle*180/Math.PI)+')',
      class:ghost?'ghost rover-ghost':'rover',fill:ghost?'none':white,color:ghost?hue:target||Number.isFinite(deg)?'transparent':'#ffffff80',stroke:ghost?hue:'none',opacity:ghost ? .6 : 1});
    if(region?.polygon){
      const outline=region.corners.map(project),visible=outline.some(([u,v])=>u>=0&&u<=288&&v>=0&&v<=150);
      if(visible)add('path',{d:'M'+outline.join(' L')+' Z',class:'workspace',stroke:'#ffffff38','stroke-dasharray':'4 3',fill:'none'});
      const edge=region.nearest([x,y]);
      if(edge.margin<.03){
        line([outline[edge.index],outline[(edge.index+1)%outline.length]],amber,{class:'edge'});
        text(144,15,Math.round(Math.abs(edge.margin)*1000)+' mm '+(edge.margin<0?'outside':'to edge')).setAttribute('fill',amber);
      }
    }
    line(trail.map(project),'#ffffff59',{'stroke-dasharray':'1 4'});
    glyph(origin,yaw,false);
    if(target){
      line([origin,project(target)],purple,{class:'route forward','stroke-dasharray':'4 3'});
      glyph(project(target),yaw,true);
      if(unsafe){const [u,v]=project(target);text(u,v-10,'✕').setAttribute('fill',amber)}
    }else if(Number.isFinite(deg)){
      const angle=deg*Math.PI/180;
      const arc=Array.from({length:65},(_,i)=>at(yaw+i*angle/64,18));
      add('path',{d:'M'+arc.join(' L'),fill:'none',stroke:purple,class:'route turn','marker-end':'url(#arrow)'});
      glyph(origin,yaw+angle,true);
    }else if(points.length>1)vector(points.map(project));
    ruler(scale,10,141,true);
    return;
  }
  const endpoint=run?.plan?.expected_terminal_pose;
  const xyz=p=>Array.isArray(p)&&p.length===3&&p.every(Number.isFinite);
  const bodies=(arms?['right','left']:['left']).map(key=>{
    const a=arms?.[key],g=a?.geometry;
    const chain=t.link_points_m?.[key];
    const links=chain?.length===4&&chain.every(xyz)?chain:[];
    const target=!arms||key===(endpoint?.side||side);
    const pos=[links[3],t[key]?.tool_pos_m,tools?.[key],!arms&&tools,!arms&&start].find(xyz);
    const ghost=target?[endpoint?.tool_xyz_m,end].find(xyz):null;
    const box=workspace(boxes,key);
    return {key,a,g,links,pos,ghost,target,box,joints:jointData(t,a,key),mm:arms?clearance(g):pos?.[2]*1000};
  });
  // A shared placeholder position cannot locate two tools. Preserve their
  // independent heights and leave XY unmeasured in this case.
  if(arms&&bodies.every(v=>!v.links.length&&v.pos)&&
    bodies[0].pos.slice(0,2).every((n,i)=>n===bodies[1].pos[i])){
    for(const body of bodies)body.pos=null;
  }
  const reference=bodies.find(v=>v.pos&&Number.isFinite(v.mm));
  const table=t.table_z_m??(reference?reference.pos[2]-reference.mm/1000:0);
  for(const v of bodies){
    v.point=v.pos||[0,v.key==='right'?-.15:.15,table+(v.mm||0)/1000];
    if(!v.pos&&v.target&&v.ghost&&delta&&Number.isFinite(v.mm)&&!run?.plan?.rollout_id)
      v.ghost=[v.point[0],v.point[1],v.point[2]+delta[2]/1000];
  }
  if(arms&&bodies.some(v=>!v.pos))$('geometryNote').append(' · Hollow markers show height only');
  const all=bodies.flatMap(v=>[...v.links,v.point,...(arms?[]:v.box?.corners||[])]);
  const ends=bodies.filter(v=>v.ghost).map(v=>v.ghost);
  const horizontal=p=>p[arms?1:0],front=p=>[horizontal(p),p[2]],top=p=>[-p[1],p[0]];
  const width=arms?176:288;
  const loupe=!!label&&bodies.some(v=>v.target&&v.ghost);

  const bounds=[...all,...ends].map(front);
  bounds.push([bounds[0][0],table],[bounds[0][0],table-.035]);
  // Fit a shorter pair of views when a proposal shares the rail.
  const chartH=arms&&run&&matchMedia('(min-width:1200px) and (max-height:980px)').matches?96:150;
  const frontBox=[bounds,arms?20:42,26,width-(arms?90:84),chartH-50];
  const planBox=[[[0,0],...[...all,...ends].map(top)],194,32,84,chartH-64];
  const shared=arms?Math.min(projection(...frontBox).scale,projection(...planBox).scale):Infinity;
  const elevation=projection(...frontBox,.1,shared),planView=projection(...planBox,.1,shared);
  const project=p=>elevation(front(p)),overhead=p=>planView(top(p));
  const tableY=elevation([0,table])[1],limit=elevation([0,table-.035])[1];
  function plate(x,w,name){
    add('rect',{x,width:w,height:chartH,rx:9,fill:'#ffffff06',stroke:'#ffffff14'});
    add('rect',{x:x+3,y:3,width:46,height:17,rx:5,fill:'#262626cc'});
    add('text',{x:x+5,y:17},name);
  }
  plate(0,width,arms?'FRONT':'SIDE');
  add('rect',{y:tableY,width,height:chartH-tableY,fill:'url(#hatch)'});
  add('path',{d:'M0 '+tableY+'h'+width,stroke:'#ffffff50'});
  if(arms){
    plate(184,104,'PLAN');
    const plateWidth=54;
    const plateX=width-plateWidth;
    add('path',{d:'M0 '+limit+'H'+(plateX-6),fill:'none',stroke:amber,'stroke-dasharray':'3 3',opacity:.65});
    add('rect',{class:'limit-plate',x:plateX,y:limit-10,width:plateWidth,height:20,rx:5,fill:'#232325'});
    add('text',{x:width-4,y:limit+4,'text-anchor':'end',fill:amber},'−35 mm');
    if(bodies.every(v=>v.links.length))line(bodies.map(v=>project(v.links[0])));
  }
  ruler(elevation.scale,8,chartH-4);
  if(arms)ruler(planView.scale,194,chartH-4);
  const labels=[],alerts=[];
  function boundary(body,map,indices){
    const {box,pos}=body;
    if(!box||box.polygon&&map!==overhead)return;
    const near=pos&&box.nearest(pos);
    let corners=box.corners;
    if(!box.polygon){
      const [lo,hi]=corners;
      corners=[lo,lo.map((v,i)=>i===indices[0]?hi[i]:v),hi,hi.map((v,i)=>i===indices[0]?lo[i]:v)];
    }
    const outline=corners.map(map);
    const frame=map===overhead?[184,288]:[0,width];
    if(arms&&outline.some(([x,y])=>x<frame[0]||x>frame[1]||y<20||y>chartH-3)){
      if(!near||near.margin>=.03)return;
      for(const p of outline){p[0]=Math.min(frame[1]-1,Math.max(frame[0]+1,p[0]));p[1]=Math.min(chartH-1,Math.max(21,p[1]))}
    }
    const path='M'+outline.join(' L')+' Z';
    const id='clip-'+body.key+'-'+indices.join('');
    const clip=add('clipPath',{id});
    clip.append(add('path',{d:path}));
    for(const w of [12,8,4])add('path',{d:path,'clip-path':'url(#'+id+')','stroke-width':w,stroke:'#ffffff08',fill:'none'});
    add('path',{class:'workspace',d:path,stroke:'#ffffff38','stroke-dasharray':'4 3',fill:'none'});
    if(!near||near.margin>=.03)return;
    const i=near.index??corners.findIndex((p,i)=>p[near.axis]===near.value&&corners[(i+1)%4][near.axis]===near.value);
    if(i>=0){
      const p=outline[i],q=outline[(i+1)%outline.length];
      line([p,q],amber,{class:'edge','stroke-width':2});
      circle([(p[0]+q[0])/2,(p[1]+q[1])/2],2,amber,amber);
    }
    const msg=Math.round(Math.abs(near.margin)*1000)+' mm '+(near.margin<0?'outside':'to edge');
    const x=map===overhead?236:width/2+16;
    if(!alerts.some(a=>a.x===x&&a.msg===msg))alerts.push({x,msg,margin:near.margin});
  }
  for(const body of bodies){
    boundary(body,project,[arms?1:0,2]);
    if(arms&&body.box?.polygon)boundary(body,overhead,[1,0]);
  }
  const arcs=[];
  function jointArc([x,y],j){
    if(j.color==='#aaa'||arcs.some(([u,v])=>Math.hypot(x-u,y-v)<15))return;
    arcs.push([x,y]);
    const point=(angle,r)=>[x+r*Math.cos(angle),y+r*Math.sin(angle)];
    const a=Math.PI*.75,b=a+Math.PI*1.5,angle=a+(b-a)*j.position;
    add('path',{class:'joint-arc','data-joint':j.index,stroke:j.color,fill:'none',
      d:'M'+point(a,6)+' A6 6 0 1 1 '+point(b,6)+' M'+point(angle,4)+' L'+point(angle,8)});
  }
  for(const {key,a,g,links,point,pos,mm,target,ghost,box,joints} of bodies){
    const [x,y]=project(point),color=mm<0?amber:white;
    if(links.length){
      for(const view of arms?[project,overhead]:[project]){
        const nodes=links.map(view);
        line(nodes,white,{'stroke-width':2.25,class:'bone'});
        nodes.forEach((p,i)=>{
          circle(p,2.5,white,'#19191b');
          const j=joints[[1,3,6][i]];
          if(view===project&&j)jointArc(p,j);
          if(a?.checks?.[[1,3,6][i]]?.command_ok===false)circle(p,5,amber);
        });
        const [u,v]=nodes[3],spread=t.gripper_rad?.[key]??t[key]?.gripper_rad;
        if(Number.isFinite(spread))line([[u-spread*2,v+5],[u,v],[u+spread*2,v+5]],white);
      }
    }else{
      line([[x,y],[x,tableY]],color,arms&&!pos?{class:'height-stem','stroke-dasharray':'3 3'}:{});
      use('diamond',x,y,{class:arms&&!pos?'height-only':'tool',stroke:color,fill:arms&&!pos||waitingForFeedback()||!Number.isFinite(mm)||arms&&g?.state!=='measured'?'none':color});
      if(arms&&pos)circle(overhead(pos));
      else if(arms){
        const [u,v]=overhead(point);circle([u,v],5,'#aaa');
        text(u,Math.min(chartH-21,v+18),key[0].toUpperCase());
      }
    }
    if(arms&&Number.isFinite(mm)){
      const nearLeft=x<63;
      const u=nearLeft?Math.max(30,x-9):Math.min(width-33,x+9);
      const labelY=Math.max(32,Math.min(chartH-25,y-14));
      const plateNear=!nearLeft&&Math.abs(limit-labelY)<13;
      labels.push(()=>add('text',{class:'clearance',x:plateNear?118:u,y:labelY,
        'text-anchor':nearLeft||plateNear?'end':'start',fill:color},signed(Math.round(mm))));
    }
    if(!arms)['pad_a','pad_b'].forEach((pad,i)=>{
      const f=t.force_n?.[pad],u=x+(i?18:-18);
      if(Number.isFinite(f)){
        const height=1.4*Math.max(0,Math.min(f,10));
        add('rect',{x:u,y:y-height,width:3,height,fill:'#7bdd98'});

      }
    });
    if(!target||!ghost||!pos&&run?.plan?.rollout_id)continue;
    const outside=box&&(pos||run?.plan?.rollout_id)&&box.nearest(ghost).margin<0;
    const tone=outside||projected<0?amber:purple;
    const [gx,gy]=project(ghost);
    if(outside)add('text',{x:gx+6,y:gy-5,fill:amber,class:'outside'},'✕');
    const predicted=run.preview?.link_points_m?.[key]??endpoint?.link_points_m?.[key];
    if(Array.isArray(predicted)&&predicted.length===4&&predicted.every(xyz))
      for(const map of arms?[project,overhead]:[project])line(predicted.map(map),tone,{class:'ghost','stroke-dasharray':'3 3'});
    if(pos&&run?.plan?.rollout_id&&!label){
      line([[x,y],[gx,gy]],tone,{'stroke-dasharray':'3 3'});
      add('text',{x:Math.max(22,Math.min(width-22,gx)),y:Math.min(chartH-11,gy+18),'text-anchor':'middle',fill:tone},'End');
    }
    if(pos&&label&&Math.hypot(gx-x,gy-y)>.1)vector([[x,y],[gx,gy]],tone);
    use('diamond',gx,gy,{class:'endpoint',stroke:tone,fill:'none','stroke-dasharray':'2 2'});
    if(arms){
      if(outside){
        const [u,v]=overhead(ghost);
        add('text',{x:Math.min(278,u+5),y:v-6,fill:amber,class:'outside'},'✕');
      }
      if(pos&&label&&Math.hypot(delta[0],delta[1])>.1)vector([overhead(pos),overhead(ghost)],tone);
      else if(pos&&run?.plan?.rollout_id)vector([overhead(pos),overhead(ghost)],tone);
    }
    if(!caps.simulated&&(!caps.commissioned||run.guard_reasons?.length||run.plan&&!run.plan.executable))line([[x-3,y],[x+3,y]],amber);
    if(loupe){
      // Keep the magnifier in screen pixels, independent of the fitted twin.
      const zoom=document.createElementNS(root.namespaceURI,'svg');
      zoom.setAttribute('class','loupe');zoom.setAttribute('viewBox','0 0 118 52');
      zoom.setAttribute('aria-label','Magnified change '+label);
      $('poseViz').after(zoom);
      const last=root.lastElementChild;
      add('text',{x:7,y:16,fill:tone},label);
      let dx=delta[arms?1:0],dy=-delta[2];
      if(!dx&&!dy)dy=-delta[arms?0:1];
      const factor=9/Math.hypot(dx,dy);
      ruler(factor*1000,7,44,false,37);
      vector([[94-dx*factor,27-dy*factor],[94+dx*factor,27+dy*factor]],tone);
      while(last.nextSibling)zoom.append(last.nextSibling);
    }
  }
  labels.forEach(draw=>draw());
  let height=chartH;
  for(const a of alerts){
    const y=height+4,edge=220,tool=edge-a.margin*2000;
    add('rect',{class:'edge-loupe',x:1,y,width:286,height:38,rx:8,fill:'#19191b'});
    add('text',{x:10,y:y+21,class:'edge-label',fill:amber},a.msg);
    line([[edge,y+4],[edge,y+23]],amber,{'stroke-width':2});
    line([[tool,y+14],[edge,y+14]],amber);circle([tool,y+14],3,white,white);
    line([[166,y+30],[206,y+30]],white);add('text',{x:222,y:y+33},'20 mm');
    height+=44;
  }
  $('poseViz').setAttribute('viewBox','0 0 288 '+height);
}
function cameraLimit(){
  const limit=caps?.camera_stale_after_s;
  return Number.isFinite(limit)&&limit>0?limit:null;
}
const browserLimit=()=>Math.min(.5,cameraLimit()??.5);
function freshAge(age){return Number.isFinite(age)&&age>=0&&age<browserLimit()}
function limitLabel(limit){return limit<.1?formatLatency(limit*1000):limit+' s'}
function ageWithLimit(age,limit=cameraLimit()){
  const known=Number.isFinite(age)&&age>=0;
  let label=known?ageLabel(age):'unavailable';
  if(limit==null)return label;
  let threshold=limitLabel(limit);
  if(known&&limit>=.1&&(label===threshold||age.toFixed(1)===limit.toFixed(1))){
    label=age.toFixed(2)+' s';
    threshold=limit.toFixed(2)+' s';
    if(label===threshold)label=age.toFixed(3)+' s';
  }
  return label+' · limit '+threshold;
}
function ageLabel(age){return age<.1?formatLatency(age*1000):(Math.floor(age*10)/10).toFixed(1)+' s'}
function ago(age){return age<1?'just now':Math.floor(age)+' s ago'}
function poseStatus(camera){
  const age=(camera.now-poseTime)/1000+(caps?.feedback_age_s??0);
  $('pose').toggleAttribute('data-lost',lost);
  $('poseViz').toggleAttribute('data-stale',age>1);
  show('noPose',lost);
  if(lost)$('drawing').replaceChildren();
  show('lastKnown',lost);
  write('lastKnown','Last known · '+ago(age));
  const state=critical?'Stop not confirmed':lost?'Connection lost':
    cameraHold()&&caps.connected===false?'Camera stale':camera.stationStale?'Station: stale':
    !camera.stale&&(!caps?.ok||age>1||caps.readiness_reason==='feedback_stale')?'Feedback stale':
    waitingForFeedback()?'Waiting':camera.stale?'Stale':'Live';
  write('poseState',state);
  if(live)pill('robot',state,state==='Live');
}
const fixed=(n,d)=>(Number(n.toFixed(d))||0).toFixed(d);
const withoutSide=s=>String(s).replace(/^(left|right)(?:\s*[:·])?\s+/i,'');
function reasonText(s){
  return titleCase(withoutSide(humanReason(s)).replace(/\bJ(\d+)\b/gi,'Joint $1')
    .replace(/[-−]?\d+(?:\.\d+)?\s*mm\b/gi,n=>{
      const mm=parseFloat(n.replace('−','-'));
      return mm===-35?'−35 mm':distance(mm).replace(/^\+/,'');
    }));
}
function poseReadings(t,gate){
  const rows=[],issues=[],headers=[],compactRows=[];
  const arms=gate?.joint_diagnostics||{}, transport=gate?.transport||{};
  for(const side of ['right','left'].filter(side=>arms[side]||transport[side]||gate?.arm_interlocks?.[side])){
    const m=transport[side],g=arms[side]?.geometry,mm=clearance(g);
    const canOK=m&&String(m.can).toLowerCase()==='ok'&&m.fresh===m.total&&m.total===m.fault_zero&&(!m.expected||m.total===m.expected);
    const check=arms[side]?.checks?.find(j=>j.command_ok===false);
    const reason=gate.arm_interlocks?.[side]?.[0]||(check?'J'+check.joint+' out of limits':!canOK?'Check motor feedback':g?.state!=='measured'?'Geometry unverified':mm<0?'Below table reference':'');
    const fault=!!reason,tone=fault?'warn':'good';
    const can=m?'CAN '+String(m.can).toUpperCase()+' · '+m.fresh+'/'+m.total:'No CAN data';
    const compactRow=node('div','','arm-glance');
    const note=mm!=null&&mm< -35&&/35/.test(reason)?'under −35 mm':
      fault?'Needs review':canOK?'CAN OK':'Check feedback';
    compactRow.append(node('i','','dot '+tone),node('span',titleCase(side)),node('strong',distance(mm),tone),node('span','· '+note));
    compactRows.push(compactRow);
    const row=node('div','','reading');
    row.append(node('i','','dot '+tone),titleCase(side),node('strong',distance(mm),tone),node('span',can));
    if(reason){
      const summary=mm!=null&&mm< -35&&/clearance/i.test(reason)&&/35/.test(reason)?'Table clearance '+distance(mm)+' · under −35 mm':reasonText(reason);
      const detail=node('span',summary,'arm-reason warn');detail.title=humanReason(reason);row.append(detail);
    }
    const header=node('div','','arm-summary');
    const verdict=node('strong',titleCase(side)+' · '+(fault?'Needs review':'Checks pass'),tone);
    verdict.prepend(node('i','','dot '+tone));
    header.append(verdict,node('span',distance(mm)+(mm< -35?' · below the −35 mm limit':''),'mono'),node('span',can));
    const limits=jointData(t,arms[side],side);
    if(limits.some(Boolean)){
      row.append(jointStrip(limits,side));
    }
    headers.push(header);
    rows.push(row);
    if(mm<0)issues.push(titleCase(side)+' clearance '+distance(mm));
    else if(fault)issues.push(titleCase(side)+' arm check');
  }
  const compactStatus=node('div','','arm-summary-mobile');
  const heading=node('div','','row');
  heading.append(node('small','Robot status'),node('span',modeLabel(),'hint'));
  compactStatus.append(heading,...compactRows);
  $('armBand').replaceChildren(compactStatus);
  show('armBand',compactRows.length>0);
  $('armHeader').replaceChildren(...headers);
  $('operatorArms').replaceChildren(...headers.map(el=>el.cloneNode(true)));
  if(!rows.length){
    const add=(label,value,unit='')=>{
      if(value==null)return;
      const row=node('div',label,'reading');
      row.append(node('strong',values(value)+unit));rows.push(row);
    };
    const pos=t.tool_pos_m??t.tool_xyz_m??t.xyz_m??t.ee_pos_m;
    if(Array.isArray(pos))add('Tool XYZ',xyzText(pos));
    add('Gripper',t.gripper_rad!=null?degrees(t.gripper_rad):t.gripper_m!=null?+fixed(t.gripper_m*1000,1)+' mm':t.gripper);
    if(t.base)add('Base',basePosition(t.base));
    if(t.force_n?.pad_a!=null||t.force_n?.pad_b!=null){
      for(const [label,value] of padReadings(t.force_n))add(label,+fixed(value,2),' N');
    }else add('Force',t.force_n,' N');
    const limits=jointData(t,null,t.base?'base':'left');
    if(limits.some(Boolean)){
      rows.push(jointStrip(limits,t.base?'base':'left'));
    }
    if(!rows.length)add('Sensors',telemetry(t)||caps.sensors?.join(', ')||'No readings');
  }
  $('readings').replaceChildren(...rows.slice(0,5));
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
  caps.connected=s.connected;caps.ready=s.ready;caps.readiness_reason=s.readiness_reason;
  caps.feedback_age_s=Number.isFinite(s.feedback_age_s)?Math.max(0,s.feedback_age_s):0;
  caps.camera_stale_after_s=s.camera_stale_after_s??caps.camera_stale_after_s;
  caps.describe_allowed=s.describe_allowed??s.scene_allowed??caps.describe_allowed;
  caps.pose_revision=s.pose_revision??s.revision;
  caps.revision=s.revision;caps.ok=s.ok;moving=!!s.moving||activeRun(current)&&current.task_id!==stoppedTask;lost=false;
  caps.review_connected=s.review_connected??caps.review_connected;
  const waiting=waitingForFeedback(),gate=s.motion_gate;
  if(waiting)readinessGaps++;
  pill('robot',waiting?'Waiting':'Connected',!waiting);
  // Never inherit an earlier station sample when the current report lacks one.
  caps.cameras=(s.cameras||caps.cameras).map(c=>{
    const sample=gate?.cameras?.[c.id];
    const age=s.cameras?c.age_s:null;
    const age_s=Number.isFinite(age)&&Number.isFinite(sample?.age_s)?Math.max(age,sample.age_s):
      sample&&Object.hasOwn(sample,'age_s')?sample.age_s:age;
    return {...caps.cameras.find(old=>old.id===c.id),...c,...sample,age_s};
  });
  renderCameras();
  const cameraTime=c=>{
    const age=c.age_s,known=Number.isFinite(age);
    if(c.state!=='streaming')return known?'Last frame '+(age>=60?Math.floor(age/3600)+' h '+Math.floor(age%3600/60)+' min':ageLabel(age))+' ago':'—';
    const stale=cameraState(c.id).stationStale||cameraLimit()!=null&&age>=cameraLimit();
    return [known?(stale?ageWithLimit(age):ageLabel(age)):'',Number.isFinite(c.fps)?fixed(c.fps,1)+' fps':''].filter(Boolean).join(' · ')||'—';
  };
  grid('cameraHealth',[['Camera','Stream','Age / rate','Resolution'],...caps.cameras.map(c=>[
    titleCase(c.id),titleCase(c.state||'Available'),cameraTime(c),c.width&&c.height?c.width+' × '+c.height:'—'
  ])]);
  const calibration=caps.cameras.map(c=>c.calibration?titleCase(values(c.calibration)):'Unreported');
  write('calibration','Calibration · '+(new Set(calibration).size===1?calibration[0]:calibration.map((v,i)=>titleCase(caps.cameras[i].id)+' · '+v).join(' / ')));
  show('transport',!!gate?.transport);
  if(gate?.transport)grid('motorRows',[['Arm','Bus','Fresh','Fault-zero'],...Object.entries(gate.transport).map(([side,m])=>[
    titleCase(side),'CAN '+String(m.can).toUpperCase(),m.fresh+'/'+m.total+(m.expected!=null&&m.total!==m.expected?' · expected '+m.expected:''),m.fault_zero+'/'+m.total
  ])]);
  caps.motion_gate=gate;caps.telemetry=s.telemetry;
  caps.workspace_bounds_m=s.workspace_bounds_m??gate?.workspace_bounds_m??s.telemetry?.workspace_bounds_m;
  caps.joint_limits=s.joint_limits??s.telemetry?.joint_limits;
  caps.compatible_models=s.compatible_models??caps.compatible_models;
  if(s.catalog_etag&&s.catalog_etag!==summaryTag&&!catalogBusy&&!scanPending&&!catalogLoading){
    summaryTag=s.catalog_etag;loadCatalog();
  }
  drawPose(s.telemetry||{},gate);
  executionProgress(current,s.telemetry);
  write('mode',modeLabel());
  show('gate',!!gate);show('checks',!!(gate?.joint_diagnostics||gate?.recovery));
  stationDescriptions(gate);
  const advisory=(gate?.advisories||[]).filter(a=>typeof a==='string'&&a.trim()).map(humanReason);
  if(!advisory.length&&gate?.tactile==='unplugged')advisory.push('Tactile sensor unplugged');
  const issues=poseReadings(s.telemetry||{},gate);
  const failed=caps.cameras.some(c=>c.state==='failed');
  show('advisory',advisory.length>0);
  write('advisory',advisory[0]?.split(' · ')[0]||'');$('advisory').title=advisory.join(' · ');
  const blocked=pending?.plan?!clearForPlan(gate,pending.plan)||!pending.plan.executable||pending.guard_reasons?.length:gate?.global_interlocks?.length||(!gate?.arm_interlocks&&gate?.interlocks?.length);
  setDot('healthDot',waiting||advisory.length||issues.length||failed||blocked?'warn':'good');
  if(waiting)dismissed='';
  warning=cameraHold()?feedbackReason()+'. Controls stay blocked until it recovers.':waiting?feedbackReason():
    [gate&&!caps.commissioned?'Review only':blocked&&!moving&&!dispatching?'Motion blocked':'',issues[0],advisory[0]?.split(' · ')[0]].filter(Boolean).join(' · ');
  renderNotice();
  if(gate){
    if(caps.commissioned){
      const chips=[gate.motion_enabled===false?'Motion locked':gate.motion_enabled===true?'Motion enabled':'Motion unknown',
        gate.calibrated?'Table calibrated':'Check table calibration',
        ...(gate.tactile_ready===true&&gate.tactile!=='unplugged'?['Tactile ready']:
          gate.tactile_ready===false&&!advisory.length?['Check tactile feedback']:[]),
        ...advisory.map(a=>a.split(' · ')[0])];
      $('stationState').replaceChildren(...Array.from(new Set(chips),c=>node('span',c,'chip')));
    }
    const arms=Object.entries(gate.joint_diagnostics||{});
    const reasons=[];
    const group=(label,list)=>{
      const unique=[...new Set(list?.filter(s=>!redundant(s)).map(humanReason))];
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
        !reasons.some(text=>text.includes(humanReason(detail)));
    }).map(([side,r])=>node('div',titleCase(side)+' · '+withoutSide(humanReason(r.geometry.detail)),r.geometry.state!=='measured'?'warn':'')));
    $('diagnosis').replaceChildren(...arms.map(([side,r])=>{
      const section=node('div',titleCase(side)+(r.detail&&!redundant(side+' '+r.detail)?' · '+humanReason(r.detail):''));
      const joints=node('div','','joints mono');
      const limits=jointData(s.telemetry||{},r,side);
      limits.forEach((limit,i)=>{
        const j=r.checks?.[i];
        const cell=node('span','J'+(i+1)+'\n'+degrees(limit?.q??j?.encoder_rad),j?.command_ok===false?'warn':'');
        if(limit)cell.append(track(limit));
        joints.append(cell);
      });
      section.append(joints);return section;
    }));
    $('recovery').replaceChildren(...(gate.recovery||[]).map(text=>node('li',humanReason(text))));
  }
  if(!critical&&!moving&&!stopShown&&!['Unknown','Failed'].includes($('motion').textContent))write('motion','');
  write('sensors',telemetry(s.telemetry||{}));controls();
}
function padReadings(force){
  if(force.pad_a===0&&force.pad_b===0&&Object.keys(force).length===2)return [['Gripper pads',0]];
  return Object.entries(force).filter(([,value])=>Number.isFinite(value))
    .map(([k,value])=>[k==='pad_a'?'Left pad':k==='pad_b'?'Right pad':titleCase(k),value]);
}
function basePosition(base,includeHeight=false){
  const axes=includeHeight&&Number.isFinite(base.z)&&fixed(base.z*100,1)!=='0.0'?['x','y','z']:['x','y'];
  const coords=axes.filter(k=>Number.isFinite(base[k])).map(k=>k+' '+fixed(base[k]*100,1).replace('-','−')+' cm');
  if(Number.isFinite(base.yaw))coords.push(degrees(base.yaw));
  return coords.join(' · ')||'—';
}
function jointErrors(t){
  // Replay samples omit joint metadata. The simulated arm's controller
  // orders yaw first, then the reach, lift and two finger slides.
  const errors=t.tracking_error;
  const joints=t.joints?.left||t.joints||caps.telemetry?.joints?.left;
  const arm=errors.length===5&&(caps.profile==='mujoco_arm'||t.simulated&&Number.isFinite(t.opening_m));
  const values=errors.map((n,i)=>{
    if(!Number.isFinite(n))return '—';
    const unit=joints?.[i]?.unit??(arm?(i===0?'rad':'m'):null);
    if(unit==='rad')return fixed(n*180/Math.PI,2).replace('-','−')+'°';
    if(unit==='m')return fixed(n*1000,2).replace('-','−')+' mm';
    return '—';
  });
  return values.every(v=>v==='—')?'Unavailable':values.map((v,i)=>'J'+(i+1)+' '+v).join(' / ');
}
function telemetry(t){
  const lines=[];
  if(caps.sensors.includes('tactile')&&t.force_n)
    lines.push(...padReadings(t.force_n).map(([k,v])=>k+' '+(+fixed(v,2))+' N'));
  if(caps.sensors.includes('odometry')&&t.base)
    lines.push('Odometry '+basePosition(t.base,true));
  if(caps.sensors.includes('joint_tracking')&&Array.isArray(t.tracking_error))
    lines.push('Joint error '+jointErrors(t));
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
  write('hardwareProfile',profileName(status.profile));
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
    'Connection lost · '+address+'. Check the station address and connection, then choose Retry.';
}
function disconnect(reached=false){
  draft(true);checkedModels.clear();resetCatalog();
  if(caps?.commissioned&&live){
    if(!lost){actionEpoch++;statusEpoch++}
    lost=true;renderCameras();modelReady=false;verified='';shareText();
    clear();pill('robot','Connection lost');write('motion','Unknown');
    setDot('healthDot','warn');
    notice('Station unreachable. Use the physical emergency stop immediately.',{critical:true});
    return;
  }
  lost=live&&!reached;
  if(!critical)show('activity',false);
  show('monitor',false);$('stop').disabled=true;
  release();
  generation++;actionEpoch++;live=false;modelReady=false;session=null;verified='';lastFrame=0;
  busy=false;moving=false;dropTiles();clear();openDialog('connect');discover();show('work',false);show('noticeBar',false);
  pill('robot',reached?'Waiting':lost?'Connection lost':'Offline');pill('model','Unchecked');
  $('station').querySelector('button').textContent='Retry';
  if(lost||reached)notice(connectionMessage(base,reached));
}
async function connect(){
  if(connecting)return;
  connecting=true;
  try{await connectStation()}finally{connecting=false}
}
async function connectStation(){
  if((moving||busy||stopping)&&live)throw Error("Stop motion before switching stations.");
  const address=addressOf($('url').value);
  if(live&&!lost&&address===base){$('connect').close();return}
  evalTab='policies';evalSource='simulated';resetCatalog();
  draft(true);describeDraft=null;draftStation=address;$('instruction').value='';draft(false);resizeInput();
  checkedModels.clear();evalData=null;drops=0;loopComplete=false;write('readinessDetail','');
  if(live&&address!==base&&query.has('station'))history.replaceState(null,'',location.pathname);
  release();generation++;actionEpoch++;statusEpoch++;
  const version=generation;
  live=false;modelReady=false;session=null;current=null;lastFrame=stamp=0;
  trail.length=0;attendanceEnded=stoppedTask=null;stopShown=false;poseTime=0;
  unavailableChoice='';requestFacts.clear();clearHistory();write('modelName','Choose model');
  stopSnapshot=null;lost=false;verified='';warning=dismissed=errorText='';caps=null;dropTiles();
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
      p.append(node('span',t.name,'mono'),node('span',toolDescription(t)));
      return p;
    }));
    $('toolList').replaceChildren(...caps.tools.map(t=>{
      const row=node('button');
      row.onclick=()=>insertPrompt(toolLabel(t)+' …');
      row.append(node('span',t.name,'mono'),node('span',toolDescription(t)));
      return row;
    }));
    if(!caps.tools.length)write('toolList','No tools available.');
    evalSource=caps.simulated||caps.measurement_source==='fixture'?'simulated':'physical';
    $('cancelSkill').click();$('skillTabs').firstElementChild.click();
    write('poseProfile',profileName(caps.display_name||caps.profile));write('mode',modeLabel());
    write('profile',profileName(caps.display_name||caps.profile));write('badge',caps.simulated?'Simulated':'Hardware · Review only');
    show('operatorOpen',!!caps.commissioned);show('binding',false);
    write('gateTitle',caps.commissioned?'Motion blocked':caps.simulated?'Simulation':'Hardware · Review only');$('gate').classList.remove('ready');
    if(caps.commissioned){
      $('primitive').replaceChildren(...caps.tools.map(toolOption),new Option('Reviewed rollout','rollout'));
      $('primitive').onchange();
    }
    pill('robot','Connected',true);$('connect').close();show('work',true);show('agentDetails',true);
    emergency(false);$('stop').disabled=false;live=true;feedback(caps);frame();loadEvals();loadCatalog();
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
  syncChecked(m);
  selectedSpec=m.model?plannerSpec(m):null;
  verified='';controls();
  shareText();
  if(m.model&&selectedSpec){
    if(verifiedReply(m,config())&&checkedModels.has(modelKey(config()))){
      acceptSelection(m,config());controls();return;
    }
    try{await check()}catch(error){if(version===generation&&epoch===actionEpoch)notice(error)}
  }else pill('model','Not checked');
}
$('station').onsubmit=handle(connect);
function parameterName(key,unit,tool){
  if(!tool)return titleCase(key);
  if(/^(degrees?|deg)$/.test(key))return 'Angle';
  if(/^d[xyz]$/.test(key))return key[1].toUpperCase()+' change';
  if(key==='pos')return 'Position';
  const suffix=unit&&'_'+unit.toLowerCase();
  const lower=key.toLowerCase();
  if(unit&&lower===unit.toLowerCase())key=tool;
  const name=suffix&&lower.endsWith(suffix)?key.slice(0,-suffix.length):key;
  return name.replaceAll('_',' ').replace(/^./,letter=>letter.toUpperCase());
}
const degrees=n=>Number.isFinite(n)?fixed(n*180/Math.PI,1).replace('-','−')+'°':'—';
const xyzText=a=>a.map(n=>fixed(n*1000,1)).join(', ').replaceAll('-','−')+' mm';
function action(r){
  if(!r.proposal)return '';
  const p=r.proposal,argsIn=p.arguments||{};
  if(/gripper/.test(p.tool)&&Number.isFinite(argsIn.pos))return toolLabel(p.tool)+' → '+degrees(argsIn.pos);
  const schema=(r.tools||caps?.tools)?.find(t=>t.name===p.tool)?.parameters;
  const args=Object.entries(p.arguments||{}).map(([key,v])=>{
    const unit=schema?.[key]?.unit||(/^(mm|cm|deg|degrees|rad)$/.test(key)?key:/^d[xyz]$/.test(key)?'m':'');
    if(/^d[xyz]$/.test(key)&&Number.isFinite(v))return v?key[1].toUpperCase()+' '+signed(v*1000)+' mm':'';
    const name=key===unit||key==='degrees'?'':key.replaceAll('_',' ')+' ';
    return name+(typeof v==='number'?unitText((unit==='m'?+fixed(v*1000,1):v)+(unit==='m'?' mm':unit?' '+unit:'')):values(v));
  });
  return [toolLabel(p.tool),...args.filter(Boolean)].join(' · ');
}
function noChange(r){
  return r.state==='done'&&!!(r.delta||r.outcome?.delta_mm||r.measured&&r.before||r.plan?.rollout_id)&&!measuredChips(r).length;
}
function runLabel(r){
  if(invalidRun(r))return 'Invalid';
  if(noChange(r))return 'No change measured';
  return ({done:'Executed',aborted:'Stopped',running:'Executing'})[r.state]||titleCase(r.state||'Review');
}
function resetPreview(){
  show('executionProgress',false);
  $('answer').removeAttribute('data-expired');
  cancelRetry();show('quickTrain',false);show('anotherModel',false);$('cardScroll').scrollTop=0;
  for(const id of ['verdict','guards','binding'])show(id,false);
  for(const id of ['preview','deltas','caveat','plan','explanation'])write(id,'');
  $('planDetails').open=false;
  $('answer').classList.remove('mono');
  $('activity').removeAttribute('data-blocked');
  $('activityTitle').removeAttribute('title');
  write('provenance','');
}
function verdict(r,ready,waitingForView){
  const plan=r.plan,review=!caps.simulated&&!caps.commissioned;
  const reasons=r.guard_reasons||[];
  const nothing=emptyPlan(plan);
  const blocked=nothing||reasons.length>0||!!plan&&(!plan.executable||!clearForPlan(caps.motion_gate,plan));
  const expired=plan&&plan.expires_at<=Date.now()/1000;
  const allow=plan&&!blocked&&!expired&&caps.commissioned;
  const text=nothing?'Nothing to execute':review?'Will not move · Review only':expired?'Proposal expired':blocked?
    'Blocked · '+(reasons.length||1)+' station guard'+(reasons.length>1?'s':''):
    caps.simulated?'Simulation only':ready?'Ready for on-site approval':waitingForView?'Waiting for a fresh view':'Waiting for station checks';
  setDot('verdictDot',ready?'good':review||blocked||waitingForView?'warn':'');
  const targetSide=plan?.expected_terminal_pose?.side||motionInfo(r).side;
  const endpoint=plan?.expected_terminal_pose?.tool_xyz_m??motionInfo(r).end;
  const box=workspace(caps.workspace_bounds_m,targetSide);
  const margin=box&&endpoint?.length===3?box.nearest(endpoint).margin:null;
  show('verdict',true);write('verdictText',text+(margin<0?' · '+Math.round(-margin*1000)+' mm outside workspace':''));
  show('guards',blocked&&!nothing);
  $('activity').toggleAttribute('data-blocked',blocked);
  show('deadline',!!plan&&!blocked&&!expired);
  const target=plan?.expected_terminal_pose?.side||motionInfo(r).side;
  const visible=innerHeight<980||innerWidth<1200?1:3;
  const key=JSON.stringify([visible,target,...reasons]);
  if($('guards').dataset.key!==key){
    $('guards').dataset.key=key;
    const list=reasons.map(raw=>{
      const side=raw.match(/^(left|right)\b/i)?.[0].toLowerCase();
      return {text:(side?titleCase(side)+' · ':'')+reasonText(raw),priority:side===target?0:1};
    }).sort((a,b)=>a.priority-b.priority).map(r=>node('div',r.text));
    if(!list.length)list.push(node('div','Check the station interlocks in Diagnostics.'));
    $('guards').replaceChildren(...list.slice(0,visible));
    if(list.length>visible){
      const more=node('details');more.append(node('summary','+'+(list.length-visible)+' more'),...list.slice(visible));
      more.ontoggle=()=>more.firstChild.textContent=more.open?'Show less':'+'+(list.length-visible)+' more';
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
  const schema=(r?.tools||caps.tools)?.find(t=>t.name==='turn')?.parameters;
  const angleKey=Object.keys(schema||{}).find(k=>/^deg(rees)?$/.test(schema[k].unit));
  const deg=action?.tool==='turn'?(action.arguments?.degrees??action.arguments?.deg??action.arguments?.[angleKey]):null;
  return {points,start,end,delta,axis,label,projected,side,cm,deg};
}
function emptyPlan(plan){
  if(!plan)return false;
  if(plan.rollout_id)return ![plan.sample_count,plan.waypoint_count,plan.step_count,plan.steps?.length].some(n=>Number.isInteger(n)&&n>0);
  return plan.steps?.length===0||plan.step_count===0;
}
function rollout(r){
  const p=r.plan,end=p?.expected_terminal_pose;
  if(!p?.rollout_id)return;
  const count=p.sample_count||p.waypoint_count||p.step_count||p.steps?.length;
  const label=count?count+(p.sample_count?' sample':p.waypoint_count?' waypoint':' step')+(count===1?'':'s'):'Endpoint';
  const arm=end?.side||p.steps?.[0]?.side;
  const name=arm?titleCase(arm):'Robot';
  const duration=p.duration_s??end?.t_s;
  return {title:'Rollout · '+name+(arm?' arm':'')+' · '+label,chips:[
    end?.tool_xyz_m?name+' tool → '+xyzText(end.tool_xyz_m):'',
    Number.isFinite(end?.gripper_rad)?'Gripper '+degrees(end.gripper_rad):'',
    label+(Number.isFinite(duration)&&duration>0?' · '+(duration<1?formatLatency(duration*1000):duration+' s'):'')].filter(Boolean)};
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
    const previous=result.length;
    tool(d?.tool_pos_m,side===r.proposal?.tool?.split('_')[0]?'':titleCase(side)+' ');
    moved(d?.gripper_rad*180/Math.PI,'°',titleCase(side)+' gripper');
    if(previous===result.length&&Array.isArray(d?.joints_rad)){
      const peak=d.joints_rad.reduce((a,b)=>Math.abs(a)>Math.abs(b)?a:b,0);
      moved(peak*180/Math.PI,'°',titleCase(side)+' joint '+(1+d.joints_rad.indexOf(peak)));
    }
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
  return unitText(message);
}
function runTitle(r){
  if(rollout(r))return rollout(r).title;
  const title=r.instruction&&unitText(r.instruction).replace(/\b[a-f0-9]{32,}\b/gi,s=>shortId(s)+'…');
  if(r.validation_error||r.state==='invalid')return title||'Invalid proposal';
  const action=r.proposal,tool=action?.tool;
  if(!tool)return title||runLabel(r);
  if(title&&!/^operator proposal/i.test(title)&&!r.parent_id)return title;
  const entries=Object.entries(action.arguments||{});
  const moves=entries.filter(([k,v])=>/^d[xyz]$/.test(k)&&v).map(([k,v])=>signed(v*1000)+' mm '+k[1].toUpperCase());
  const params=(r.tools||caps.tools)?.find(t=>t.name===tool)?.parameters;
  const args=entries.map(([k,v])=>{
    const unit=params?.[k]?.unit||(/^(mm|cm|deg|rad)$/.test(k)?k:/gripper/.test(tool)?'rad':'');
    if(unit==='rad')return degrees(v);
    if(unit==='m')return +fixed(v*1000,1)+' mm';
    return values(v)+(displayUnit(unit)==='°'?'°':unit?' '+unit:'');
  });
  return moves.length?titleCase(tool.split('_')[0])+' tool '+moves.join(' · '):toolLabel(tool)+(/gripper/.test(tool)?' → ':' ')+args.join(', ');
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
  if(!invalid&&noChange(r)){
    write('activityTitle','No change measured');show('verdict',true);
    setDot('verdictDot','warn');write('verdictText',title);
  }
  $('answer').classList.toggle('mono',invalid);
  provenance(r);
  $('activityTitle').title=$('activityTitle').textContent;
  show('unverified',!!answer&&!structured);
  write('answer',structured?'':prose);
  write('preview',structured&&!closed?action(r).replace(/(\d) (?=[a-z°])/gi,'$1\u00a0'):'');
  const details=[];
  if(structured){
    if(r.proposal?.tool)details.push('Tool ID · '+r.proposal.tool);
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
      if(p.expected_terminal_pose&&rollout(r))details.push(...rollout(r).chips);
    }
    show('binding',true);show('deadline',!!p&&!closed&&r.state!=='blocked'&&!r.guard_reasons?.length&&r.state!=='proposed');
    const chips=closed?measuredChips(r):rollout(r)?.chips||[];
    if(!closed&&!rollout(r)){
      chips.push(...changeChips(r.proposal,info.delta));
      if(!chips.length&&Number.isFinite(info.deg))chips.push('Turn '+signed(info.deg)+'°');
      if(!/gripper/.test(r.proposal?.tool||'')){
        if(Number.isFinite(info.projected))chips.push('Ends '+signed(info.projected)+' mm '+(info.projected>=0?'above table':'relative to table'));
      }
    }
    if(closed&&['done','stopped'].includes(r.state)&&!noChange(r))chips.unshift(chips.length?'Measured':'Measurement unavailable');
    $('deltas').replaceChildren(...chips.map(text=>node('span',text,'chip')));
    $('deltas').toggleAttribute('data-outcome',closed);
    for(const chip of $('deltas').children){
      chip.toggleAttribute('data-changed',true);
      if(/^[XYZ] /.test(chip.textContent))chip.dataset.axis=chip.textContent[0];
    }
    if(info.points.length)details.push(info.points.map(xyzText).join(' → '));
    if(r.preview?.tool_pos_m)details.push('Tool XYZ · '+xyzText(r.preview.tool_pos_m));
    if(r.preview?.summary)details.push(unitText(r.preview.summary));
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
  if(activeRun(r)){
    write('activityTitle','Executing · '+title);executionProgress(r,caps.telemetry);
  }
  show('quickReplay',!!r.frames?.before&&!$('replay').hidden);
  show('quickTake',!!r.frames?.before&&!$('take').hidden);
  const canTrain=!!r.parent_id&&r.simulated&&r.state==='done'&&!r.artifacts?.eval;
  show('quickTrain',canTrain);
  if(canTrain)$('activityLinks').prepend($('quickTrain'));
  show('runOpen',true);show('anotherModel',structured&&!invalid&&!closed&&!activeRun(r)&&!!r.id);
  if(propose&&$('historyDialog').open)$('historyDialog').close();
  show('decision',!!pending);
  controls();
}
let selectedRun=null,selection=0;
let summaries=[];
const evaluations=new Map();
function clearHistory(){
  selectedRun=null;selection++;summaries=[];evaluations.clear();
  $('historyTechnical').open=false;show('backEvals',false);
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
  write('measured',invalid?'Invalid proposal':r.state==='rejected'?'Rejected · no motion':[label,r.state==='aborted'?'No motion requested from this review':outcome,
    r.state==='stopped'?'':feedbackText(r)].filter(Boolean).join(' · '));
  $('historyChips').replaceChildren(...measuredChips(r).map(t=>node('span',t,'chip')));
  $('historyAnswer').classList.toggle('mono',invalid);
  write('historyAnswer',invalid?validationText(r.validation_error):r.answer?'Unverified model text · '+r.answer:'');
  write('datasetId','');$('historyTechnical').open=false;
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
  return Number.isFinite(d.getTime())?d.toLocaleString(undefined,{month:'short',day:'numeric',hourCycle:'h23',hour:'2-digit',minute:'2-digit',second:'2-digit'}):'';
}
async function recent(){
  const epoch=actionEpoch;
  const {runs}=await api('runs');
  if(epoch!==actionEpoch)return;
  summaries=runs;runs.forEach(rememberEval);
  if($('models').open&&section==='policy')renderCatalog();
  $('runs').replaceChildren(...runs.map(r=>{
    const button=document.createElement('button');
    button.className='history-entry';button.dataset.id=r.id;button.dataset.state=r.state==='aborted'?'stopped':r.state;
    button.classList.toggle('selected',selectedRun?.id===r.id);
    const row=node('span','','row'),label=runLabel(r);
    const tone=['Executed','Answered'].includes(label)?'good':['Failed','Invalid','Stopped'].includes(label)?'bad':['Blocked','No change measured'].includes(label)?'warn':'';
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
  if(!selectedRun&&$('historyDialog').open)$('runs').querySelector('button')?.click();
  if(!runs.length)write('runs','No runs yet. Ask about the scene to start.');
}
// Only station validation diagnostics are eligible for invalid proposals.
const invalidRun=r=>!!(r.validation_error||r.error_code==='invalid_proposal'||r.state==='invalid'||r.raw_omitted===true);
function validationText(value){
  const raw=validationDetail(value);
  const missing=/^([a-z][a-z0-9_]*): missing required arguments?:\s*([a-z_]+)/i.exec(raw);
  if(missing){
    const [,tool,key]=missing;
    const field=({mm:'distance (mm)',cm:'distance (cm)',degrees:'angle (°)',deg:'angle (°)',pos:'position'})[key]||parameterName(key,'',tool).toLowerCase();
    return toolLabel(tool)+' · missing '+field;
  }
  return unitText(raw).replace(/\bd([xyz])\b/g,(_,axis)=>axis.toUpperCase()+' change').replaceAll('_',' ');
}
function validationDetail(value){
  return typeof value==='string'&&value.trim()&&value.length<=500?value.trim():'Did not match the tool schema.';
}
let retryTimer,retryPaint,retryPress;
function clearRetryRefresh(){
  clearTimeout(retryTimer);
  cancelAnimationFrame(retryPaint);
}
function cancelRetry(){
  retryPress=null;
  clearRetryRefresh();
  if(!retry)return;
  if(!retry.revision)show('activity',false);
  retry=null;show('askQuestion',false);show('retryRow',false);$('retryAsk').removeAttribute('aria-label');$('retryAsk').classList.add('primary');
  $('retryStatus').classList.remove('armed');
  if(live&&!critical&&!lost)pill('robot',waitingForFeedback()?'Waiting':'Connected',!waitingForFeedback());
}
function heldDetail(job,camera=cameraState(job.camera),subject=job.named===camera.id?camera:cameraState(job.named,camera.now)){
  const limit=browserLimit(),stationLimit=cameraLimit();
  let reason='';
  if(subject.stationAge!=null&&subject.stationAge>=(stationLimit??limit)){
    reason='Station frame age '+ageWithLimit(subject.stationAge,stationLimit)+'. ';
  }else if(camera.elapsed!=null&&camera.elapsed>=limit){
    reason='Browser frame age '+ageWithLimit(camera.elapsed,limit)+'. ';
  }else if(subject.stationStale){
    reason=titleCase(subject.id)+' camera is stale. ';
  }else if(camera.recovering){
    reason='Confirming fresh frames. ';
  }
  return reason+'Your request is kept.'+(job.noImage?' No image was sent.':'');
}
function cameraReady(job,primary=cameraState(job.camera),subject=job.named===primary.id?primary:cameraState(job.named,primary.now)){
  const c=caps.cameras.find(c=>c.id===job.named);
  if(!c||c.state&&c.state!=='streaming'||primary.stale||subject.stationStale)return false;
  if(c.age_s!=null&&!freshAge(c.age_s)||!freshAge(subject.stationAge??subject.elapsed))return false;
  return lastFrame>job.failedAt&&primary.elapsed<1;
}
function offerRetry(code,error,request){
  if(request.edit!==editNumber||request.instruction!==$('instruction').value)return;
  const revision=code==='revision_changed';
  show('activity',true);
  const token=error.readiness_reason||'';
  const match=/^camera_stale:([\w-]+)$/.exec(token);
  const named=match?.[1]||request.camera;
  const job=retry={...request,named,cameraIssue:!!match,revision,failedAt:performance.now(),since:0};
  job.noImage=error.image_sent===false;
  show('retryRow',true);$('retryAsk').disabled=false;write('retryStatus','');
  if(revision){write('retryAsk','Ask again');show('cameraHelp',false);return}
  if(match&&!request.held)drops++;
  job.title=match?'Waiting for the '+titleCase(named)+' camera':feedbackLabel(token)||(token==='pose_stale'?'Waiting for a fresh robot pose':'Waiting for robot feedback');
  write('activityTitle',job.title);$('activityTitle').title=job.title;
  write('readinessDetail',job.title);
  write('answer',heldDetail(job));
  if(request.retried){
    job.expired=true;write('retryAsk','Waiting…');retryHelp(job);
  }else armRetry(job);
}
function retryHelp(job){
  // Keep the drop count beside its link so the live clock can change without
  // pushing the manual action away from a pressed pointer.
  const repeated=job.cameraIssue&&drops>1;
  show('cameraHelp',repeated||job.expired);
  write('cameraHelp',repeated?'Camera health · '+drops+' drops':job.expiredByTime?'Open Diagnostics':'Camera health');
}
function armRetry(job){
  job.until=performance.now()+30000;job.since=0;job.expired=job.expiredByTime=job.recovered=false;
  job.missedCamera='';job.hadOffer=false;
  write('retryStatus',retryMessage(job));
  $('retryStatus').classList.add('armed');$('retryAsk').disabled=false;write('retryAsk','Cancel');
  $('retryAsk').setAttribute('aria-label','Cancel retry');$('retryAsk').classList.remove('primary');
  retryHelp(job);
}
$('cameraHelp').onclick=()=>{
  openDialog('telemetry');$('cameraHealth').scrollIntoView({block:'center'});
};
// While feedback is missing, ambiguity must never turn a command into image sharing.
function visualQuestion(text){
  // Reject separators and lookalikes before trimming. Each template must
  // account for the whole prompt before it can be sent as a visual question.
  if(!text||text.length>220||text!==text.normalize('NFKC')||/[^a-zA-Z ?.!'’-]/.test(text))return false;
  const sentence=text.trim().toLowerCase().replace(/ +/g,' ').replace('’',"'")
    .replace(/^(?:please |(?:can|could) you (?!see ))/,'').replace(/[?.!]$/,'');
  if(caps?.tools?.some(t=>t.name&&(' '+sentence+' ').includes(' '+t.name.toLowerCase().replaceAll('_',' ')+' ')))return false;
  return [
    /^what(?: (?:is|are|was|were)| ?'s) (?:visible )?(?:on|in|at|around|near|under|above|behind|in front of) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground|counter|shelf|tray|bin|mat|pad)(?: (?:right now|here|there|today))?$/,
    /^what (?:do you see|can you see|is visible|are we looking at)(?: (?:here|there|now|right now|(?:on|in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground)))?$/,
    /^(?:describe|summarize|list|identify|count) the (?:visible )?(?:scene|table|tabletop|desk|bench|workspace|frame|view|image|camera view|objects|items|blocks|cups|things)(?: (?:on|in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view))?(?: (?:right now|here|there|please))?$/,
    /^(?:is|are) there (?:a |an |any |the )?(?:(?:red|blue|green|yellow|orange|white|black|purple|pink|gray|grey|brown|small|large|empty|full) )?(?:block|blocks|cube|cubes|cup|cups|mug|mugs|bottle|bottles|bowl|bowls|box|boxes|tool|tools|arm|arms|gripper|grippers|object|objects|item|items|cable|cables|person|people|hand|hands) (?:on|in|at|near|by|under) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground)(?: (?:right now|here|there))?$/,
    /^can you see (?:a |an |the )?(?:(?:red|blue|green|yellow|orange|white|black|purple|pink|gray|grey|brown|small|large|empty|full) )?(?:block|blocks|cube|cubes|cup|cups|mug|mugs|bottle|bottles|bowl|bowls|box|boxes|tool|tools|arm|arms|gripper|grippers|object|objects|item|items|cable|cables|person|people|hand|hands)(?: (?:right now|here|there|on the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground)))?$/,
    /^what color (?:is|are) the (?:(?:small|large|left|right|front|back|top|nearest|closest) )?(?:block|blocks|cube|cubes|cup|cups|mug|mugs|bottle|bottles|bowl|bowls|box|boxes|tool|tools|object|objects|item|items)(?: (?:on|in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground))?$/,
    /^(?:is|are) the (?:(?:red|blue|green|yellow|orange|white|black|purple|pink|gray|grey|brown|small|large|empty|full) )?(?:block|blocks|cube|cubes|cup|cups|mug|mugs|bottle|bottles|bowl|bowls|box|boxes|tool|tools|arm|arms|gripper|grippers|object|objects|item|items|cable|cables) visible(?: (?:here|there|now|right now|(?:on|in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground)))?$/,
    /^where (?:is|are) the (?:(?:red|blue|green|yellow|orange|white|black|purple|pink|gray|grey|brown|small|large) )?(?:block|blocks|cube|cubes|cup|cups|mug|mugs|bottle|bottles|bowl|bowls|box|boxes|tool|tools|arm|arms|gripper|grippers|object|objects|item|items)(?: (?:on|in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground))?$/,
    /^how many (?:(?:red|blue|green|yellow|orange|white|black|purple|pink|gray|grey|brown|small|large) )?(?:blocks|cubes|cups|mugs|bottles|bowls|boxes|tools|arms|grippers|objects|items) (?:are|do you see)(?: (?:on|in|visible on|visible in) the (?:table|tabletop|desk|bench|workspace|scene|frame|view|floor|ground))?$/
  ].some(template=>template.test(sentence));
}
function holdDraft(text){
  return !!text.trim()&&!visualQuestion(text);
}
function cameraState(id=$('camera').value,now=performance.now()){
  const c=caps?.cameras?.find(item=>item.id===id);
  const primary=id===$('camera').value;
  const last=primary?lastFrame:thumbnails.get(id)?.last;
  const elapsed=last?(now-last+(primary?frameAge:0))/1000:null;
  const stationAge=Number.isFinite(c?.age_s)?c.age_s:null;
  const stationStale=caps?.readiness_reason==='camera_stale:'+id||
    !!(retry?.cameraIssue&&!retry.held&&retry.named===id&&poseTime<=retry.failedAt);
  const failed=c?.state==='failed';
  const current=freshAge(elapsed)&&(stationAge==null||freshAge(stationAge));
  const recovering=primary&&freshFramesNeeded>0&&current;
  const stale=stationStale||failed||!current||recovering;
  return {id,now,elapsed,stationAge,stationStale,failed,recovering,stale,age:Math.max(elapsed??0,stationAge??0)};
}
function staleCamera(){return cameraState().stale}
function feedbackLabel(reason){
  const id=staleCameraId(reason);
  if(id)return titleCase(id)+' camera is stale';
  return ({
    'arm_unready:left':'Left arm feedback is missing','arm_unready:right':'Right arm feedback is missing',
    feedback_stale:'Controller feedback is stale',controller_unavailable:'Controller unavailable',
    workspace_camera_unavailable:'Workspace cameras unavailable',monitor_unready:'Workspace feedback is missing',
    moving:'Robot is moving',camera_stale:'Camera is stale',camera_age_missing:'Camera timestamp unavailable',
    clearance_unavailable:'Clearance not reported',readiness_false:'Station not ready'})[reason];
}
function feedbackReason(camera=cameraState()){
  return feedbackLabel(caps?.readiness_reason)||(camera.stale?titleCase($('camera').value)+' camera is stale':'Waiting for robot feedback');
}
function retryMessage(job){
  return job.cameraIssue?'Will send when '+titleCase(job.named)+' is fresh':'Will send when feedback returns';
}
$('questionsOnly').onclick=()=>openDialog('telemetry');
$('askQuestion').onclick=handle(async()=>{
  const job=retry;
  controls();
  if(!job?.held||!retryValid(job)||$('askQuestion').disabled)return;
  cancelRetry();await ask(job.instruction,'describe');
});
function retryValid(job){
  return live&&!critical&&!lost&&!moving&&!stopping&&sharing&&modelReady&&job.model===verified&&
    job.version===generation&&job.epoch===actionEpoch&&job.camera===$('camera').value&&
    job.edit===editNumber&&job.instruction===$('instruction').value;
}
// Keep the action the operator pressed if freshness changes before release.
// In particular, a late Send now must never rearm an expired draft.
function rememberRetryPress(){
  retryPress=retry&&{job:retry,armed:!!retry.until,sendNow:retry.recovered};
}
$('retryAsk').onpointerdown=rememberRetryPress;
$('retryAsk').onpointercancel=$('retryAsk').onblur=()=>{retryPress=null};
$('retryAsk').onkeydown=event=>{
  if(!event.repeat&&(event.key==='Enter'||event.key===' '))rememberRetryPress();
};
$('retryAsk').onclick=()=>{
  const clicked=retry,press=retryPress;
  retryPress=null;
  if(!clicked||press&&clicked!==press.job)return;
  const armed=press?.armed??!!clicked.until,sendNow=press?.sendNow??clicked.recovered;
  controls();
  if(clicked!==retry)return;
  // A Cancel click at the exact expiry boundary must never turn into Send now.
  if(armed){cancelRetry();controls();return}
  if(retry.expired&&retryValid(retry)){
    if(sendNow){
      const camera=cameraState(clicked.camera);
      if(!cameraReady(clicked,camera)){
        clicked.missedCamera=camera.stale?camera.id:clicked.named;
        controls();return;
      }
      if(retry.recovered&&!busy&&!waitingForFeedback()&&!$('retryAsk').disabled&&!$('send').disabled){
        cancelRetry();return ask(clicked.instruction,clicked.mode,true);
      }
      return;
    }
    if(!retry.recovered&&!$('retryAsk').disabled){armRetry(retry);controls()}
    return;
  }
  if($('retryAsk').disabled)return;
  if(retry.until||!retryValid(retry)){cancelRetry();controls();return}
  if(retry.revision){
    if(!busy&&!waitingForFeedback()&&!$('send').disabled)ask(retry.instruction,retry.mode);
    return;
  }
  armRetry(retry);controls();
};
// A paint can land just ahead of a due timer. Watch only the last two or
// three paints of a manual offer. Neither clock can submit the draft.
function expireOffer(job,deadline){
  if(job!==retry||job.until||!job.recovered)return;
  const left=deadline-performance.now();
  if(left>40){
    retryTimer=setTimeout(()=>expireOffer(job,deadline),left-36);
    return;
  }
  const repaint=()=>{if(job===retry&&!job.until)controls()};
  const beforePaint=()=>{
    if(performance.now()>=deadline)repaint();
    else retryPaint=requestAnimationFrame(beforePaint);
  };
  retryPaint=requestAnimationFrame(beforePaint);
  retryTimer=setTimeout(repaint,Math.max(0,Math.ceil(left)));
}
// This is the only renderer for readiness retries. Use the same snapshot as
// the camera and station labels, including on the exact frame of expiry.
function refreshRetry(camera){
  const job=retry;
  if(!job||job.revision)return;
  clearRetryRefresh();
  if(!retryValid(job)){cancelRetry();return}
  const now=camera.now;
  const subject=job.named===camera.id?camera:cameraState(job.named,now);
  const allowed=job.mode!=='describe'||caps.describe_allowed!==false&&caps.scene_allowed!==false;
  const proofReady=cameraReady(job,camera,subject);
  if(proofReady)job.missedCamera='';
  const recovered=allowed&&!document.hidden&&!busy&&!pending&&caps.ok&&caps.ready!==false&&
    poseTime>job.failedAt&&now-poseTime<=2000&&proofReady;
  job.recovered=recovered;
  if(job.until&&now>=job.until){
    job.until=0;job.expired=job.expiredByTime=true;
    $('retryStatus').classList.remove('armed');
    $('retryAsk').removeAttribute('aria-label');$('retryAsk').classList.add('primary');
    retryHelp(job);
  }
  const name=titleCase(job.named);
  const missed=job.missedCamera&&titleCase(job.missedCamera);
  const title=missed?missed+' went stale as you sent':
    recovered?(job.cameraIssue?name+' camera is live again':'Robot feedback restored'):
    job.expiredByTime?'Stopped waiting for '+(job.cameraIssue?name:'robot feedback'):job.title;
  if($('activityTitle').textContent!==title){write('activityTitle',title);$('activityTitle').title=title}
  const detail=heldDetail(job,camera,subject);
  if($('answer').textContent!==detail)write('answer',detail);
  if(!job.until){
    const checking=!camera.stale&&!recovered;
    if(recovered){
      job.hadOffer=true;
      // Repaint at the current proof's deadline, even if the next JPEG or
      // status response is late. This timer only refreshes the manual offer.
      const age=subject.stationAge==null?Math.max(camera.elapsed,subject.elapsed):camera.elapsed;
      const due=now+(browserLimit()-age)*1000;
      expireOffer(job,Math.min(due,poseTime+2000));
    }
    const next=recovered?'Ready to send':missed?'Not sent. Try again when '+missed+' is live.':
      checking?'Waiting for station feedback':
      job.expiredByTime&&!job.hadOffer?'Still not live after 30 s':'Waiting for a fresh frame';
    if($('retryStatus').textContent!==next)write('retryStatus',next);
    $('retryAsk').disabled=checking;
    const action=recovered?'Send now':checking?'Waiting…':'Try again';
    if($('retryAsk').textContent!==action)write('retryAsk',action);
    return;
  }
  const next=recovered?'Checking readiness':retryMessage(job);
  if($('retryStatus').textContent!==next)write('retryStatus',next);
  if(!recovered||job.lastCheck&&now-job.lastCheck>250)job.since=0;
  job.lastCheck=now;
  if(recovered&&!job.since){
    job.since=now;
    // The usual 500 ms camera interval can outlast the frame's remaining
    // freshness. Allow one early read in this window, only if the same proof
    // is still current. It must pass the ordinary frame attestation.
    job.firstStamp=stamp;
    job.refreshAt=now+Math.max(50,(browserLimit()-camera.elapsed)*500);
  }
  const delay=recovered?Math.min(100,500-(now-job.since),job.until-now,job.refreshAt-now):job.until-now;
  retryTimer=setTimeout(()=>{if(retry===job)retryTick()},Math.max(0,delay));
}
function retryTick(){
  const job=retry;
  if(!job||job.revision)return;
  controls();
  if(job!==retry||!job.until||!job.recovered)return;
  if(job.lastCheck-job.since<500){
    if(job.lastCheck>=job.refreshAt){
      job.refreshAt=Infinity;
      if(stamp===job.firstStamp)frame();
    }
    return;
  }
  cancelRetry();ask(job.instruction,job.mode,true);
}
function requestFailure(error,gap,request){
  if(critical)return;
  const code=error.error_code||(gap?'readiness_dropped':'');
  const messages={
    readiness_dropped:['Waiting for robot feedback','Your request is kept.'],
    revision_changed:['Robot moved','The pose changed while the model was thinking. Ask again.'],
    consent_missing:['Sharing is off','Allow sharing to ask.'],
    invalid_proposal:['Invalid proposal',validationText(error.validation_error)],
    model_unavailable:['Model unavailable',error.diagnostic||'Check the model and try again.']
  };
  const [title,body]=Object.hasOwn(messages,code)?messages[code]:
    ['Request failed','The station refused the request. Open Diagnostics.'];
  panel('config',false);
  if(code==='consent_missing')clear();
  if(code==='model_unavailable'){
    unavailableChoice=modelKey(config());clear();modelReady=false;verified='';shareText();pill('model','Unavailable');
    write('modelStatus',body);panel('config',true);
  }
  resetPreview();show('activity',true);show('unverified',false);
  write('activityTitle',title);$('activityTitle').title=title;
  $('answer').classList.toggle('mono',code==='invalid_proposal');
  write('answer',body);
  if(request&&['readiness_dropped','revision_changed'].includes(code))offerRetry(code,error,request);
}
async function ask(instruction,mode='task',retried=false){
  if(critical)return;
  const gaps=readinessGaps;
  const epoch=actionEpoch,version=generation;
  if(mode==='task'&&caps?.review_connected&&(!caps.ok||caps.ready===false))throw Error('Waiting for the robot to report in.');
  if(!instruction.trim())throw Error('Enter an instruction.');
  if(!live||!sharing||!modelReady||busy||stopping||moving||pending||lost)return;
  const started=performance.now(),camera=$('camera').value,model=verified;
  const request={instruction,mode,model,camera,epoch,version,edit:editNumber,retried};
  loopComplete=true;busy=true;pending=null;resetPreview();
  for(const id of ['decision','binding','unverified','quickTake','quickReplay','runOpen'])show(id,false);
  show('activity',true);write('activityTitle',mode==='describe'?'Question':'Request');
  write('preview','');controls();write('answer','Waiting for the model…');
  try{
    const result=await post('ask',{instruction,mode,camera:$('camera').value},130000);
    if(epoch!==actionEpoch)return;
    if(result.error_code&&result.error_code!=='invalid_proposal'){
      requestFailure(result,false,request);provenance({selected_model:model,elapsed_s:(performance.now()-started)/1000});return;
    }
    if($('instruction').value===instruction&&request.edit===editNumber){$('instruction').value='';draft(true);resizeInput()}
    requestFacts.set(result.id,{model,camera,spec:modelKey(config()),elapsed:(performance.now()-started)/1000});
    display({...result,instruction:result.instruction||instruction,mode},mode==='task');
    try{await recent()}catch{if(epoch===actionEpoch)write('progress','Run history unavailable.')}
  }catch(error){
    if(epoch!==actionEpoch)return;
    requestFailure(error,mode==='task'&&readinessGaps!==gaps,request);
    provenance({selected_model:model,elapsed_s:(performance.now()-started)/1000});
  }finally{if(version===generation){busy=false;$('consent').checked=sharing;controls()}}
}
function submit(){
  controls();
  if(!live){$('robot').click();return}
  if(!modelReady){panel('config',true);return}
  if(!sharing){$('consent').focus();return}
  if($('send').disabled)return;
  const input=$('instruction').value;
  if(!input.trim()){$('instruction').focus();return}
  const describe=input===describeDraft;
  if(holdDraft(input)&&(waitingForFeedback()||staleCamera())){
    resetPreview();
    for(const id of ['decision','unverified','quickTake','quickReplay','runOpen'])show(id,false);
    const camera=$('camera').value;
    offerRetry('readiness_dropped',{image_sent:false,readiness_reason:caps.readiness_reason||(staleCamera()?'camera_stale:'+camera:'')},
      {instruction:input,mode:describe?'describe':'task',model:verified,camera,epoch:actionEpoch,version:generation,edit:editNumber,held:true});
    controls();return;
  }
  if((describe||waitingForFeedback())&&(caps.describe_allowed===false||caps.scene_allowed===false))return;
  return ask(input,describe||waitingForFeedback()?'describe':'task');
}
$('task').onsubmit=handle(submit);
for(const op of ['approve','reject'])$(op).onclick=handle(async()=>{
  controls();
  if(!pending||moving||busy||stopping)return;
  const {proposal_id,revision,plan}=pending;
  const decision={proposal_id,revision};
  if(plan)decision.plan_id=plan.id;
  if(op==='approve'){
    const authorized=!plan||planState()&&$('onSite').checked;
    // The selected frame may age out between the last paint and this click.
    if(!approvalCameraReady(cameraState())){
      missedApproval=pending;controls();return;
    }
    if(!authorized||$('approve').disabled)return;
    if(plan){
      decision.on_site=true;
      if(plan.trajectory_digest)decision.trajectory_digest=plan.trajectory_digest;
    }
  }else if($('reject').disabled)return;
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
  try{
    const response=post(op,decision);
    controls();
    const r=await response;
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
  show('executionProgress',false);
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
    notice(result.confirmed?'Stop confirmed. Renew sharing before asking again.':result.message||'Review cancelled.');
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
function expiredRequest(){
  notice('Proposal expired');
  $('answer').setAttribute('data-expired','');
  expiryCopy();
}
function expiryCopy(){
  if($('operator').open){write('answer','Request a new preview.');return}
  write('answer',!modelReady?'Check a model to ask again.':!sharing?'Allow sharing to ask again.':'');
  if(current?.instruction){
    const again=node('button','Ask again','again');
    again.onclick=()=>{insertPrompt(current.instruction);if(!modelReady)$('model').click();else if(!sharing)$('consent').focus()};
    $('answer').append(again);
  }
}
// Measured displacement only. Never interpolate from elapsed time.
function executionProgress(run,telemetry){
  const box=$('executionProgress');
  box.hidden=true;
  if(!run||!activeRun(run)||critical||stopping||lost||dispatching)return;
  const {side,delta}=motionInfo(run),args=run.proposal?.arguments||{};
  const arm=/_(left|right)$/.exec(run.proposal?.tool)?.[1]||side;
  const xyz=t=>t?.[arm]?.tool_pos_m??t?.tool_pos_m?.[arm]??t?.tool_pos_m;
  const start=xyz(run.before),now=xyz(telemetry);
  const target=delta||[args.dx*1000,args.dy*1000,args.dz!=null?args.dz*1000:args.mm];
  const axis=[0,1,2].filter(i=>Number.isFinite(target[i])&&target[i]!==0)
    .sort((a,b)=>Math.abs(target[b])-Math.abs(target[a]))[0];
  if(axis==null||!Number.isFinite(start?.[axis])||!Number.isFinite(now?.[axis]))return;
  const moved=(now[axis]-start[axis])*1000,goal=target[axis];
  box.dataset.axis='XYZ'[axis];
  box.querySelector('span').textContent='XYZ'[axis]+' '+signed(moved)+' of '+fixed(goal,1).replace(/\.0$/,'').replace('-','−')+' mm';
  box.querySelector('progress').value=Math.max(0,Math.min(1,moved/goal));
  box.hidden=false;
}
async function poll(){
  controls();
  if(stopping||dispatching||polling||(!live&&$('monitor').hidden)||lost&&critical&&caps?.commissioned)return;
  const version=generation;
  const epoch=actionEpoch,status=++statusEpoch;
  polling=true;
  try{
    const previous=pending;
    const s=await api('status',undefined,3000);
    if(version!==generation||epoch!==actionEpoch||status!==statusEpoch)return;
    if(!live){hardwareStatus(s);return}
    // A responding idle owner can report connected=false solely for camera age.
    // Never downgrade a transport failure, changed station or uncertain motion.
    const idleStale=s.ok===false&&staleCameraId(s.readiness_reason)&&!s.moving&&!s.active&&
      (!s.execution||s.execution==='idle')&&!moving&&!dispatching&&!stopping&&!critical&&!lost&&!activeRun(current);
    if(s.instance!==caps.instance||!s.connected&&!(s.review_connected&&!s.ok)&&!idleStale){disconnect(!!s.connected);return}
    if(caps.commissioned)observeTask(s,current);
    feedback(s);
    if(previous===pending&&pending&&(s.revision!==pending.revision||s.pending_proposal_id!==pending.proposal_id)){
      if(s.review_connected){
        clear();expiredRequest();
        return;
      }
      clear();
      if(current?.plan){
        const expired=await api('runs/'+current.id);
        if(epoch!==actionEpoch||expired.id!==current?.id)return;
        display(expired);
      }
      expiredRequest();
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
      }else{
        const sample=r.samples?.at(-1);
        if(sample){
          const t=sample.telemetry||sample.measured||sample;
          if(t.tool_pos_m||t.left?.tool_pos_m||t.right?.tool_pos_m)executionProgress(r,t);
        }
        if(r.plan)write('measured','Executing · '+(r.phase||'')+' · '+r.task_id+' · '+(r.samples?.length||0)+' measurements');
      }
    }
  }catch{if(version===generation&&epoch===actionEpoch)disconnect()}finally{polling=false}
}
setInterval(frame,500);setInterval(poll,850);
setInterval(()=>{
  if(live&&caps?.simulated&&activeRun(current)&&!document.hidden&&!stopping&&!dispatching&&!polling)poll();
},120);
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
      return [titleCase(side),d.tool_pos_m?'Δ tool '+xyzText(d.tool_pos_m):'',
        d.joints_rad?'Δ joints '+d.joints_rad.map(degrees).join(', '):'',
        d.gripper_rad!=null?'Δ gripper '+degrees(d.gripper_rad):''].filter(Boolean).join(' · ');
    }).join('\n'));
  }else if(!single&&run.plan)write('tracking',feedbackText(run)||'Station plan · '+runLabel(run));
  const digest=f=>f?.sha256||f?.frame_sha256||f?.digest;
  const seen=new Set();
  const captures=Object.entries(run.frames).filter(([,f])=>{
    if(!f?.url)return false;
    const key=digest(f)||f.url;
    if(seen.has(key))return false;
    seen.add(key);return true;
  });
  $('frames').replaceChildren(...captures.map(([name,f])=>{
    const figure=document.createElement('figure'),img=new Image(),caption=document.createElement('figcaption');
    img.onerror=()=>{img.hidden=true};img.crossOrigin='anonymous';img.alt=run.camera+' '+name+' motion';img.src=base+f.url;
    caption.textContent=(captures.length===1?'Recorded frame':titleCase(name))+(run.camera?' · '+titleCase(run.camera):'');
    caption.title=[f.sha256,f.stamp!=null?f.stamp+' ns':''].filter(Boolean).join(' · ');
    figure.append(img,caption);return figure;
  }));
  show('replay',!!run.frames.during||!run.simulated&&!!run.frames.after);
  show('take',!!run.proposal&&(run.state==='done'||!run.simulated&&['blocked','rejected','aborted','stopped'].includes(run.state))&&caps.tools.length>0&&caps.tools.some(t=>t.name===run.proposal.tool));
  if(run.parent_id&&run.proposal){
    show('learning',true);
    write('pair','Original request · '+(run.instruction||'—')+'\nProposed · '+action({...run,proposal:run.original})+' → Corrected · '+action(run));
    reports(run.artifacts||{},run.simulated&&run.state==='done');
  }
}
const mse=n=>Number.isFinite(n)?n.toExponential(2):'—';
const winner=e=>e.mse===e.baseline_mse?'Equal error':e.mse>e.baseline_mse?'Baseline wins':'Candidate wins';
function rememberEval(r){
  const e=r.artifacts?.eval;
  if(![e?.mse,e?.baseline_mse].every(Number.isFinite))return;
  const source=r.simulated?'Sim':r.physical_accuracy_eligible===true&&r.state==='done'?'Physical':'Review';
  evaluations.set(r.id,{title:runTitle(r),source,e});
}
let training=false;
$('runAll').onclick=handle(async()=>{
  const run=selectedRun,epoch=actionEpoch;
  if(training||!run?.parent_id||!run.simulated||run.state!=='done')return;
  training=true;$('runAll').disabled=true;
  try{
    for(const op of ['export','train','eval']){
      if(epoch!==actionEpoch||selectedRun!==run||busy||moving||stopping||critical||!$('historyDialog').open)return;
      if(run.artifacts?.[op])continue;
      if($(op).disabled)return;
      await $(op).onclick(new Event('click'));
      if(!run.artifacts?.[op])return;
    }
    loadEvals();
  }finally{training=false;if(selectedRun===run)reports(run.artifacts||{},true)}
});
$('quickTrain').onclick=()=>{
  if(current?.state!=='done'||!current.parent_id||!current.simulated)return;
  historyRun(current);openDialog('historyDialog');$('learning').scrollIntoView();$('runAll').click();
};
function reports(a,done){
  $('runAll').disabled=training||!done||!!a.eval;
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
  const dataset=a.export?.dataset;
  write('datasetId',dataset?'Dataset · '+shortId(String(dataset).split('/').filter(Boolean).at(-1)):'');
  write('report',a.train?.recipe||'');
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
  slider.hidden=slider.parentElement.hidden=rows.length===1;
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
    const timing=row.label?[titleCase(row.label),Number.isFinite(offset)?'+'+formatLatency(offset*1000):'']:
      [Number.isFinite(elapsed)?formatLatency(elapsed*1000):'',telemetry(row)];
    const summary=rows.length===1?['Recorded frame',selectedRun?.camera?titleCase(selectedRun.camera):''].filter(Boolean).join(' · '):
      ['Frame '+(1+Number(slider.value))+' of '+rows.length,...timing].filter(Boolean).join(' · ');
    // Wrap between readings, keeping each number with its unit on narrow screens.
    $('metrics').replaceChildren(...summary.split(/(?<= [·/]) /).flatMap((part,i)=>
      i?[' ',node('span',part)]:[node('span',part)]));
  };
  show('frames',false);show('player',true);write('replay','Show captures');slider.oninput();
  if(!slider.hidden)slider.focus({preventScroll:true});
  $('player').scrollIntoView({block:'nearest'});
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
// Comparison consent belongs to one frame and one exact set of checked destinations.
let compareSource=null,evalTab='policies',evalSource='simulated',evalEpoch=0;
const series=['#c3a9e5','#7fd1c7','#e3b47c'];
function syncChecked(reply){
  if(!Array.isArray(reply.checked_models))return;
  checkedModels.clear();
  for(const spec of reply.checked_models)rememberChecked(spec);
}
function rememberChecked(spec){
  const key=spec.protocol==='codex'?'codex':spec.endpoint===offlineEndpoint&&spec.model===offlineModel?'local':'http';
  const model={protocol:spec.protocol,model:spec.model,endpoint:spec.endpoint||''};
  const previous=checkedModels.get(modelKey(model));
  const latency=spec.last_latency_s??(spec.last_latency_ms!=null?spec.last_latency_ms/1000:previous?.latency);
  checkedModels.set(modelKey(model),{spec:model,key,destination:destination(model,key),latency,requests:spec.requests??previous?.requests});
}
function friendlyDestination(raw){
  if(!raw)return '—';
  if(/^(openai|codex)\b/i.test(raw))return 'OpenAI';
  try{
    const url=new URL(raw);
    return (['localhost','127.0.0.1'].includes(url.hostname)?'Local endpoint · ':'')+url.host;
  }catch{return raw}
}
function destination(spec,key){
  return key==='codex'?'OpenAI':key==='local'?'Stays on this computer':spec.endpoint;
}
function validity(m){
  const eligible=m.eligible_requests??Math.max(0,m.requests-(m.readiness_drops||0));
  return eligible?m.valid_proposals+' of '+eligible:'—';
}
function clearComparison(){
  comparison=null;compareSource=null;
  $('compareConsent').checked=false;
  $('columns').replaceChildren();$('overlays').replaceChildren();
  $('frozenFrame').removeAttribute('src');show('frozenFrame',false);
  show('compareResults',false);write('agreement','');
  $('compareDialog').close();
}
function selectedModels(){
  return [...$('destinations').querySelectorAll('input:checked')].map(el=>el.entry);
}
function compareScope(){
  if(comparison){
    comparison=null;show('compareResults',false);write('agreement','');
    write('compareStatus','Compare again to capture the new selection.');
  }
  $('compareShare').title=selectedModels().map(m=>m.destination).join(' · ');
  const items=selectedModels(),cam=titleCase(compareSource?.camera||$('camera').value);
  $('compareConsent').checked=false;
  write('compareShare','Allow one '+cam+' image, the instruction and tool definitions for these '+items.length+' models');
  [...$('destinations').children].forEach(label=>{
    const index=items.indexOf(label.firstChild.entry);
    label.dataset.series=index<0?'':'ABC'[index]||'';
  });
  controls();
}
function platformControls(locked,fresh){
  $('evalsOpen').disabled=!live||lost;
  $('compareOpen').disabled=$('evalCompare').disabled=locked||!live||lost;
  $('compareOpen').title=checkedModels.size<2?'Check a second model to compare':'Compare checked models';
  $('anotherModel').disabled=locked||!live||lost;
  if(comparison&&comparison.pose_revision!==(caps?.pose_revision??caps?.revision))comparison.drift=true;
  if(!$('compareDialog').open)return;
  const n=selectedModels().length;
  $('compareStart').disabled=locked||!fresh||waitingForFeedback()||n<2||n>3||!$('compareConsent').checked;
  if(!comparison)return;
  const changed=$('comparePrompt').value.trim()!==comparison.instruction;
  if(comparison.pose_revision==null||comparison.pose_revision!==(caps.pose_revision??caps.revision))comparison.drift=true;
  if(comparison.drift)write('compareStatus','Robot moved since this frame · Compare again');
  for(const el of $('columns').querySelectorAll('.use-result'))
    el.disabled=locked||!fresh||waitingForFeedback()||changed||comparison.drift||!el.valid;
}
function openCompare(source,preferred){
  if(!live||busy||moving||stopping||critical)return;
  cancelRetry();
  if(checkedModels.size<2){
    document.querySelector('dialog[open]')?.close();
    panel('config',true);write('modelStatus','Check a second model to compare.');
    $('modelStatus').scrollIntoView({block:'nearest'});return;
  }
  if(!preferred&&comparison&&(!source||source.id===compareSource?.id)){
    openDialog('compareDialog');controls();return;
  }
  clearComparison();compareSource=source;
  write('compareStart','Compare on one frame');
  $('comparePrompt').value=source?.instruction||$('instruction').value;
  $('comparePrompt').readOnly=!!source;$('comparePrompt').rows=source?1:2;
  const choices=[...checkedModels.values()].filter(m=>{
    const family=({codex:'codex',local:'offline',http:'byo'})[m.key];
    const compatible=caps.compatible_models?.find(c=>c.family===family);
    if(catalog)return entries().some(e=>isPlanner(e)&&samePlanner(e,m.spec)&&e.actions?.includes('compare')&&
      (!e.cameras?.length||e.cameras.some(c=>(c.id||c)===(source?.camera||$('camera').value))));
    return !caps.compatible_models?.length||compatible&&(!compatible.cameras?.length||compatible.cameras.some(c=>(c.id||c)===(source?.camera||$('camera').value)));
  });
  if(preferred)choices.sort((a,b)=>Number(modelKey(b.spec)===modelKey(preferred))-Number(modelKey(a.spec)===modelKey(preferred)));
  $('destinations').replaceChildren(...choices.map((entry,i)=>{
    const label=node('label','','share'),check=node('input');
    check.type='checkbox';check.checked=i<3;check.entry=entry;check.onchange=compareScope;
    label.title=entry.destination;label.append(check,modelDisplay(entry.spec.model)+' · '+friendlyDestination(entry.destination));return label;
  }));
  write('compareStatus',choices.length<2?'Check a second model in the model menu to compare.':
    source?'This station captures a new '+titleCase(source.camera)+' frame for the selected models.':'Choose two or three checked models.');
  openDialog('compareDialog');compareScope();
}
$('compareOpen').onclick=$('evalCompare').onclick=()=>openCompare(null);
$('anotherModel').onclick=()=>openCompare(current);
$('compareConsent').onchange=controls;
$('comparePrompt').oninput=controls;
$('compareDialog').onclose=()=>{if(!$('compareDialog').open)$('compareConsent').checked=false};
const validResult=r=>r.valid===true&&!invalidRun(r)&&!r.error_code&&!!r.action?.tool;
function changeChips(action,delta){
  const args=action?.arguments||{},tool=action?.tool||'';
  if(tool==='forward'&&Number.isFinite(args.cm))return ['Forward '+args.cm+' cm'];
  const turn=args.degrees??args.deg;
  if(tool==='turn'&&Number.isFinite(turn))return ['Turn '+signed(turn)+'°'];
  if(/gripper/.test(tool)&&Number.isFinite(args.pos))return ['Gripper → '+degrees(args.pos)];
  if(Number.isFinite(args.mm))return [(/lift/.test(tool)?'Z ':'')+signed(args.mm)+' mm'];
  return (delta||['dx','dy','dz'].map(k=>args[k]*1000)).flatMap((v,i)=>
    Number.isFinite(v)&&Math.abs(v)>.001?['XYZ'[i]+' '+signed(v)+' mm']:[]);
}
function compareDeltas(r){
  const d=r.deltas??r.delta_mm;
  const chips=changeChips(r.action,Array.isArray(d)?d:null);
  if(chips.length||!d||Array.isArray(d))return chips;
  return changeChips({...r.action,arguments:d});
}
function comparePaths(results){
  const svg=$('overlays');svg.replaceChildren();
  const routes=results.map(r=>{
    if(!validResult(r))return [];
    const pts=motionInfo({preview:r.preview}).points;
    if(pts.length>1)return pts;
    const {dx,dy,dz}=r.action.arguments||{};
    const mm=r.action.arguments?.mm;
    if(Number.isFinite(mm)&&/lift/.test(r.action.tool))return [[0,0,0],[0,0,mm/1000]];
    return [dx,dy,dz].every(Number.isFinite)?[[0,0,0],[dx,dy,dz]]:[];
  });
  const paths=routes.map(route=>route.map(([x,y,z=0])=>[x-.5*y,z+.35*y]));
  write('overlayKey','');
  if(!paths.flat().length){svg.style.display='none';return}
  svg.style.display='block';
  // Keep a separate label lane. Two near-coincident targets still need
  // different labels, while truly identical endpoints share an equality label.
  const map=projection(paths.flat(),16,16,142,90,.01);
  const targets=new Map();
  const mark=(tag,attrs)=>{
    const el=document.createElementNS(svg.namespaceURI,tag);
    for(const [key,value] of Object.entries(attrs))el.setAttribute(key,value);
    svg.append(el);return el;
  };
  paths.forEach((path,i)=>{
    if(!path.length)return;
    const points=path.map(map),[x,y]=points.at(-1),color=series[i],r=4+i*3;
    mark('polyline',{points:points.join(' '),fill:'none',stroke:color,'stroke-width':2});
    mark('circle',{cx:x,cy:y,r,stroke:color,fill:'none'});
    const key=JSON.stringify(routes[i].at(-1));
    const letters=targets.get(key)?.letters||[];
    letters.push('ABC'[i]);targets.set(key,{x,y,r,color,letters});
  });
  const callouts=[...targets.values()].sort((a,b)=>a.y-b.y);
  const labelX=Math.max(...callouts.map(t=>t.x))+28;
  let previous=-10;
  for(const [index,{x,y,r,color,letters}] of callouts.entries()){
    const center=Math.min(106-26*(callouts.length-1-index),Math.max(previous+26,y));
    previous=center;
    mark('line',{x1:x+r+2,y1:y,x2:labelX-10,y2:center,stroke:color,'stroke-opacity':.55});
    const label=mark('text',{x:labelX,y:center+4,'text-anchor':'start',fill:color});
    label.textContent=letters.join(' = ');
    const key=node('span',label.textContent);key.style.color=color;$('overlayKey').append(key);
  }
}
async function frozenCapture(batch){
  const frame=batch.frame||batch.frames?.before;
  const url=frame?.url||batch.frame_url;
  const digest=frame?.sha256||batch.frame_sha256;
  if(!digest||!url)return;
  try{
    let bytes;
    {
      if(!/^\/v1\//.test(url))return;
      const response=await fetch(base+url,{headers:{'X-RoboRun-Session':session},credentials:'omit',redirect:'error',cache:'no-store',targetAddressSpace:'loopback',signal:AbortSignal.timeout(5000)});
      if(!response.ok||response.headers.get('X-RoboRun-Frame-Redacted')!=='true'||
        response.headers.get('X-RoboRun-Simulated')!==String(caps.simulated)||
        !(Number(response.headers.get('X-RoboRun-Capture-Monotonic-Ns'))>0)||
        response.headers.get('X-RoboRun-Frame-SHA256')!==digest)return;
      bytes=await response.arrayBuffer();
    }
    const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),n=>n.toString(16).padStart(2,'0')).join('');
    if(hash!==digest||comparison!==batch)return;
    const img=$('frozenFrame'),src=URL.createObjectURL(new Blob([bytes],{type:'image/jpeg'}));
    img.onload=img.onerror=()=>{URL.revokeObjectURL(src);show('frozenFrame',!!img.naturalWidth&&comparison===batch)};
    img.src=src;
  }catch{/* Never substitute a later live image. */}
}
function renderComparison(batch,items){
  comparison=batch;batch.instruction??=$('comparePrompt').value.trim();
  const results=batch.results.slice(0,3);
  const time=new Date(typeof batch.captured_at==='number'?batch.captured_at*1000:batch.captured_at);
  const meta=[titleCase(batch.camera),Number.isFinite(+time)?time.toLocaleTimeString(undefined,{hourCycle:'h23',hour:'2-digit',minute:'2-digit'}):'','One pose'].filter(Boolean).join(' · ');
  $('captureMeta').title='Pose '+batch.pose_revision+' · Frame '+batch.frame_id;
  write('compareStart','Compare again');
  $('pager').replaceChildren(...results.map((_,i)=>{
    const b=node('button','ABC'[i]);b.setAttribute('aria-label','Show result '+b.textContent);
    b.onclick=()=>$('columns').children[i].scrollIntoView({inline:'start',block:'nearest'});return b;
  }));
  write('captureMeta',meta);write('compareStatus','');
  show('compareResults',true);frozenCapture(batch);comparePaths(results);
  $('columns').style.setProperty('--count',results.length);
  const hasClearance=results.some(r=>validResult(r)&&Number.isFinite(r.clearance_mm));
  $('columns').style.setProperty('--comparison-rows',hasClearance?9:8);
  $('columns').replaceChildren(...results.map((r,i)=>{
    const valid=validResult(r),column=node('article','','compare-column');
    column.style.setProperty('--series',series[i]);
    const status=node('strong',valid?'Valid':invalidRun(r)?'Invalid':'Unavailable');
    status.prepend(node('i','','dot '+(valid?'good':'warn')));
    const model=typeof r.model==='string'?r.model:r.model?.model||items[i]?.spec.model;
    const title=node('strong','ABC'[i]+' · '+modelDisplay(model));title.setAttribute('role','heading');title.setAttribute('aria-level','3');
    const chips=node('div','','compare-deltas');
    if(valid)chips.append(...compareDeltas(r).map(s=>node('span',s,'chip')));
    if(!chips.children.length)chips.textContent='—';
    const details=node('details');details.append(node('summary','Details'),node('p',meta+' · '+items[i].destination));
    if(!valid&&invalidRun(r)&&r.validation_error)details.append(node('p',validationDetail(r.validation_error),'mono'));
    const use=node('button','Use this','use-result');use.hidden=!valid;use.valid=valid;use.disabled=true;
    use.onclick=()=>useComparison(batch,r);
    const field=(name,value,cls='')=>{
      const box=node('div','','compare-field');
      box.append(node('small',name),value instanceof HTMLElement?value:node('span',value,cls));return box;
    };
    column.append(title,status,field(valid?'Action':'Validation',valid?action({proposal:r.action}):invalidRun(r)?validationText(r.validation_error):'—','mono'),
      field('Change',chips),
      ...hasClearance?[field('End clearance',valid&&Number.isFinite(r.clearance_mm)?distance(r.clearance_mm):'—')]:[],
      field('Latency',formatLatency(r.latency_ms??(Number.isFinite(r.latency_s)?r.latency_s*1000:null))),
      field('Destination',friendlyDestination(items[i]?.destination)),use,details);
    return column;
  }));
  const all=results.every(validResult),keys=new Set(results.flatMap(r=>validResult(r)?Object.keys(r.action.arguments||{}):[]));
  const differences=all?[...keys].filter(k=>new Set(results.map(r=>values(r.action.arguments?.[k]))).size>1):['validity'];
  if(all&&new Set(results.map(r=>r.action.tool)).size>1)differences.unshift('action');
  const describe=k=>{
    if(/^(mm|cm|m)$/.test(k))return 'distance';
    if(!/^d[xyz]$/.test(k))return /^(degrees?|deg|rad)$/.test(k)?'angle':k.replaceAll('_',' ');
    return k[1].toUpperCase()+' ('+results.map(r=>Number.isFinite(r.action.arguments[k])?+fixed(r.action.arguments[k]*1000,1)+' mm':'—').join(' vs ')+')';
  };
  $('agreement').className=differences.length?'warn':'good';
  write('agreement',differences.length?'Differs in: '+[...new Set(differences.map(describe))].join(', '):'Same action');
  controls();
  if(matchMedia('(max-width:900px)').matches&&$('compareDialog').open){
    $('compareResults').scrollIntoView({block:'start'});
  }
}
$('compareForm').onsubmit=handle(async()=>{
  controls();
  if($('compareStart').disabled||!$('compareConsent').checked)return;
  const items=selectedModels(),instruction=$('comparePrompt').value.trim();
  if(!instruction)return;
  const camera=compareSource?.camera||$('camera').value;
  const models=items.map(m=>m.spec);
  const body={instruction,camera,models,mode:'task'};
  const epoch=actionEpoch,version=generation;
  busy=true;comparison=null;loopComplete=true;
  sharing=false;$('consent').checked=$('onSite').checked=false;
  pending=null;show('decision',false);show('activity',false);
  show('compareResults',false);show('frozenFrame',false);write('agreement','');
  write('compareStatus','Comparing one capture…');
  $('columns').style.setProperty('--count',items.length);
  $('columns').replaceChildren(...items.map(({spec},i)=>{
    const cell=node('article','','compare-column checking');
    cell.style.setProperty('--series',series[i]);
    cell.append(node('strong','ABC'[i]+' · '+modelDisplay(spec.model)),node('span','Waiting for response…','hint'));
    return cell;
  }));
  $('pager').replaceChildren();$('overlays').replaceChildren();write('overlayKey','');write('captureMeta','Capturing '+titleCase(camera)+'…');
  show('compareResults',true);
  for(const field of $('compareForm').elements)field.disabled=true;
  controls();
  try{
    const grant=await post('consent',{models,cameras:[camera],data,simulated:caps.simulated});
    if(epoch!==actionEpoch||!$('compareDialog').open)return;
    if(grant.cameras?.length!==1||grant.cameras[0]!==camera||!Array.isArray(grant.models)||
      grant.models.length!==models.length||models.some((m,i)=>{
        const spec=grant.models[i];
        return m.model!==spec.model||m.protocol!==spec.protocol||
          m.endpoint!==(m.protocol==='codex'&&spec.endpoint===undefined?'':spec.endpoint);
      }))throw Error();
    const batch=await post('compare',body,130000);
    if(epoch!==actionEpoch||!$('compareDialog').open)return;
    if(!Array.isArray(batch.results)||batch.results.length!==items.length)throw Error();
    renderComparison(batch,items);
  }catch(e){
    if(epoch===actionEpoch)show('compareResults',false);
    if(epoch===actionEpoch)write('compareStatus',e.error_code==='revision_changed'?'Robot moved since this frame · Compare again':
      e.error_code==='consent_missing'?'Check sharing for each destination.':'Comparison unavailable on this station. Check model access and station support.');
  }finally{
    if(generation===version){
      for(const field of $('compareForm').elements)field.disabled=false;
      $('compareConsent').checked=false;busy=false;controls();
    }
  }
});
async function useComparison(batch,r){
  controls();
  if(comparison!==batch||batch.instruction!==$('comparePrompt').value.trim()||batch.drift||!validResult(r)||$('image').hidden||busy||moving||stopping||critical||lost||!live||waitingForFeedback())return;
  const version=generation,epoch=actionEpoch;
  busy=true;controls();
  try{
    const run=await post('select',{frame_id:batch.frame_id,pose_revision:batch.pose_revision,result_id:r.id});
    if(epoch!==actionEpoch||comparison!==batch||batch.drift)return;
    if(run.state!=='proposed'||!run.proposal_id||!run.id||invalidRun(run)||run.revision!==batch.pose_revision||
      !run.proposal||caps.commissioned&&!run.plan)throw Error();
    clearComparison();display(run,true);
  }catch(e){
    if(comparison===batch){
      if(e.error_code==='revision_changed')batch.drift=true;
      write('compareStatus','Selection unavailable. Compare again.');
    }
  }finally{if(version===generation){busy=false;controls()}}
}
async function loadEvals(){
  const version=generation,ticket=++evalEpoch;
  let result;
  try{result=await api('agent/evals')}catch{/* Older stations expose only History. */}
  if(version!==generation||ticket!==evalEpoch)return;
  evalData=result||null;
  if($('models').open&&section==='policy')renderCatalog();
  if($('evals').open){
    renderEvals();
    if(!result?.policies?.length){
      for(const run of summaries){
        if(!run.parent_id||run.state!=='done'||evaluations.has(run.id))continue;
        if(!$('evals').open||!live||moving||stopping||version!==generation||ticket!==evalEpoch)return;
        try{rememberEval(await api('runs/'+run.id))}catch{continue}
        renderEvals();
      }
    }
  }
  controls();
}
function historyPolicies(){
  const rows=[];
  for(const [id,{title,source,e}] of evaluations){
    if(source==='Review')continue;
    const shared={source:source==='Sim'?'simulated':'physical',frame_count:e.frames,baseline_mse:e.baseline_mse,run_id:id};
    rows.push({...shared,id,name:'Baseline',mse:e.baseline_mse,status:source==='Sim'?'active':'candidate'},
      {...shared,id,name:'Candidate · '+title,mse:e.mse,status:'not_activated'});
  }
  return rows;
}
function scoreBar(text,ratio){
  const bar=node('span',text,'score-bar mono');
  bar.style.setProperty('--score',Math.min(100,Math.max(0,ratio*100))+'%');
  return bar;
}
function historyModels(){
  const rows=new Map();
  const corrected=new Set(summaries.filter(r=>r.state==='done'&&r.parent_id).map(r=>r.parent_id));
  for(const r of summaries){
    const model=r.selected_model||r.model?.model;
    if(!model||r.parent_id)continue;
    const source=r.simulated?'simulated':r.measurement_source==='fixture'?'review':'physical';
    const dest=r.protocol==='codex'?'OpenAI':r.model?.endpoint||'Recorded runs';
    const key=JSON.stringify([source,model,dest]);
    if(!rows.has(key))rows.set(key,{model,destination:dest,source,requests:0,eligible_requests:0,
      valid_proposals:0,corrected:0,rejected:0,approved:0,readiness_drops:0,times:[]});
    const row=rows.get(key);
    row.requests++;
    if(r.error_code==='readiness_dropped'){row.readiness_drops++;continue}
    if(Number.isFinite(r.latency_s))row.times.push(r.latency_s);
    if(r.mode!=='task'&&!r.proposal&&!invalidRun(r))continue;
    row.eligible_requests++;
    if(r.proposal&&!invalidRun(r))row.valid_proposals++;
    if(r.approval===true||r.state==='done')row.approved++;
    if(r.state==='rejected')row.rejected++;
    if(corrected.has(r.id))row.corrected++;
  }
  return [...rows.values()].map(row=>{
    const t=row.times.sort((a,b)=>a-b),n=t.length;
    if(n)row.median_latency_s=(t[Math.floor(n/2)]+t[Math.floor((n-1)/2)])/2;
    return row;
  });
}
function relativeTime(raw){
  if(!raw)return '—';
  const seconds=(Date.now()-new Date(typeof raw==='number'&&raw<1e12?raw*1000:raw))/1000;
  if(!Number.isFinite(seconds)||seconds>315576000)return '—';
  if(seconds>2592000)return new Date(Date.now()-seconds*1000).toLocaleDateString();
  return seconds<60?'Just now':seconds<3600?Math.floor(seconds/60)+' min ago':seconds<86400?Math.floor(seconds/3600)+' h ago':Math.floor(seconds/86400)+' d ago';
}
const baseline=p=>p.name==='Baseline'||p.id==='hold-v1'||p.name==='hold-v1'||p.kind==='baseline'||p.baseline===true;
function policyComparison(ratio,full=true){
  if(!Number.isFinite(ratio)||ratio<0)return '';
  if(ratio===1)return 'Matches baseline';
  if(!ratio)return 'Zero error';
  const factor=ratio>1?ratio:1/ratio;
  const amount=factor>1e6?'Over 1,000,000':factor.toLocaleString('en-US',{maximumSignificantDigits:3});
  return amount+'× '+(ratio>1?'worse':'better')+(full?' than baseline':'');
}
function policyTitle(p){
  if(baseline(p)||p.display_name==='Baseline')return 'Baseline';
  const id=p.run_id||p.correction_run_ids?.[0];
  const run=id&&summaries.find(r=>r.id===id);
  const proposal=p.correction_action||run?.proposal;
  if(proposal?.tool&&!invalidRun(run||{}))return 'Candidate · '+runTitle({proposal,tools:run?.tools});
  const published=catalog?.entries.find(e=>e.checkpoint?.id===p.id&&e.category==='policy')?.display_name;
  const names=[p.display_name,published,p.correction_title,p.title,/^Candidate\s*·/i.test(p.name)?p.name:''];
  for(const name of names){
    if(typeof name!=='string')continue;
    const label=name.replace(/^Candidate\s*·\s*/i,'').trim();
    if(label&&label!=='Candidate'&&!/\b[0-9a-f]{8,}\b|[=_]/i.test(label))return 'Candidate · '+humanReason(label);
  }
  const raw=p.title||run?.instruction||p.name||'';
  const parsed=/using\s+([\w ]+?)\s+with\s+(\w+)=(-?\d+(?:\.\d+)?)/i.exec(raw);
  if(parsed)return 'Candidate · '+toolLabel(parsed[1])+' '+unitText(parsed[3]+' '+parsed[2]);
  return 'Candidate'+(evaluations.get(id)?.title?' · '+evaluations.get(id).title:'');
}
let evalScroll=0;
function linkedRun(id,label='Open run ›'){
  const b=node('button',label,'text-button linked-run');
  b.onclick=handle(async()=>{
    if(moving||stopping)return;
    const run=await api('runs/'+encodeURIComponent(id));
    if(!$('evals').open||moving||stopping)return;
    evalScroll=$('evals').querySelector('.dialog-body').scrollTop;
    closePolicy();historyRun(run);show('backEvals',true);openDialog('historyDialog');
  });
  return b;
}
$('backEvals').onclick=()=>{
  openDialog('evals');$('evals').querySelector('.dialog-body').scrollTop=evalScroll;
};
let policyTrigger;
const evalBody=$('evals').querySelector('.dialog-body');
function closePolicy(){
  show('policyDrawer',false);show('policyShade',false);
  evalBody.inert=false;
  if($('evals').open)policyTrigger?.focus({preventScroll:true});
  policyTrigger=null;
}
$('evals').addEventListener('close',closePolicy);
function policyDetails(p,change,trigger){
  policyTrigger=trigger;
  const box=$('policyDetail'),title=policyTitle(p);
  box.replaceChildren(node('small',titleCase(p.source)+' policy'),node('h2',title));
  const fields=node('dl');
  for(const [label,value] of [['Held-out MSE',mse(p.mse)],['vs baseline',change],['Frames',p.frame_count??'—'],
    ['Status',titleCase(p.status||'candidate')],['Trained',baseline(p)&&!p.trained_at?'Built-in':relativeTime(p.trained_at)]])
    fields.append(node('dt',label),node('dd',value));
  const steps=node('div','','row');
  const evaluated=Number.isFinite(p.mse),trained=!baseline(p)&&!!(p.trained_at||evaluated||p.policy_id);
  for(const [label,done] of [['Export',trained||p.dataset_id],['Train',trained],['Evaluate',evaluated]])
    steps.append(node('span',(done?'✓ ':'')+label,'chip'+(done?' good':'')));
  box.append(fields,steps,node('p','Correction runs'));
  const ids=new Set([p.run_id,...p.correction_run_ids||[]].filter(Boolean));
  if(!ids.size)box.append(node('p','No linked runs.','hint'));
  for(const id of ids){
    const run=summaries.find(r=>r.id===id);
    const link=linkedRun(id,run?runTitle(run):'Open run · '+id.slice(0,8));
    if(run)link.append(node('time',runTime(run)));
    box.append(link);
  }
  evalBody.inert=true;
  show('policyShade',true);show('policyDrawer',true);
  $('policyDrawer').scrollTop=0;$('drawerClose').focus({preventScroll:true});
}
new ResizeObserver(()=>$('evals').style.setProperty('--sheet-top',evalBody.offsetTop+'px')).observe(evalBody);
function renderEvals(){
  const policies=evalTab==='policies',list=$('leaderboard');
  for(const [id,selected] of [['modelsTab',!policies],['policiesTab',policies],['simSource',evalSource==='simulated'],['physicalSource',evalSource==='physical']])
    {
      $(id).setAttribute('aria-pressed',String(selected));$(id).setAttribute('aria-selected',String(selected));$(id).tabIndex=selected?0:-1;
    }
  show('sources',policies);show('evalCompare',!policies);closePolicy();
  const headers=policies?['Policy','Source','Held-out MSE','vs baseline','Frames','Status','Trained']:
    ['Model','Requests','Valid proposals','Approved','Corrected','Rejected','Median latency','Not ready'];
  write('metric',policies?'Held-out MSE · Lower is better · Log scale':'Requests on this robot · Not ready requests are excluded from validity.');
  list.dataset.tab=evalTab;
  list.replaceChildren();
  const row=(cells,button=false)=>{
    const tr=node('div','','eval-row');
    cells.forEach((v,i)=>{
      const el=v instanceof HTMLElement?v:node('span',v??'—');
      el.dataset.label=headers[i];
      if(button&&!i){
        const name=node('button','','policy-title');
        name.append(el);tr.append(name);
      }else tr.append(el);
    });
    list.append(tr);return tr;
  };
  const heading=row(headers);
  if(!policies)heading.children[4].title='Of approved requests, how many were corrected';
  if(policies){
    const records=evalData?.policies?.length?evalData.policies:historyPolicies();
    const entries=records.filter(p=>p.source===evalSource&&(evalSource!=='physical'||p.physical_accuracy_eligible!==false));
    const scores=entries.map(p=>p.mse).filter(n=>Number.isFinite(n)&&n>0);
    const floor=scores.length?Math.log10(Math.min(...scores))-1:0;
    const range=scores.length?Math.log10(Math.max(...scores))-floor:1;
    if(scores.length){
      const ticks=node('div','','log-ticks');
      for(const fraction of [0,.5,1])ticks.append(node('span',(10**(floor+range*fraction)).toExponential(1)));
      list.append(ticks);
    }
    entries.sort((a,b)=>Number(b.status==='active')-Number(a.status==='active')||(a.mse??Infinity)-(b.mse??Infinity));
    for(const p of entries){
      const ratio=p.ratio_vs_baseline??(p.baseline_mse>0&&Number.isFinite(p.mse)?p.mse/p.baseline_mse:null);
      const change=baseline(p)?'Baseline':policyComparison(ratio,false)||'—';
      const source=node('span',titleCase(p.source),'chip');source.dataset.mode=p.source==='physical'?'review':'sim';
      const frames=node('span',p.frame_count??'—');
      if(p.frame_count!=null&&p.frame_count<30)frames.append(node('small','Too few to trust','warn'));
      const tr=row([node('strong',policyTitle(p).replace(/(\d) (?=mm\b|cm\b)/g,'$1\u00a0')),source,scoreBar(mse(p.mse),p.mse>0?(Math.log10(p.mse)-floor)/range:0),
        node('span',change,ratio!=null&&ratio<1?'good':'hint'),frames,titleCase(p.status||'candidate'),baseline(p)&&!p.trained_at?'Built-in':relativeTime(p.trained_at)],true);
      const ids=[...new Set([p.run_id,...p.correction_run_ids||[]].filter(Boolean))];
      if(ids.length===1){
        const cell=tr.lastElementChild;
        cell.append(linkedRun(ids[0]));
      }
      if(frames.lastElementChild){
        frames.lastElementChild.id='few-'+list.children.length;
        tr.setAttribute('aria-describedby',frames.lastElementChild.id);
      }
      tr.title=p.id||p.name;tr.classList.toggle('active',p.status==='active');tr.onclick=e=>{if(!e.target.closest('.linked-run'))policyDetails(p,change,tr.firstElementChild)};
    }
  }else{
    if(!evalData?.models)write('metric','Saved runs only · Not ready requests are excluded from validity.');
    for(const m of evalData?.models??historyModels()){
      const name=node('strong',modelDisplay(m.model));
      name.append(node('span',[friendlyDestination(m.destination),m.source?titleCase(m.source):''].filter(Boolean).join(' · '),'hint'));
      const record=row([name,m.requests,scoreBar(validity(m),m.valid_proposals/Math.max(1,m.eligible_requests??m.requests-(m.readiness_drops||0))),
        m.approved,m.corrected,m.rejected,formatLatency(Number.isFinite(m.median_latency_s)?m.median_latency_s*1000:null),m.readiness_drops]);
      if(m.valid_proposals>0&&m.valid_proposals===m.eligible_requests)record.querySelector('.score-bar').classList.add('perfect');
    }
  }
  show('metric',list.children.length>1);
  if(list.children.length===1){
    const open=node('button','Open History');open.onclick=()=>$('historyOpen').click();
    list.replaceChildren(node('p',policies?
    'No policies evaluated yet. Correct a run, then export and train from History.':'No model evaluations recorded on this robot yet.','eval-empty'),open);
  }
}
$('evalsOpen').onclick=()=>{

  openDialog('evals');renderEvals();loadEvals();
};
$('policiesTab').onclick=()=>{evalTab='policies';renderEvals()};
$('modelsTab').onclick=()=>{evalTab='models';renderEvals()};
$('simSource').onclick=()=>{evalSource='simulated';renderEvals()};
$('physicalSource').onclick=()=>{evalSource='physical';renderEvals()};
$('drawerClose').onclick=$('policyShade').onclick=closePolicy;

if(!refreshing){
  if(query.has('station'))connect().catch(e=>{openDialog('connect');discover();notice(e)});
  else {openDialog('connect');discover()}
  controls();
}
