"use strict";
// UI-only test. Mock messages are never emitted by the deployed page or stored in real profiles.
// Networking is disabled by the runner; the original URL is fulfilled from its built bytes.
const fs=require("node:fs"), path=require("node:path"), os=require("node:os");
const {spawn}=require("node:child_process"), assert=require("node:assert/strict");
const [site, sha, exe, out] = process.argv.slice(2), root="https://susuny001.github.io/Unknown_Project/";
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
class Pipe {
 constructor(proc,onEvent){
   this.id=0;this.pending=new Map();this.tx=proc.stdio[3];let buffer="";
   proc.stdio[4].setEncoding("utf8");
   proc.stdio[4].on("data",s=>{
     buffer+=s;let at;
     while((at=buffer.indexOf("\0"))>=0){
       const part=buffer.slice(0,at);buffer=buffer.slice(at+1);if(!part)continue;
       const msg=JSON.parse(part), promise=this.pending.get(msg.id);
       if(promise){this.pending.delete(msg.id);clearTimeout(promise.timer);
         if(msg.error)promise.reject(Object.assign(new Error(promise.method+": "+msg.error.message),{code:msg.error.code}));
         else promise.resolve(msg.result||{});
       }else if(msg.method)onEvent(msg);
     }
   });
   const fail=why=>{for(const p of this.pending.values()){clearTimeout(p.timer);p.reject(new Error(why));}this.pending.clear();};
   proc.on("error",e=>fail(e.message));proc.on("exit",(c,s)=>fail("Chromium exited: "+String(c||s)));
   this.tx.on("error",e=>fail("pipe: "+e.message));
 }
 cmd(method,params={},sessionId){
   const id=++this.id;return new Promise((resolve,reject)=>{
     const timer=setTimeout(()=>{this.pending.delete(id);reject(new Error("DevTools timed out: "+method));},45000);
     this.pending.set(id,{resolve,reject,timer,method});
     this.tx.write(JSON.stringify({id,method,params,...(sessionId?{sessionId}:{})})+"\0");
   });
 }
}
function simulator(sha, targets) {
  window.testResponses=[];
  // Pause each response so the running state can be inspected without a time race.
  window.Worker=class {
    postMessage(msg) { window.testResponses.push({reply:this,msg}); }
    terminate(){}
  };
  window.answer=(variant="complete")=>{
    const {reply,msg}=window.testResponses.shift(), q=msg.custom?.question??msg.question, seed=msg.custom?.seed??msg.seed;
    if(variant==="error"){reply.onmessage({data:{id:msg.id,error:"合成测试：模拟中断"}});return;}
    const breads=msg.custom?.flatbreads??[
      {channel:1,position:[500,780],reception_radius:1100,direction_deg:null},
      {channel:2,position:[-920,640],reception_radius:1320,direction_deg:q===4?57:null},
      {channel:3,position:[-450,-820],reception_radius:1150,direction_deg:null},
      {channel:4,position:[900,-450],reception_radius:1400,direction_deg:q===4?306:null}];
    let elapsed=0,pos=[0,0];const actions=[];
    const add=(action,d,xy,extra)=>{elapsed+=d;actions.push({action,elapsed_s:elapsed,duration_s:d,position_m:xy,...extra});};
    for(const b of breads){const dist=Math.hypot(b.position[0]-pos[0],b.position[1]-pos[1]);const step=b.position;add("move",dist/2,step,{distance_m:dist});pos=step;add("listen",1,step,{channel:b.channel,result:"bearing",bearing_deg:45});add("identify",4,step,{channel:b.channel,result:step});add("eat",2,step,{channel:b.channel,result:true});}
    const n=breads.length,result={question:q,seed,eaten:n,total:n,complete:true,time_until_strategy_stops_s:elapsed,actions,
      threshold_seconds:150,passes:true,threshold_inclusive:false,seconds_per_flatbread:elapsed/n};
    if(variant!=="legacy"){result.course_strategy={coverage_certificate:true,count_cap_unruled_out:false,eligible_for_course_acceptance:variant!=="ineligible"};
      if(q===3)result.q3_eligibility={rule:"q3.full-field.v1",eligible:true,full_field:true};}
    if(variant==="missing"){delete result.time_until_strategy_stops_s;result.total=0;result.eaten=0;result.complete=false;}
    reply.onmessage({data:{id:msg.id,game:{id:(++window.fixtureId).toString(16).padStart(32,"0"),created_at:new Date().toISOString(),algorithm_commit:sha,algorithm_entrypoint:targets[String(q)],custom:!!msg.custom,scenario:{question:q,seed,flatbreads:breads},result}}});
  };
  window.fixtureId=0;
}
async function main(){
 assert.match(sha,/^[0-9a-f]{40}$/);fs.mkdirSync(out,{recursive:true});
 const release=JSON.parse(fs.readFileSync(path.join(site,"release.json")));
 const assets=new Map(fs.readdirSync(site).filter(x=>!x.startsWith(".")).map(n=>[root+n,n]));assets.set(root,"index.html");
 const profile=fs.mkdtempSync(path.join(os.tmpdir(),"field-lab-ui-"));
 const proc=spawn(exe,["--headless","--no-sandbox","--disable-dev-shm-usage","--disable-background-networking","--no-first-run","--disable-sync","--disable-gpu","--remote-debugging-pipe","--user-data-dir="+profile,"about:blank"],{stdio:["ignore","ignore","ignore","pipe","pipe"]});
 let sid, consoleErrors=[],extra=[], fatal;const transport=new Pipe(proc,msg=>{
  const p=msg.params;let task;
  if(msg.method==="Fetch.requestPaused"){
   const name=assets.get(p.request.url);
   if(name&&p.request.method==="GET"){const ext=path.extname(name);const mime={".js":"application/javascript",".json":"application/json",".html":"text/html; charset=UTF-8",".css":"text/css"}[ext];
    task=transport.cmd("Fetch.fulfillRequest",{requestId:p.requestId,responseCode:200,responseHeaders:[{name:"Content-Type",value:mime}],body:fs.readFileSync(path.join(site,name)).toString("base64")},msg.sessionId);
   }else{if(p.request.url!=="https://susuny001.github.io/favicon.ico")extra.push(p.request.url);task=transport.cmd("Fetch.failRequest",{requestId:p.requestId,errorReason:"BlockedByClient"},msg.sessionId);}
  }if(msg.method==="Runtime.exceptionThrown")consoleErrors.push(p.exceptionDetails.exception?.description||p.exceptionDetails.text);
  task?.catch(e=>{fatal=e;});
 });
 const c=(m,p={})=>transport.cmd(m,p,sid);
 async function js(expression){const r=await c("Runtime.evaluate",{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);return r.result.value;}
 async function wait(expr){for(let n=0;n<160;n++){if(fatal)throw fatal;if(await js(expr))return;await sleep(35);}throw Error("UI state timeout: "+expr);}
 const click=id=>js("document.getElementById("+JSON.stringify(id)+").click()");
 const txt=id=>js("document.getElementById("+JSON.stringify(id)+").textContent");
 const shot=async name=>{await js(`if(!document.getElementById("fixture-stamp")){const e=document.createElement("small");e.id="fixture-stamp";e.textContent="UI TEST • 合成回放，不是算法跑分";e.style.cssText="position:fixed;bottom:2px;right:3px;z-index:5;background:#fff;color:#465d56;padding:2px 6px;font:10px sans-serif;pointer-events:none";document.body.append(e)}`);const p=await c("Page.captureScreenshot",{format:"png",captureBeyondViewport:false});fs.writeFileSync(path.join(out,name+".png"),Buffer.from(p.data,"base64"));};
 const checks=[];const good=s=>{console.log("PASS",s);checks.push(s);};
 const submit=async(q,seed,button)=>{await js("document.querySelector('input[name=question][value=\\\""+q+"\\\"]').checked=true;document.getElementById('seed').value="+JSON.stringify(String(seed))+";document.getElementById("+JSON.stringify(button)+").click()");};
 const ans=async v=>{await wait("window.testResponses.length===1");await js("window.answer("+JSON.stringify(v)+")");};
 const idle=()=>wait("!document.getElementById('new-game').disabled");
 const viewport=(width,height)=>c("Emulation.setDeviceMetricsOverride",{width,height,deviceScaleFactor:1,mobile:false});
 try{
  const {targetId}=await c("Target.createTarget",{url:"about:blank"});sid=(await c("Target.attachToTarget",{targetId,flatten:true})).sessionId;
  await c("Page.enable");await c("Runtime.enable");await c("Fetch.enable",{patterns:[{urlPattern:"*"}]});
  await c("Page.addScriptToEvaluateOnNewDocument",{source:"("+simulator.toString()+")("+JSON.stringify(sha)+","+JSON.stringify(release.targets)+")"});
  await viewport(1440,900);await c("Page.navigate",{url:root});
  await wait("document.getElementById('release-short')?.textContent==="+JSON.stringify(sha.slice(0,8)));

  await js("document.documentElement.style.fontFamily="+JSON.stringify('"Microsoft YaHei","PingFang SC","Noto Sans CJK SC","Field Lab Proof Han",system-ui,sans-serif')+";document.fonts.ready.then(()=>true)");
  await c("DOM.enable");await c("CSS.enable");const doc=await c("DOM.getDocument");
  const h1=await c("DOM.querySelector",{nodeId:doc.root.nodeId,selector:"h1"});const used=await c("CSS.getPlatformFontsForNode",{nodeId:h1.nodeId});
  assert.ok(used.fonts.some(f=>/Field Lab Proof Han|Noto Sans CJK|Source Han Sans/.test(f.familyName)&&f.glyphCount>=5),JSON.stringify(used));
  good("actual CJK glyphs verified by Chromium font usage");
  const playerBottom=await js("document.querySelector('.player').getBoundingClientRect().bottom");assert.ok(playerBottom<=900,"desktop controls below fold: "+playerBottom);good("desktop player visible at 1440x900");
  assert.equal(await txt("coverage"),"未验证");await shot("desktop-ready");good("initial verified version and no fabricated score");
  await submit(3,"invalid","new-game");assert.equal(await txt("run-state"),"种子无效");assert.equal(await js("window.testResponses.length"),0);good("invalid seed rejected before dispatch");
  await submit(3,71,"new-game");await wait("window.testResponses.length===1");assert.equal(await txt("run-state"),"运行中");await shot("desktop-running");await ans("complete");await idle();
  assert.equal(await txt("coverage"),"已确认");assert.equal(await txt("eligibility"),"可计时");assert.match(await txt("map-detail"),/Q3|第 3 问/);assert.match(await txt("map-detail"),/flatbread_q3_native_splice/);
  assert.equal(await txt("verdict"),"已收齐");await click("finish");await js("document.querySelector(\"#action-log summary\").click()");assert.equal(await js("document.getElementById(\"action-log\").open"),true);await shot("desktop-replay-fixture");good("single Q3 selection, timestamps, actual-source details, certificate and replay controls");
  await submit(4,41,"new-game");await ans("legacy");await idle();assert.equal(await txt("coverage"),"未验证");assert.equal(await txt("eligibility"),"未验证");good("legacy Q4 replay without evidence stays unknown");
  await submit(4,42,"new-game");await ans("ineligible");await idle();assert.equal(await txt("coverage"),"已确认");assert.equal(await txt("eligibility"),"不计时");good("Q4 certificate is not timing eligibility");
  await submit(4,43,"new-game");await ans("missing");await idle();assert.equal(await txt("stop-mean"),"—");assert.equal(await txt("stop-duration"),"—");good("zero total and missing stop time are not fabricated");
  await submit(4,80,"new-series");await ans("complete");await ans("legacy");await wait("window.testResponses.length===1");await shot("desktop-batch-running");await ans("error");await idle();
  assert.equal(await js("document.querySelectorAll('.batch-step[data-state=done]').length"),2);assert.equal(await js("document.querySelectorAll('.batch-step[data-state=skipped]').length"),7);
  assert.equal(await txt("series-result"),"已中断");await js("document.querySelector('.batch-step[data-state=done]').click()");assert.match(await txt("readout-source"),/种子 80/);good("two completed rows survive third-round failure, seven not run and no replacements");
  await viewport(390,844);await js("window.scrollTo(0,0)");await shot("mobile-batch-interrupted");assert.equal(await js("document.documentElement.scrollWidth<=innerWidth"),true);
  await submit(4,90,"new-series");for(let i=0;i<10;i++){await wait("window.testResponses.length===1");assert.equal(await js("window.testResponses[0].msg.seed"),90+i);await ans("complete");}
  await idle();assert.equal(await txt("series-result"),"运行完成");assert.equal(await js("document.querySelectorAll('.batch-step[data-state=done]:not(:disabled)').length"),10);
  await js("document.querySelector('.batch-step[data-state=done]').click();document.getElementById('readout').scrollIntoView()");await shot("mobile-readout-fixture");good("fixed-order ten UI rows and narrow-screen readout");
  await viewport(320,740);assert.equal(await js("document.documentElement.scrollWidth<=innerWidth"),true);good("320px and 390px have no horizontal overflow");
  await js("document.getElementById('editor').open=true;document.getElementById('editor-toggle').click()");assert.equal(await js("document.getElementById('edit-badge').hidden"),false);await click("editor-toggle");
  assert.ok(await js("document.querySelectorAll('#history .history-item').length")>=10);good("editor and local history retained");
  assert.deepEqual(extra,[]);assert.deepEqual(consoleErrors,[]);good("no unexpected requests or browser exceptions");
  fs.writeFileSync(path.join(out,"receipt.json"),JSON.stringify({sha,fixture:"synthetic UI states only; not numerical acceptance",checks},null,2));
 }finally{proc.kill();setTimeout(()=>{try{fs.rmSync(profile,{force:true,recursive:true});}catch{}},150);}
}
main().catch(e=>{console.error(e);process.exitCode=1;});
