/* Genuine Chromium + candidate JS + real Pyodide/Wasm/NumPy. No new packages.
 * Chrome is launched in an isolated network namespace, controlled over private pipes,
 * never via a debugging TCP port or a localhost site. Every HTTP request is either
 * fulfilled from the candidate/verified runtime or explicitly blocked before DNS. */
const fs = require("node:fs"), path = require("node:path"), os = require("node:os");
const {spawn,execFileSync} = require("node:child_process"), {createHash} = require("node:crypto");
const assert = require("node:assert/strict");
const ROOT = "https://susuny001.github.io/Unknown_Project/";
const RT = ["https://fastly.jsdelivr.net/pyodide/v0.27.7/full/","https://cdn.jsdelivr.net/pyodide/v0.27.7/full/"];
const PINS = JSON.parse(fs.readFileSync(path.join(__dirname,"browser_runtime_0277.json"),"utf8"));
const DENY = ["https://outside-allowlist.invalid/dot-ci-deny", RT[0]+"dot-ci-deny.js"];
const digest = d => createHash("sha256").update(d).digest("hex");
const sleep = ms=>new Promise(r=>setTimeout(r,ms));
function rules(sha) {
  assert.match(sha,/^[a-f0-9]{40}$/);
  const allow=new Map([[ROOT,["project","index.html"]]]);
  for(const f of ["index.html","online."+sha+".js","app."+sha+".js","styles."+sha+".css",
      "online-worker."+sha+".js","release."+sha+".json"])
    allow.set(ROOT+f,["project",f]);
  for(const base of RT) for(const f of Object.keys(PINS)) allow.set(base+f,["runtime",f]);
  return allow;
}
function policyTest() {
 const sha="a".repeat(40), a=rules(sha);assert.equal(a.size,19);
 for(const u of [...DENY,RT[0]+"pyodide.js?other","http:"+RT[0].slice(6)+"pyodide.js",
       ROOT+"../other","https://susuny001.github.io/Other/",RT[1]+"numpy.whl"])
   assert(!a.has(u),u);
 assert(a.has(RT[0]+"pyodide.asm.wasm") && a.has(ROOT+"online-worker."+sha+".js"));
 console.log("allowlist rejects wrong host, path, query, protocol and guessed packages");
}
function mime(f) {
 if(f.endsWith(".html"))return "text/html; charset=utf-8";
 if(f.endsWith(".js"))return "text/javascript; charset=utf-8";
 if(f.endsWith(".json"))return "application/json";
 if(f.endsWith(".css"))return "text/css";
 if(f.endsWith(".wasm"))return "application/wasm";
 return "application/octet-stream";
}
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
// /sys/class/net belongs to the inherited sysfs mount. RTNETLINK queries, unlike
// that directory, are answered by the network namespace of this process.
function proveDistinct(parent,child) {
 const ns=id=>{assert.match(id,/^\d+:\d+$/);return id.split(":").map(BigInt);};
 const [outerDev,outerIno]=ns(parent), [innerDev,innerIno]=ns(child);
 assert.equal(innerDev,outerDev,"unexpected nsfs device");
 assert.notEqual(innerIno,outerIno,"Chrome would share the parent network namespace");
}
function proveIsolation(n) {
 proveDistinct(n.parent,n.child);
 assert.equal(n.links.length,1,"new namespace must contain exactly one link");
 const lo=n.links[0];
 assert(lo.ifindex===1 && lo.link_type==="loopback" && lo.flags.includes("LOOPBACK") && !lo.flags.includes("UP"),
   "the sole kernel link must be an inactive loopback");
 assert(n.addresses.length===1 && n.addresses[0].ifindex===lo.ifindex &&
   n.addresses[0].count===0,"a configured address exists");
 for (const route of [...n.ipv4Routes,...n.ipv6Routes])
   assert(["unreachable","prohibit","blackhole"].includes(route.type),"a usable or unknown route exists");
}
function readIsolation() {
 const s=fs.statSync("/proc/self/ns/net",{bigint:true});
 const ip=(...args)=>{const value=JSON.parse(execFileSync("ip",["-j",...args],{encoding:"utf8",timeout:5000}));
   assert(Array.isArray(value),"malformed RTNETLINK response");return value;};
 const parent=process.env.COURSE_PARENT_NETNS,child=String(s.dev)+":"+String(s.ino);
 proveDistinct(parent,child); // Do not collect host interface metadata if isolation failed.
 const routes=family=>ip(family,"route","show","table","all").map(r=>({type:r.type||"unicast"}));
 return {parent,child,links:ip("link","show").map(({ifindex,link_type,flags})=>({ifindex,link_type,flags})),
   addresses:ip("address","show").map(a=>({ifindex:a.ifindex,count:Array.isArray(a.addr_info)?a.addr_info.length:null})),
   ipv4Routes:routes("-4"),ipv6Routes:routes("-6")};
}
function isolationPolicyTest(){
 const good={parent:"4:101",child:"4:102",links:[{ifindex:1,link_type:"loopback",flags:["LOOPBACK"]}],
   addresses:[{ifindex:1,count:0}],ipv4Routes:[],ipv6Routes:[]};
 proveIsolation(good);
 for(const bad of [{parent:undefined},{child:good.parent},{links:[]},{links:[...good.links,{ifindex:2}]},
   {links:[{...good.links[0],flags:["LOOPBACK","UP"]}]},{links:[{...good.links[0],link_type:"ether"}]},
   {addresses:[{ifindex:1,count:1}]},{ipv4Routes:[{dst:"default"}]},
   {ipv6Routes:[{type:"unicast",dev:"lo"}]}]) assert.throws(()=>proveIsolation({...good,...bad}));
 console.log("isolation proof rejects shared namespace, missing/additional links, live addresses and usable routes");
}
// Chrome may expose Fetch on a page but not on its dedicated Worker target.
function mayUsePageGate(type,code,parentArmed) {
 return type==="worker" && code===-32601 && parentArmed===true;
}
function testTargetPolicy() {
 assert(mayUsePageGate("worker",-32601,true));
 for(const row of [["page",-32601,true],["iframe",-32601,true],["shared_worker",-32601,true],
    ["worker",-32601,false],["worker",-32000,true],["worker",undefined,true]])
   assert(!mayUsePageGate(...row));
}
async function verify(sha,site,cache,exe,output){
 const allow=rules(sha), bytes=new Map(), requests=[], ready=new Map(), sessions=new Map(), errors=[];
 const gateSessions=new Set(), targetGates=[], workerFailures=[], workerRequests=new Map();let testPage;
 const evidence={testedSha:sha,seed:71,targetGates,workerFailures,network:"isolated namespace; all browser requests fulfilled locally",requests,errors};
 fs.mkdirSync(output,{recursive:true});
 for(const [url,[type,name]] of allow){
   const data=fs.readFileSync(path.join(type==="project"?site:cache,name));
   if(type==="runtime")assert.equal(digest(data),PINS[name],name);
   bytes.set(url,data);
 }
 // No Chrome launch unless OS-level isolation was set outside this process.
 assert(process.getuid() !== 0,"run Chrome as the unprivileged runner");
 const netns=readIsolation();
 fs.writeFileSync(path.join(output,"netns.json"),JSON.stringify(netns,null,2));
 proveIsolation(netns);evidence.netns=netns;
 console.log("Fresh isolated netns:",netns.parent,"->",netns.child,"(kernel: one down loopback; no configured addresses or usable routes)");
 const profile=fs.mkdtempSync(path.join(os.tmpdir(),"course-chrome-"));
 const download=path.join(profile,"downloads");fs.mkdirSync(download);
 const proc=spawn(exe,["--remote-debugging-pipe","--headless=new","--no-first-run","--no-startup-window",
   "--disable-background-networking","--disable-component-update","--disable-sync","--disable-gpu",
   "--disable-dev-shm-usage","--disable-extensions","--disable-breakpad","--no-sandbox",
   "--host-resolver-rules=MAP * ~NOTFOUND","--user-data-dir="+profile],
   {stdio:["ignore","ignore","ignore","pipe","pipe"]});
 const attached={autoAttach:true,waitForDebuggerOnStart:true,flatten:true};
 let transport, fatal, browserVersion;
 function remember(err){fatal=fatal||err;errors.push(String(err.message||err).slice(0,500));}
 async function handle(m){
   const p=m.params,sid=m.sessionId;
   if(m.method==="Target.attachedToTarget"){
     const child=p.sessionId, type=p.targetInfo.type;sessions.set(child,type);
     if(["page","iframe","worker","shared_worker","service_worker"].includes(type)){
       let mode="direct";
       try {
         await transport.cmd("Fetch.enable",{patterns:[{urlPattern:"http://*/*"},{urlPattern:"https://*/*"}]},child);
         gateSessions.add(child);
       } catch(err) {
         // No carte blanche for a failed gate. Only exact METHOD_NOT_FOUND from
         // the genuine dedicated Worker may use the *already armed* test page.
         const parentArmed=!!testPage && gateSessions.has(testPage) &&
           (!sid || gateSessions.has(sid) || sid===testPage);
         if(!mayUsePageGate(type,err.code,parentArmed))
           throw new Error("target "+type+" Fetch.enable ("+err.code+"): "+err.message);
         if(p.targetInfo.url && p.targetInfo.url!==ROOT+"online-worker."+sha+".js")
           throw new Error("unexpected dedicated Worker: "+p.targetInfo.url);
         mode="parent-page (must prove interception)";
         // Observation only: no request is ever continued onto the real network.
         await transport.cmd("Network.enable",{},child);
       }
       targetGates.push({type,mode,url:p.targetInfo.url});console.log("CDP request gate:",type,mode);
       if(type==="page"||type==="iframe"){
         await transport.cmd("Target.setAutoAttach",attached,child);
         await transport.cmd("Page.enable",{},child);
       }
     }
     if(p.waitingForDebugger)await transport.cmd("Runtime.runIfWaitingForDebugger",{},child);
     ready.set(p.targetInfo.targetId,child);
   }
   if(sessions.get(sid)==="worker" && m.method==="Network.requestWillBeSent"){
     const u=p.request.url;
     if(/^https?:/.test(u)){
       workerRequests.set(sid+":"+p.requestId,u);
       if(!allow.has(u) && !DENY.includes(u))throw new Error("unexpected native worker request: "+u);
     }
   }
   if(sessions.get(sid)==="worker" && m.method==="Network.loadingFailed"){
     const u=workerRequests.get(sid+":"+p.requestId);
     if(u && allow.has(u)){
       workerFailures.push({url:u,reason:p.errorText});
       // An allowed native request that cannot reach the page fixture is a
       // transport failure, not a passed CORS/worker check or a reason to go online.
       if(!requests.some(x=>x.url===u && x.served))
         throw new Error("native worker request not served by fixture: "+u+" ("+p.errorText+")");
     }
   }
   if(m.method==="Fetch.requestPaused"){
     const u=p.request.url, item=allow.get(u), method=p.request.method;
     if(!item || method!=="GET"){
       const expected=DENY.includes(u)||u==="https://susuny001.github.io/favicon.ico";
       requests.push({url:u,method,blocked:true,expected,gate:sessions.get(sid)});
       await transport.cmd("Fetch.failRequest",{requestId:p.requestId,errorReason:"BlockedByClient"},sid);
       if(!expected)throw new Error("unapproved request rejected: "+u);
     }else{
       const [source,name]=item,b=bytes.get(u);
       requests.push({url:u,source,name,session:sessions.get(sid),served:true});
       const headers=[{name:"Content-Type",value:mime(name)},{name:"Cache-Control",value:"no-store"}];
       if(source==="runtime")headers.push({name:"Access-Control-Allow-Origin",value:"*"},
             {name:"Cross-Origin-Resource-Policy",value:"cross-origin"});
       await transport.cmd("Fetch.fulfillRequest",{requestId:p.requestId,responseCode:200,
               responseHeaders:headers,body:b.toString("base64")},sid);
     }
   }
 }
 transport=new Pipe(proc,m=>handle(m).catch(remember));
 async function until(read,why,limit=120000){
   const end=Date.now()+limit;while(Date.now()<end){
     if(fatal)throw fatal;const got=await read();if(got)return got;await sleep(200);}
   throw new Error("timeout: "+why);
 }
 try{
   browserVersion=await transport.cmd("Browser.getVersion");evidence.browser=browserVersion.product;
   await transport.cmd("Browser.setDownloadBehavior",{behavior:"allow",downloadPath:download});
   await transport.cmd("Target.setAutoAttach",attached);
   const {targetId}=await transport.cmd("Target.createTarget",{url:"about:blank"});
   const s=await until(()=>ready.get(targetId),"page target",15000);testPage=s;
   async function evalPage(expression){
     const got=await transport.cmd("Runtime.evaluate",{expression,awaitPromise:true,returnByValue:true,userGesture:true},s);
     if(got.exceptionDetails)throw new Error(got.exceptionDetails.exception?.description||got.exceptionDetails.text);
     return got.result.value;
   }
   await transport.cmd("Page.navigate",{url:ROOT},s);
   await until(()=>evalPage('document.readyState==="complete" && document.querySelector("#build-version")?.hidden===false'),"release label");
   const displayed=await evalPage('document.querySelector("#build-version").textContent');
   const manifest=JSON.parse(bytes.get(ROOT+"release."+sha+".json"));
   assert.equal(manifest.commit,sha);
   assert(displayed.includes(sha.slice(0,8))&&displayed.includes(manifest.targets["3"])&&displayed.includes(manifest.targets["4"]));
   // This live negative test must fail *at* the request gate, not merely as a CORS error.
   // No socket/DNS route exists for the reserved .invalid name or the disallowed CDN path.
   for(const url of DENY){
     const rejected=await evalPage('(async()=>{try{await fetch('+JSON.stringify(url)+',{mode:"no-cors"});return false;}catch{return true;}})()');
     assert(rejected && requests.some(x=>x.url===url && x.blocked), "negative request escaped the gate");
   }
   assert(await evalPage('(()=>{document.querySelector(\'#create-game input[name="question"][value="3"]\').click();'+
     'let x=document.querySelector("#seed");x.value="71";x.dispatchEvent(new Event("input",{bubbles:true}));'+
     'document.querySelector("#new-game").click();return true;})()'));
   await until(()=>evalPage('document.querySelector("#download")?.hidden===false'),"real Q3 replay",300000);
   const detail=await evalPage('document.querySelector("#map-detail").textContent');
   assert(detail.includes(sha.slice(0,8)) && detail.includes(manifest.targets["3"]),"displayed game/release mismatch");
   const name=await evalPage('(()=>{const a=document.querySelector("#download");const n=a.download;'+
     'if (!a.href.startsWith("blob:"+location.origin+"/")) throw Error("not the exported local replay");a.click();return n;})()');
   assert.equal(name,"flatbread-q3-71.json");
   const game=await until(()=>{try{return JSON.parse(fs.readFileSync(path.join(download,name),"utf8"));}catch{return null;}},"downloaded replay",20000);
   assert.equal(game.algorithm_commit,sha);assert.equal(game.algorithm_entrypoint,manifest.targets["3"]);
   assert.equal(game.scenario.question,3);assert.equal(game.scenario.seed,71);
   assert.equal(manifest.targets["3"],"flatbread_q3_missed_contact.solve_course_q3");
   assert.equal(game.result.course_strategy.id,"q3.post-miss-certified-finish.v1");
   assert(game.result.course_strategy.families_compared>0 && game.result.course_strategy.changed_first>0);
   assert(game.result.course_strategy.change_types.includes("splice"));
   assert(game.result.course_strategy.coverage_certificate===true && game.result.course_strategy.count_cap_unruled_out===false);
   assert(game.result.course_strategy.fixed_order_calls>0);
   assert(game.result.complete && game.result.eaten>0 && game.result.eaten===game.result.total);
   const realWorkers=[...sessions].filter(([,kind])=>kind==="worker");
   assert.equal(realWorkers.length,1,"expected one genuine course Worker");
   // Prove the native fetch issued INSIDE the Worker actually hit an armed
   // allowlist gate; an OS no-route error on its own does not satisfy this.
   for (const url of DENY) {
     const prior=requests.length;
     const result=await transport.cmd("Runtime.evaluate",{expression:
       "(async()=>{try{await fetch("+JSON.stringify(url)+",{mode:'no-cors'});return false}catch{return true}})()",
       awaitPromise:true,returnByValue:true},realWorkers[0][0]);
     assert(result.result?.value===true && !result.exceptionDetails &&
       requests.slice(prior).some(x=>x.url===url && x.blocked),"Worker rejection was not observed at an exact allowlist gate");
   }
   evidence.workerGateNegativeProbes=DENY.length;
   for(const f of Object.keys(PINS))assert(requests.some(x=>x.name===f && x.served),"unused required runtime: "+f);
   assert(requests.some(x=>x.name==="online-worker."+sha+".js" && x.served));
   { // Keep the Q3 action certificate separate from the Q4 action audit.
   // The old v7 positive fixture stays in place above. Now exercise a real
   // post-miss Q3 shortcut and verify the underlying actions, not its name.
   assert(await evalPage('(()=>{const x=document.querySelector("#seed");x.value="72";x.dispatchEvent(new Event("input",{bubbles:true}));document.querySelector("#new-game").click();return true;})()'));
   const n72="flatbread-q3-72.json";
   await until(()=>evalPage('(()=>{const a=document.querySelector("#download");return !!a&&!a.hidden&&a.download==="flatbread-q3-72.json";})()'),"actual Q3 post-miss replay",300000);
   assert(await evalPage('(()=>{const a=document.querySelector("#download");if(!a.href.startsWith("blob:"+location.origin+"/"))return false;a.click();return true;})()'));
   const g72=await until(()=>{try{return JSON.parse(fs.readFileSync(path.join(download,n72),"utf8"));}catch{return null;}},"downloaded Q3 post-miss replay",20000);
   assert.equal(g72.algorithm_commit,sha);assert.equal(g72.algorithm_entrypoint,manifest.targets["3"]);
   assert.equal(g72.scenario.question,3);assert.equal(g72.scenario.seed,72);
   assert(g72.result.complete&&g72.result.q3_eligibility.eligible&&g72.result.q3_eligibility.full_field);
   const proof=g72.result.course_strategy,actions=g72.result.actions,near=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1])<1e-5;
   assert.equal(proof.id,"q3.post-miss-certified-finish.v1");
   assert.equal(proof.contradictions,0);assert(proof.certified_shortcuts.length>0);
   for(const c of proof.certified_shortcuts){
     assert(c.actual_identified&&c.miss_count>0);
     const j=actions.findIndex(a=>a.action==="identify"&&a.channel===c.ch&&Array.isArray(a.result)&&near(a.position_m,c.chosen));
     assert(j>0 && actions.slice(0,j).some(a=>a.action==="identify"&&a.channel===c.ch&&a.result===null&&near(a.position_m,c.at)));
     assert(actions.slice(j+1).some(a=>a.action==="eat"&&a.channel===c.ch&&a.result===true&&near(a.position_m,actions[j].result)));
   }
   const bytes72=fs.readFileSync(path.join(download,n72));fs.writeFileSync(path.join(output,"q3-72.json"),bytes72);
   evidence.q3PostMiss={seed:72,entrypoint:g72.algorithm_entrypoint,coverage:g72.result.q3_eligibility,shortcuts:proof.certified_shortcuts.length,clock:g72.result.time_until_strategy_stops_s,replaySha256:digest(bytes72)};
   assert.equal(g72.result.eaten,g72.result.total);
   const detail72=await evalPage('document.querySelector("#map-detail").textContent');
   assert(detail72.includes(sha.slice(0,8)) && detail72.includes(manifest.targets["3"]));
   assert(game.result.q3_eligibility.eligible && game.result.q3_eligibility.full_field);
   console.log("PASS: Q3 general replay and post-miss identify/pickup trace, expected SHA and actual entry");
   }
   // Force a second run through the same real UI, release, storage and Pyodide worker.
   // Wait for the NEW export filename; Q3's previous download can remain visible.
   assert(await evalPage(`(()=>{document.querySelector('#create-game input[name="question"][value="4"]').click();
     const x=document.querySelector("#seed");x.value="64122";x.dispatchEvent(new Event("input",{bubbles:true}));
     document.querySelector("#new-game").click();return true;})()`));
   const q4name="flatbread-q4-64122.json";
   await until(()=>evalPage(`(()=>{const a=document.querySelector("#download");
     return !!a && !a.hidden && a.download==="flatbread-q4-64122.json";})()`),"real Q4 compact itinerary replay",900000);
   const q4detail=await evalPage('document.querySelector("#map-detail").textContent');
   assert(q4detail.includes(sha.slice(0,8)) && q4detail.includes(manifest.targets["4"]));
   assert(await evalPage(`(()=>{const a=document.querySelector("#download");
     if(!a.href.startsWith("blob:"+location.origin+"/"))return false;a.click();return true;})()`));
   const q4=await until(()=>{try{return JSON.parse(fs.readFileSync(path.join(download,q4name),"utf8"));}catch{return null;}},"downloaded Q4 replay",20000);
   const ev4=q4.result.course_strategy;
   assert.equal(manifest.targets["4"],"flatbread_q4_skeleton_tour.solve_course_q4");
   assert.equal(q4.algorithm_entrypoint,manifest.targets["4"]);assert.equal(q4.algorithm_commit,sha);
   assert.equal(q4.scenario.question,4);assert.equal(q4.scenario.seed,64122);
   assert.equal(ev4.id,"q4.compact-whole-board-itinerary.v1");
   assert(ev4.selected_compact && ev4.skeleton_sites===20 && ev4.actual_sweep_count===21);
   assert(ev4.planned_full_tours>1 && ev4.shared_known_reads>0);
   const audit=q4.result.q4_eligibility;
   assert(audit.rule==="q4.directional-clock-field.v1" && audit.eligible && audit.clock_valid &&
          audit.all_collected && audit.full_field && !audit.count_cap_reached && audit.common_full_scan_stations===21);
   const actions=q4.result.actions;
   const eaten=new Set(actions.filter(a=>a.action==="eat" && a.result===true).map(a=>a.channel));
   let covered=null, clock=0;
   for(let ch=1;ch<=20;ch++) if(!eaten.has(ch)){
     const scans=new Set(actions.filter(a=>a.action==="listen" && a.channel===ch && a.result==="absent")
         .map(a=>JSON.stringify(a.position_m)));
     covered=covered===null?scans:new Set([...covered].filter(k=>scans.has(k)));
   }
   for(const a of actions){clock+=a.duration_s;assert(Math.abs(a.elapsed_s-clock)<1e-6);}
   assert.equal(covered?.size,21);
   assert(Math.abs(q4.result.time_until_strategy_stops_s-clock)<1e-6);
   assert(Math.abs(q4.result.seconds_per_flatbread-clock/q4.result.total)<1e-6);
   assert(ev4.coverage_certificate===true && ev4.count_cap_reached===false &&
     ev4.count_cap_unruled_out===false && ev4.eligible_for_course_acceptance===true);
   assert(q4.result.complete && q4.result.eaten===q4.result.total && q4.result.total===15);
   const q4bytes=fs.readFileSync(path.join(download,q4name));fs.writeFileSync(path.join(output,"q4-64122.json"),q4bytes);
   evidence.q4={seed:64122,eligibility:audit,detail:q4detail,entrypoint:q4.algorithm_entrypoint,strategy:ev4,
     eaten:q4.result.eaten,total:q4.result.total,replaySha256:digest(q4bytes)};
   console.log("PASS: genuine Chromium/Wasm/NumPy Q4 compact itinerary; actual full scans="+audit.common_full_scan_stations);
   assert(!fatal);assert(!requests.some(x=>x.blocked && !x.expected));
   const data=fs.readFileSync(path.join(download,name));
   Object.assign(evidence,{result:"pass",displayed,detail,entrypoint:game.algorithm_entrypoint,
     strategy:game.result.course_strategy,eaten:game.result.eaten,total:game.result.total,
     replaySha256:digest(data),releaseSha256:digest(bytes.get(ROOT+"release."+sha+".json")),runtimeSha256:PINS});
   fs.writeFileSync(path.join(output,"q3-71.json"),data);
   console.log("PASS: genuine Chromium/Wasm/NumPy Q3 replay on "+sha+"; real entry "+game.algorithm_entrypoint+
       "; families_compared="+game.result.course_strategy.families_compared+"; changed_first="+game.result.course_strategy.changed_first+". No deployment.");
 }catch(e){evidence.result="fail";errors.push(String(e.message||e));throw e;
 }finally{
   try{await transport.cmd("Browser.close");}catch{}
   proc.kill("SIGKILL");fs.writeFileSync(path.join(output,"evidence.json"),JSON.stringify(evidence,null,2));
 }
}
if(require.main===module){
 policyTest();isolationPolicyTest();testTargetPolicy();
 if(process.argv[2]!=="--self-test")verify(...process.argv.slice(2)).catch(e=>{console.error(e);process.exitCode=1;});
}
