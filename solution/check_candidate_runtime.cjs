/* Offline contract: real built UI and Worker JS, real embedded Python bootstrap.
 * Replace browser storage + Wasm host with small adapters, not the release/dispatch logic.
 * Pass --real to execute the numerical strategies unchanged with an offline NumPy install. */
const {readFileSync} = require("node:fs");
const {join} = require("node:path");
const {spawnSync} = require("node:child_process");
const {webcrypto} = require("node:crypto");
const vm = require("node:vm");
const assert = require("node:assert/strict");
const [site, sha, mode] = process.argv.slice(2);
const real = mode === "--real";
const file = name => readFileSync(join(site, name.replace(/^\.\//, "")));
const releaseName = `release.${sha}.json`;
const expected = JSON.parse(file(releaseName));
const label = {hidden:true};
const stored = new Map(), workers = [];
let fetchCount = 0, corrupt = false, spoof = false;
const idb = {open(){
  const open={result:{transaction(){
    const tx={objectStore(){return {put(value){stored.set(value.id,value);return {result:value.id};}}}};
    setImmediate(()=>tx.oncomplete());
    return tx;
  }}};
  setImmediate(()=>open.onsuccess());
  return open;
}};
class Worker {
  constructor(url) {
    assert.equal(url, `./online-worker.${sha}.js`);
    workers.push(this);
    const modules={}; let bootstrap;
    const self = {postMessage:data=>{
      if (spoof && data.game) data.game.algorithm_entrypoint = "old.solve";
      this.onmessage({data});
    }};
    const fakePython = {

      FS:{writeFile(name, text){modules[name.replace(/^\/home\/pyodide\//,"")]=text;}},
      runPython(code){bootstrap=code;},
      globals:{get(name){return (...args)=>{
        const result=spawnSync(process.env.PYTHON || "python3",
          ["-I","-B",join(__dirname,"probe_candidate_worker.py"),...(real?["--real"]:[])],
          {encoding:"utf8", timeout:180000, maxBuffer:24*1024*1024,
           input:JSON.stringify({modules,bootstrap,name,args})});
        if(result.status!==0) throw new Error(result.stderr || String(result.error));
        return result.stdout;
      };}}
    };
    self.openBundledPython = async()=>fakePython;
    vm.runInNewContext(file(url).toString(), {self}, {filename:url});
    this.send = message=>self.onmessage({data:message});
  }
  postMessage(message){this.send(message).catch(error=>this.onerror(error));}
  terminate(){}
}
const window={};
const context={window,Worker,crypto:webcrypto,TextDecoder,Uint8Array,Uint32Array,
  document:{getElementById(id){assert.equal(id,"build-version");return label;}},
  indexedDB:idb, fetch: async (name)=>{
    assert.equal(name,`./${releaseName}`); fetchCount++;
    const src = file(name);
    const bytes = corrupt?Buffer.concat([src,Buffer.from(" ")]):src;
    return {ok:true,async arrayBuffer(){return Uint8Array.from(bytes).buffer;}};
  }};
vm.runInNewContext(file(`online.${sha}.js`).toString(),context);
const api=window.replayOnline;
async function verify() {
  // In the actual published candidate no host factory is present. Fail locally, without I/O.
  let stopped;
  const offline = {postMessage:data=>{stopped=data;}};
  vm.runInNewContext(file(`online-worker.${sha}.js`).toString(),{self:offline});
  await offline.onmessage({data:{id:0,question:3,seed:71,modules:{}}});
  assert.equal(stopped.id,0);assert.match(stopped.error,/未随附离线/);
  const rel=await api.loadRelease();
  assert.equal(label.hidden,false);
  assert.equal(label.textContent,`算法 ${sha.slice(0,8)} · Q3 ${expected.targets["3"]} · Q4 ${expected.targets["4"]}`);
  assert.equal(rel.commit,sha);
  async function game(body) {
    const data=await api.request("/api/games",body);
    const target=expected.targets[data.scenario.question];
    assert.equal(data.algorithm_commit,sha);assert.equal(data.algorithm_entrypoint,target);
    if(!real)assert.equal(data.result.course_strategy.probe,target);
    assert.equal(stored.get(data.id),data);
    return data;
  }
  await game({question:3,seed:71});
  await game({custom:{question:4,seed:72,flatbreads:[
    {channel:1,position:[100,0],reception_radius:1250,direction_deg:null}
  ]}});
  if(!real){
    const prior=fetchCount;
    const series=await api.runSeries(4,90,()=>{});
    assert.equal(series.length,10);assert.equal(fetchCount,prior+1);
    assert(series.every(g=>g.algorithm_commit===sha && g.algorithm_entrypoint===expected.targets["4"]));
    assert.equal(workers.length,1);
    corrupt=true;
    await assert.rejects(()=>api.loadRelease(),/校验失败/);
    corrupt=false;spoof=true;const n=stored.size;
    await assert.rejects(()=>api.request("/api/games",{question:3,seed:71}),/不符/);
    assert.equal(stored.size,n);
  }
  console.log(real?"OK: actual packaged Q3(seed 71) and Q4(custom) numerical paths":
    "OK: visible label, actual JS/worker/Python dispatch, pinned ten-game series; tampered bundle + wrong runtime both rejected");
}
verify().catch(e=>{console.error(e);process.exitCode=1;});
