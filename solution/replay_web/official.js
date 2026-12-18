"use strict";
(() => {
  const repo = "Susuny001/Unknown_Project", sha = /^[0-9a-f]{40}$/;
  let pinned;
  async function remotePolicy(branch) {
    if (pinned && Date.now() < pinned.expires) return pinned;
    const response = await fetch(`https://api.github.com/repos/${repo}/git/ref/heads/${branch}`, {
      cache: "no-cache", signal: AbortSignal.timeout(12000),
    });
    if (!response.ok) throw new Error(`无法查询 ${branch} 分支（HTTP ${response.status}），请稍后重试。`);
    const ref = await response.json();
    const commit = ref.object?.sha;
    if (!sha.test(commit) || ref.ref !== `refs/heads/${branch}`) throw new Error("分支版本信息无效。");
    if (pinned?.commit === commit) {
      pinned.expires = Date.now() + 60000;
      return pinned;
    }
    for (const prefix of [`https://raw.githubusercontent.com/${repo}/${commit}`,
                          `https://cdn.jsdelivr.net/gh/${repo}@${commit}`]) {
      try {
        const source = await fetch(`${prefix}/solution/flatbread_search.py`, { signal: AbortSignal.timeout(12000) });
        if (!source.ok) continue;
        const policy = await source.text();
        if (!policy.includes("def solve(")) continue;
        pinned = { commit, policy, expires: Date.now() + 60000 };
        return pinned;
      } catch { /* Try the other host with the same commit. */ }
    }
    throw new Error(`无法加载 ${branch} 算法，请重试。`);
  }


  const $ = id => document.getElementById(id);
  const size = 15000;
  async function bundle(branch) {
    pinned = null;
    const response = await fetch("./release.json", {cache:"no-cache", signal:AbortSignal.timeout(12000)});
    if (!response.ok) throw new Error("版本加载失败");
    const release = await response.json();
    if (!sha.test(release.commit) || !release.modules?.["flatbread_official.py"]) throw new Error("部署缺少评测模块");
    const simulator = release.commit;
    if ((release.branch || "main") !== branch) {
      const remote = await remotePolicy(branch);
      release.modules["flatbread_search.py"] = remote.policy;
      release.commit = remote.commit;
    }
    return {...release, simulator};
  }
  function run(modules) {
    const jobs = [];
    for (const q of [3,4]) for (let i=1;i<=size;i+=96) jobs.push([q,i,Math.min(i+96,size+1)]);
    const work = [];
    return new Promise((resolve,reject) => {
      let next=0, completed=0, finished=false;
      const rows=[];
      function finish(error) {
        if (finished) return;
        finished=true;
        for (const worker of work) worker.terminate();
        if (error) reject(error); else resolve(rows);
      }
      const pool = Math.max(1,Math.min(4,(navigator.hardwareConcurrency || 2)-1));
      for (let i=0;i<pool;i++) {
        let worker;
        try { worker=new Worker("./official-worker.js"); }
        catch(e) { finish(e); return; }
        work.push(worker);
        let active;
        worker.onerror = () => finish(new Error("本地工作进程出错"));
        worker.onmessage = ({data}) => {
          if (finished) return;
          if (data.error) { finish(new Error(data.error)); return; }
          if (data.row) {
            const r=data.row;
            if (!active || !Array.isArray(r) || r.length!==6 ||
                r[0]!==active[0] || r[1]!==active[2]-active[1] ||
                !r.slice(2,5).every(v=>Number.isInteger(v) && v>=0 && v<=r[1]) ||
                !Number.isFinite(r[5]) || r[5]<0) {
              finish(new Error("本地工作进程返回无效结果")); return;
            }
            active=undefined;
            rows.push(r);
            completed += data.row[1];
            $("status").textContent = `正在本地评测：${completed} / ${size*2}`;
            if (rows.length === jobs.length) { finish(); return; }
          }
          if (next<jobs.length) { active=jobs[next++]; worker.postMessage({job:active}); }
        };
        worker.postMessage({modules});
      }
    });
  }
  $("start").onclick = async () => {
    $("start").disabled=true;
    $("branch").disabled=true;
    $("result").hidden=true;
    $("version").textContent="";
    $("status").textContent="加载算法与本地运行环境…";
    try {
      const branch=$("branch").value;
      const release=await bundle(branch);
      $("version").textContent=`算法 ${branch} ${release.commit} · 模拟器 ${release.simulator}`;
      const rows=await run(release.modules);
      let valid=true;
      for (const q of [3,4]) {
        const s=[0,0,0,0,0,0];
        for (const r of rows) if (r[0]===q) for(let i=1;i<=5;i++) s[i]+=r[i];
        const ok=s[1]===size && s[3]===0 && s[4]>0 && s[2]+s[4]===size;
        $("q"+q).textContent=ok ? (s[5]/s[4]).toFixed(2)+" 秒/饼" : "验收失败";
        valid &&= ok;
      }
      $("result").hidden=false;
      $("status").textContent=valid ? "评测完成" : "评测未通过";
    } catch(e) {
      $("status").textContent="评测失败："+e.message;
    } finally {
      $("start").disabled=false;
      $("branch").disabled=false;
    }
  };
})();
