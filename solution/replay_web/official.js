"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const size = 15000;
  function run({ modules, simulator, runtime }) {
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
        try { worker=new Worker(`./official-worker.js?v=${simulator}${runtime ? "&local" : ""}`); }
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
      const release=await window.flatbreadRelease(branch, true);
      if (!release.modules["flatbread_official.py"]) throw new Error("部署缺少评测模块");
      $("version").textContent=`算法 ${branch} ${release.commit}${release.fallback ? "（本地版本，无法核对最新提交）" : ""} · 模拟器 ${release.simulator}`;
      const rows=await run(release);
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
  $("start").disabled = false;
})();
