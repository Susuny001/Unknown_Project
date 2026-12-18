"use strict";

// A release is immutable for one replay, ten-game series or full evaluation.
// The Pages build includes a W snapshot, so a failed GitHub request cannot
// turn a W game into a main game or prevent the packaged version from running.
window.flatbreadRelease = (() => {
  const repo = "Susuny001/Unknown_Project";
  const validCommit = value => typeof value === "string" && /^[0-9a-f]{40}$/.test(value);
  const valid = item => validCommit(item?.commit) && typeof item.policy === "string" &&
    item.policy.includes("def solve(");
  const pinned = new Map();

  async function read(url, json, timeout) {
    const control = new AbortController();
    const timer = setTimeout(() => control.abort(), timeout);
    try {
      const response = await fetch(url, { cache: "no-cache", signal: control.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      return await (json ? response.json() : response.text());
    } finally {
      clearTimeout(timer);
    }
  }

  async function policyFor(branch, snapshot, refresh) {
    const saved = valid(snapshot) ? snapshot : null;
    const last = pinned.get(branch);
    if (!refresh && last && Date.now() < last.expires && saved?.commit === last.snapshot) return last;
    const timeout = saved ? 2500 : 12000;
    try {
      const ref = await read(`https://api.github.com/repos/${repo}/git/ref/heads/${branch}`, true, timeout);
      const commit = ref.object?.sha;
      if (!validCommit(commit) || ref.ref !== `refs/heads/${branch}`) throw new Error("分支版本信息无效");
      let item = [saved, last].find(value => value?.commit === commit);
      if (!item) {
        const paths = [`https://raw.githubusercontent.com/${repo}/${commit}`,
                       `https://cdn.jsdelivr.net/gh/${repo}@${commit}`];
        for (const prefix of paths) {
          try {
            const policy = await read(`${prefix}/solution/flatbread_search.py`, false, timeout);
            if (valid({ commit, policy })) {
              item = { commit, policy };
              break;
            }
          } catch { /* Try the other host at the same commit. */ }
        }
      }
      if (!item) throw new Error("无法下载新版本");
      const result = { commit, policy: item.policy, snapshot: saved?.commit, expires: Date.now() + 60000 };
      pinned.set(branch, result);
      return result;
    } catch (error) {
      // Prefer a successfully fetched newer revision until the next deployment.
      const local = last && last.snapshot === saved?.commit ? last : saved;
      if (!local) throw new Error(`无法加载 ${branch} 算法（${error.message}），请重试。`);
      return { ...local, fallback: true };
    }
  }

  return async function load(branch, refresh = false) {
    if (branch !== "main" && branch !== "W") throw new Error("未知算法分支");
    const release = await read("./release.json", true, 20000);
    if (!validCommit(release.commit) || !release.modules?.["flatbread_search.py"]) {
      throw new Error("算法版本信息无效。");
    }
    release.simulator = release.commit;
    if ((release.branch || "main") !== branch) {
      const item = await policyFor(branch, release.policies?.[branch], refresh);
      release.modules["flatbread_search.py"] = item.policy;
      release.commit = item.commit;
      release.fallback = item.fallback;
    }
    release.branch = branch;
    return release;
  };
})();
