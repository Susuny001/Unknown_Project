"""Promote only byte-verified artifacts of this repo's current passing candidate run.
Install from a trusted default branch; never import or execute candidate files."""
import argparse, hashlib, http.client, io, json, os, re, shutil, stat, subprocess, sys, tarfile, time, zipfile
from pathlib import Path, PurePosixPath

REPO = "Susuny001/Unknown_Project"
BRANCH = "dot/pages-q3-q4-candidate"
CI = "candidate-pages.yml"
LEGACY = "deploy-flatbread-web.yml"
OWNER = {".nojekyll", "index.html", "release.json"}
LEGACY_SHA="4b8618af670372a002adc5697896ee240aa06642"
LEGACY_ID=16506452832
LEGACY_DIGEST="5cb0cf1abea5bfaf316221dca2dce436b67705e87bc19457d973736d6ebd3865"
MARKER="flatbread-pages-sync.json"
PUBLISHER=LEGACY
PRODUCTION="codex/bearing-geometry"
BUILDER_BLOB="e594acc4d847255fec59a638889442428eb5c732"
MAXFILE=64*1024*1024
def need(ok, why):
    if not ok: raise ValueError(why)
def digest(b): return hashlib.sha256(b).hexdigest()
def sha_ok(s): return isinstance(s,str) and re.fullmatch("[a-f0-9]{40}",s)
def git_ref_sha(api):
    return api("git/ref/heads/"+BRANCH)["object"]["sha"]
def gh(endpoint, raw=False):
    cmd=["gh","api","repos/"+REPO+"/"+endpoint]
    p=subprocess.run(cmd,check=True,stdout=subprocess.PIPE)
    return p.stdout if raw else json.loads(p.stdout)
def trusted_run(run_id,api=gh):
    need(str(run_id).isdecimal(),"invalid Actions run ID")
    run=api("actions/runs/"+str(run_id));wf=api("actions/workflows/"+CI)
    need(run["id"]==int(run_id) and run["workflow_id"]==wf["id"] and
         run["repository"]["full_name"]==REPO and run["head_repository"]["full_name"]==REPO and
         run["head_branch"]==BRANCH and run["event"]=="push" and run["conclusion"]=="success" and
         run["status"]=="completed","not a completed trusted candidate push")
    sha=run["head_sha"];need(sha_ok(sha) and sha==git_ref_sha(api),"superseded candidate")
    return sha
def ready_to_deploy(run_id,sha,api=gh):
    need(sha_ok(sha) and trusted_run(run_id,api)==sha,"superseded candidate at publish gate")
    release_writer_identity(api)
def release_writer_identity(api=gh):
    ref="refs/heads/"+PRODUCTION; own=os.environ.get("GITHUB_SHA")
    need(os.environ.get("GITHUB_REPOSITORY")==REPO and os.environ.get("GITHUB_REF")==ref and
         os.environ.get("GITHUB_EVENT_NAME")=="workflow_dispatch" and
         os.environ.get("GITHUB_WORKFLOW_REF")==REPO+"/.github/workflows/"+LEGACY+"@"+ref and sha_ok(own),
         "not the protected publisher ref and workflow")
    need(api("git/ref/heads/"+PRODUCTION)["object"]["sha"]==own,"publishing branch changed")
    need(api("contents/solution/build_flatbread_web.py?ref="+own)["sha"]==BUILDER_BLOB,
         "legacy rebuild guard missing or changed")
def resolve_candidate(api=gh,retries=24,sleep=time.sleep):
    # Only this exact candidate SHA; do not list past candidate commits.
    sha=git_ref_sha(api);need(sha_ok(sha),"invalid candidate head")
    wid=api("actions/workflows/"+CI)["id"]
    for i in range(retries):
        need(git_ref_sha(api)==sha,"candidate moved during promotion request")
        page=api("actions/workflows/"+CI+"/runs?event=push&branch=dot%2Fpages-q3-q4-candidate&head_sha="+sha+"&per_page=100")
        need(page["total_count"]<=100,"ambiguous matching runs")
        runs=[r for r in page["workflow_runs"] if r["workflow_id"]==wid and r["head_sha"]==sha and r["event"]=="push" and r["head_branch"]==BRANCH]
        need(len(runs)<=1,"more than one exact matching push run; manual review required")
        if runs and runs[0]["status"]=="completed":
            rid=runs[0]["id"];need(trusted_run(rid,api)==sha,"wrong candidate identity");return rid
        if i+1<retries:sleep(5)
    raise ValueError("current candidate CI did not finish successfully before timeout")
def safe_zipped(data,allowed):
    result={}
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        need(len(z.infolist())==len(allowed),"artifact file count mismatch")
        for x in z.infolist():
            n=x.filename
            need(n in allowed and n not in result and not x.is_dir() and not x.flag_bits&1 and
                 not stat.S_ISLNK(x.external_attr>>16) and x.file_size<=MAXFILE,"unsafe or unexpected artifact entry")
            result[n]=z.read(x)
    need(set(result)==set(allowed),"missing artifact file")
    return result
def artifact_bytes(run_id,name,api=gh,raw=None):
    raw=raw or (lambda e: gh(e,raw=True))
    xs=api("actions/runs/"+str(run_id)+"/artifacts?per_page=100")
    need(xs["total_count"]<=100,"ambiguous artifact list")
    [a]=[v for v in xs["artifacts"] if v["name"]==name and not v["expired"]]
    need(a["size_in_bytes"]<=MAXFILE and re.fullmatch(r"sha256:[a-f0-9]{64}",a.get("digest") or ""),
         "artifact missing trusted archive digest or too large")
    data=raw("actions/artifacts/"+str(int(a["id"]))+"/zip")
    need(len(data)==a["size_in_bytes"] and "sha256:"+digest(data)==a["digest"],"downloaded archive differs")
    return data
def release_names(sha):
    return OWNER|{f"app.{sha}.js", f"styles.{sha}.css", f"online.{sha}.js",
                  f"online-worker.{sha}.js", f"release.{sha}.json"}
def verified_site(sha,site_zip,evidence_zip):
    need(sha_ok(sha),"invalid release SHA")
    files=safe_zipped(site_zip,release_names(sha))
    efiles=safe_zipped(evidence_zip,{"q3-71.json","q4-64122.json","netns.json","evidence.json"})
    e=json.loads(efiles["evidence.json"]);release=files[f"release.{sha}.json"];manifest=json.loads(release)
    need(e["testedSha"]==sha and e["result"]=="pass" and e["releaseSha256"]==digest(release) and
         manifest["commit"]==sha and files["release.json"]==release,"release and browser proof disagree")
    targets=manifest["targets"];need(set(targets)=={"3","4"},"expected Q3 and Q4")
    need(sha[:8] in e["displayed"] and all(t in e["displayed"] for t in targets.values()),"incorrect displayed version")
    for q,seed,ev in [(3,71,e),(4,64122,e["q4"])]:
        rec=efiles[f"q{q}-{seed}.json"]; game=json.loads(rec);res=game["result"];proof=res["course_strategy"]
        need(digest(rec)==ev["replaySha256"] and ev["entrypoint"]==game["algorithm_entrypoint"]==targets[str(q)] and
             game["algorithm_commit"]==sha and game["scenario"]["question"]==q and game["scenario"]["seed"]==seed and
             ev["strategy"]==proof and res["eaten"]==ev["eaten"]==res["total"]==ev["total"] and
             0<res["total"]<16 and res["complete"] is True and proof["coverage_certificate"] is True and
             proof["count_cap_unruled_out"] is False and sha[:8] in ev["detail"] and targets[str(q)] in ev["detail"],
             f"Q{q} replay, UI, coverage or dispatch mismatch")
        if q==3:
            need(proof["families_compared"]>0 and proof["changed_first"]>0 and "splice" in proof["change_types"],"Q3 strategy not exercised")
        else:
            pairs=proof["accepted_routes"]
            need(proof["eligible_for_course_acceptance"] is True and pairs and
                 all(isinstance(p,list) and len(p)==2 and p[0]>p[1]>0 for p in pairs),"Q4 strategy not exercised")
    return files
def inventory(base):
    out={};need(base.is_dir() and not base.is_symlink(),"missing trusted full-site baseline")
    for p in sorted(base.rglob("*")):
        need(not p.is_symlink(),"symlink in site baseline")
        if p.is_dir():continue
        need(p.is_file(),"unsupported baseline entry")
        n=p.relative_to(base).as_posix()
        need(not any(s in (".git",".github","..") for s in PurePosixPath(n).parts),"not a static site export")
        out[n]=digest(p.read_bytes())
    need("index.html" in out and "release.json" in out,"baseline must be a full existing replay site export")
    return out
def overlay(base,manifest_path,files,dest):
    need(not dest.exists(),"never overlay a stale output directory")
    approved=json.loads(manifest_path.read_text(encoding="utf8"));actual=inventory(base)
    need(approved==actual,"baseline incomplete or altered")
    # Refuse immutable release collisions; all unrelated files incl. CNAME stay byte-identical.
    for n,b in files.items():
        if n not in OWNER|{MARKER} and n in actual: need(actual[n]==digest(b),"immutable filename collision: "+n)
    shutil.copytree(base,dest)
    for n,b in files.items():
        p=dest/n;need(not p.is_dir(),"directory collision");p.write_bytes(b)
    for n,h in actual.items():
        if n not in files:need(digest((dest/n).read_bytes())==h,"unrelated baseline file changed")
def unpack_site(data,base,expected,legacy_sha=None):
    need(digest(data)==expected,"not the exact approved currently deployed Pages artifact")
    need(not base.exists(),"baseline directory already exists")
    packed=safe_zipped(data,{"artifact.tar"})["artifact.tar"]
    base.mkdir()
    seen=set();total=0
    with tarfile.open(fileobj=io.BytesIO(packed),mode="r:") as tar:
        for m in tar:
            n=m.name[2:] if m.name.startswith("./") else m.name
            if n in (".",""):need(m.isdir(),"invalid root");continue
            parts=PurePosixPath(n).parts
            need(parts and not n.startswith("/") and not set(parts)&{"..",".git",".github"} and
                 chr(92) not in n and n not in seen and (m.isdir() or m.isreg()) and len(seen)<10000,
                 "unsafe baseline tar entry")
            seen.add(n);target=base.joinpath(*parts)
            if m.isdir():target.mkdir(parents=True,exist_ok=True);continue
            total+=m.size;need(total<=MAXFILE and m.size>=0,"oversized baseline")
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open("xb") as f:f.write(tar.extractfile(m).read())
    if legacy_sha is not None:need(json.loads((base/"release.json").read_bytes())["commit"]==legacy_sha,"incorrect baseline version")
    for name in ("index.html","app.js","styles.css","online.js","online-worker.js"):
        need((base/name).is_file(),"missing legacy compatibility asset: "+name)
def unpack_initial(data,base,expected=LEGACY_DIGEST,legacy_sha=LEGACY_SHA):
    return unpack_site(data,base,expected,legacy_sha)
def restored_base(base,legacy_zip,fetch,api=gh,artifact=None):
    # Exactly the deployed SHA; never traverse commit or deployment history.
    rel=fetch("release.json");html=fetch("index.html");cur=json.loads(rel)["commit"]
    need(sha_ok(cur),"live pointer has no full commit")
    if cur==LEGACY_SHA:
        unpack_initial(legacy_zip.read_bytes(),base)
        need(not (base/MARKER).exists(),"reserved marker collides with legacy site")
    else:
        mbytes=fetch(MARKER);marker=json.loads(mbytes)
        need(marker["schema"]==1 and marker["repository"]==REPO and marker["candidate"]==cur and
             marker["release"]==digest(rel) and marker["index"]==digest(html),"unrecognized production contents; no overwrite")
        rid=marker["publisher_run_id"];need(type(rid) is int and rid>0,"invalid production run ID")
        run=api("actions/runs/"+str(rid));wf=api("actions/workflows/"+PUBLISHER)
        # A deploy may have succeeded and the subsequent live check failed. Only a completed,
        # successful publisher auto-promotes from that state; otherwise an operator must reconcile.
        need(run["id"]==rid and run["workflow_id"]==wf["id"] and run["repository"]["full_name"]==REPO
             and run["head_repository"]["full_name"]==REPO and run["head_branch"]==PRODUCTION
             and run["event"]=="workflow_dispatch" and run["status"]=="completed"
             and run["conclusion"]=="success","previous live site is not from the reviewed publisher")
        blob=(artifact or artifact_bytes)(rid,"github-pages")
        unpack_site(blob,base,digest(blob))
        need((base/MARKER).read_bytes()==mbytes,"live marker differs from prior deployment archive")
    need((base/"release.json").read_bytes()==rel and (base/"index.html").read_bytes()==html,
         "live site differs from trusted base; no overwrite")
    return digest(rel),digest(html)
def live(name,nonce):
    # One exact project origin, no redirects, no credentials, no alternative hosts.
    need(re.fullmatch(r"(?:flatbread-pages-sync\.json|index\.html|release\.json|online-worker\.[0-9a-f]{40}\.js|release\.[0-9a-f]{40}\.json)",name),"unexpected probe")
    c=http.client.HTTPSConnection("susuny001.github.io",timeout=15)
    try:
        c.request("GET","/Unknown_Project/"+name+"?candidate-sync="+nonce,headers={"Cache-Control":"no-cache, no-store","Pragma":"no-cache"})
        r=c.getresponse();need(r.status==200,"live page HTTP "+str(r.status))
        b=r.read(MAXFILE+1);need(len(b)<=MAXFILE,"oversized live response");return b
    finally:c.close()
def check_live(sha,index,release,worker):
    need(sha_ok(sha) and all(re.fullmatch("[a-f0-9]{64}",v) for v in (index,release,worker)),"invalid expected hashes")
    for attempt in range(9):
        try:
            nonce=str(time.time_ns())
            for name,h in (("index.html",index),("release.json",release),(f"release.{sha}.json",release),(f"online-worker.{sha}.js",worker)):
                need(digest(live(name,nonce))==h,"live version mismatch: "+name)
            print("Confirmed production HTML, release pointer, immutable package and Worker at",sha);return
        except (ValueError,OSError,http.client.HTTPException) as e:
            if attempt==8:raise
            print("Awaiting Pages cache propagation:",str(e));time.sleep(10)
def main():
    p=argparse.ArgumentParser();sub=p.add_subparsers(dest="cmd",required=True)
    s=sub.add_parser("save-baseline");s.add_argument("zip",type=Path)
    sub.add_parser("resolve-current");
    s=sub.add_parser("prepare");s.add_argument("run_id");s.add_argument("zip",type=Path);s.add_argument("output",type=Path)
    s=sub.add_parser("last-check");s.add_argument("run_id");s.add_argument("sha");s.add_argument("old_release");s.add_argument("old_index")
    s=sub.add_parser("check-live");s.add_argument("sha");s.add_argument("index");s.add_argument("release");s.add_argument("worker")
    a=p.parse_args()
    if a.cmd=="save-baseline":
        b=gh("actions/artifacts/"+str(LEGACY_ID)+"/zip",raw=True)
        need(digest(b)==LEGACY_DIGEST,"incorrect legacy zip; do not preserve a guessed file set")
        with a.zip.open("xb") as f:f.write(b)
        return
    if a.cmd=="check-live":check_live(a.sha,a.index,a.release,a.worker);return
    release_writer_identity()
    if a.cmd=="resolve-current":print(resolve_candidate());return
    if a.cmd=="last-check":
        ready_to_deploy(a.run_id,a.sha)
        need(digest(live("release.json",str(time.time_ns())))==a.old_release and
             digest(live("index.html",str(time.time_ns())))==a.old_index,
             "production changed between preparation and publish; retry with a fresh base")
        return
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        t=Path(td);base=t/"baseline";manifest=t/"inventory.json"
        # The maintainer preserves these original private-to-GitHub archive bytes ONCE.
        # Never guess the files at the live URL or list them via external web sites.
        prior_rel,prior_html=restored_base(base,a.zip,lambda name:live(name,str(time.time_ns())))
        manifest.write_text(json.dumps(inventory(base)),encoding="utf8")
        sha=trusted_run(a.run_id)
        files=verified_site(sha,artifact_bytes(a.run_id,f"candidate-pages-{sha}"),artifact_bytes(a.run_id,f"candidate-browser-evidence-{sha}"))
        rid=os.environ["GITHUB_RUN_ID"];need(rid.isdecimal(),"no publisher run ID")
        files[MARKER]=(json.dumps({"schema":1,"repository":REPO,"candidate":sha,"publisher_run_id":int(rid),
                                 "release":digest(files["release.json"]),"index":digest(files["index.html"])},sort_keys=True)+"\n").encode()
        overlay(base,manifest,files,a.output)
        with open(os.environ["GITHUB_OUTPUT"],"a",encoding="utf8") as f:
            for k,v in {"sha":sha,"prior_release":prior_rel,"prior_index":prior_html,"index":digest(files["index.html"]),"release":digest(files["release.json"]),"worker":digest(files[f"online-worker.{sha}.js"])}.items():print(k+"="+v,file=f)
if __name__=="__main__": main()
