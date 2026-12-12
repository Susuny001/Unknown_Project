"""Public synthetic fixtures only. This checks protocol parity, not OS sandbox guarantees."""
import hashlib
import json
import os
import pathlib
import subprocess
import sys

from flatbread_q3_candidate import solve_course_q3
from flatbread_simulator import Simulator, Scenario, Flatbread, Reading, Robot

HELLO=["hello","flatbread-course",1,3]
READY=["ready","flatbread-course",1,3]

def wire(x):
    if isinstance(x,Reading): return [x.kind,x.bearing_deg]
    if isinstance(x,tuple): return list(x)
    return x

def default_command():
    directory=str(pathlib.Path(__file__).resolve().parent)
    src="import sys;sys.path.insert(0,sys.argv[1]);from flatbread_q3_session import run_judged_q3;run_judged_q3()"
    return [sys.executable,"-I","-B","-u","-c",src,directory]

def process(args):
    return subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                            env={"OPENBLAS_NUM_THREADS":"1"})

def send(p,x):
    p.stdin.write(json.dumps(x,separators=(",",":"),allow_nan=False).encode()+b"\n");p.stdin.flush()

def receive(p):
    line=p.stdout.readline(2049)
    assert 0<len(line)<=2048 and line.endswith(b"\n"), "missing or invalid course frame"
    return json.loads(line)

def public_fixture():
    return Scenario(3,19017,(Flatbread(2,(45.,55.),1300.),Flatbread(5,(850.,-350.),1250.),
                             Flatbread(17,(-700.,625.),1400.)))

def test_trace(args=None, *, direct_solver=None, expected_id=None):
    if direct_solver is None:
        from flatbread_active import TARGETS
        if TARGETS[3] == "flatbread_q3_missed_contact.solve_course_q3":
            from flatbread_q3_missed_contact import solve_course_q3 as direct_solver, POLICY_ID as expected_id
        elif TARGETS[3] == "flatbread_q3_native_splice.solve_course_q3":
            from flatbread_q3_native_splice import solve_course_q3 as direct_solver, POLICY_ID as expected_id
        elif TARGETS[3] == "flatbread_q3_candidate.solve_course_q3":
            direct_solver,expected_id=solve_course_q3,"q3.fixed-open-dp.v1"
        else:
            raise ValueError("unregistered test target")
    args=args or default_command()
    ref=Simulator(public_fixture(),log=True)
    methods={"position":ref.robot.position,"channel":ref.robot.channel,"move":ref.robot.move,
             "listen":ref.robot.listen,"identify":ref.robot.identify,"eat":ref.robot.eat,
             "elapsed":ref.robot.elapsed_seconds}
    lookup={v.__code__:k for k,v in methods.items()};direct=[]
    def watch(frame,event,value):
        op=lookup.get(frame.f_code)
        if event=="return" and op is not None:
            args=[] if op in ("position","channel","elapsed") else [wire(frame.f_locals["destination" if op=="move" else "channel"])]
            direct.append(([op,*args],wire(value)))
    old=sys.getprofile()
    try:
        sys.setprofile(watch)
        receipt=direct_solver(ref.robot)
    finally: sys.setprofile(old)
    assert receipt["id"]==expected_id
    judge=Simulator(public_fixture(),log=True)
    remote=[];p=process(args)
    try:
        assert receive(p)==HELLO
        send(p,READY)
        for _ in range(50000):
            req=receive(p)
            if req==["done"]:
                send(p,None); break
            assert type(req) is list and req and req[0] in methods
            op,*arg=req
            fn=getattr(judge.robot,"elapsed_seconds" if op=="elapsed" else op)
            answer=wire(fn(tuple(arg[0])) if op=="move" else fn(*arg))
            send(p,answer);remote.append((req,answer))
        else: raise AssertionError("worker omitted done")
        assert p.wait(timeout=45)==0
        assert not p.stdout.read() and not p.stderr.read()
    finally:
        if p.poll() is None: p.kill();p.wait()
        p.stdin.close();p.stdout.close();p.stderr.close()
    assert direct==remote
    x,y=ref.result(),judge.result()
    assert x["actions"]==y["actions"] and x["complete"] and y["complete"]
    assert x["time_until_strategy_stops_s"]==y["time_until_strategy_stops_s"]
    sha=hashlib.sha256(json.dumps(remote,separators=(",",":"),allow_nan=False).encode()).hexdigest()
    return len(remote),len(y["actions"]),sha

def test_rejections(args=None):
    args=args or default_command()
    fake=Robot(lambda:(0,0),lambda:1,lambda p:None,lambda c:None,lambda c:None,lambda c:True)
    try: solve_course_q3(fake)
    except ValueError: pass
    else: raise AssertionError("legacy guard accepted arbitrary robot")
    for response in (["ready","flatbread-course",1,4],["ready","flatbread-course",True,3],"x"*2050):
        p=process(args)
        try:
            assert receive(p)==HELLO
            send(p,response)
            assert p.wait(timeout=10)!=0 and not p.stdout.read()
        finally:
            if p.poll() is None:p.kill();p.wait()
            p.stdin.close();p.stdout.close();p.stderr.close()
    p=subprocess.run(args,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=15)
    assert p.returncode and p.stdout==b""

if __name__=="__main__":
    print(test_trace());test_rejections()
