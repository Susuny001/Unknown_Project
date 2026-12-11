"""Opt-in V7 geometry-free schedule tests; public course parity test. Never changes the registry on disk."""
import math
from flatbread_q3_native_splice import solve_course_q3, POLICY_ID

def test_splice():
    import itertools,random
    from flatbread_q3_native_splice import splice_whole
    from flatbread_q3 import Visit
    A,B,C,D=(10.,0.),(100.,0.),(-100.,0.),(12.,0.)
    assets={A:{0},B:{1},C:{0},D:{1}}
    wk=(Visit((6.,0.),pickup=2),Visit((14.,0.),pickup=3))
    p=(Visit(A,survey=True),wk[0],Visit(B,survey=True),wk[1])
    q=(Visit(C,survey=True),wk[0],Visit(D,survey=True),wk[1])
    def cert(f):return set.union(set(),*(assets[i] for i in f))=={0,1}
    def price(s):
     pts=((0.,0.),)+tuple(v.point for v in s)
     n=sum(math.dist(a,b) for a,b in zip(pts,pts[1:]));return n,n
    seq,meta=splice_whole((0.,0.),[p,q],q,{2,3},cert,price)
    assert meta[3]=="splice" and seq[0]==p[0] and price(seq)<min(price(p),price(q))
    assert {v.point for v in seq if v.survey}=={A,D}
    assets[B].add(2);assets[C].add(2)
    cert2=lambda f:set.union(set(),*(assets[i] for i in f))=={0,1,2}
    seq2,meta2=splice_whole((0.,0.),[p,q],q,{2,3},cert2,price)
    assert cert2({v.point for v in seq2 if v.survey}) and seq2!=seq
    # Independent enumeration: take contiguous crop pairs, then remove a repeated
    # already-consumed ticket object. Do not reuse the production candidate builder.
    rng=random.Random(63107);counter=0
    for rep in range(65):
     def make(first,second):
      t=[Visit(first,survey=True),Visit(second,survey=True),*wk];rng.shuffle(t);return tuple(t)
     x,y=make(A,B),make(C,D)
     bests=[]
     for source,target in ((x,y),(y,x)):
      for i in range(1,len(source)+1):
       if not source[i-1].survey:continue
       for j in range(1,len(target)):
        a,b=source[:i],target[j:]
        if not any(v.survey and v not in a for v in b):continue
        z=tuple(dict.fromkeys(a+b))
        if len([v for v in z if v.pickup])!=2:continue
        f={v.point for v in z if v.survey}
        if f=={v.point for v in source if v.survey}:continue
        if cert2(f):bests.append(z)
     result,meta=splice_whole((0.,0.),[x,y],y,{2,3},cert2,price)
     want=min(price(seq)[0] for seq in [x,y]+bests)
     assert abs(price(result)[0]-want)<1e-9
     counter+=1
    print("65 exact independent cross-family cases; hard singleton retained; distinct first true; hybrid cost",price(seq)[0])

def test_native_scorer():
    from flatbread_q3_native_splice import FamilySpliceQ3 as CourseQ3,splice_whole
    from flatbread_q3 import Visit,JointOmniSearch
    from flatbread_simulator import Simulator,Scenario,Flatbread
    from math import dist
    sim=Simulator(Scenario(3,19,(Flatbread(2,(40.,60.),1250.),Flatbread(3,(90.,40.),1250.))),log=True)
    p=CourseQ3(sim.robot);radi={2:18.,3:16.}
    a,b,c,d=(10.,0.),(100.,0.),(-100.,0.),(12.,0.)
    u=Visit((6.,0.),pickup=2);w=Visit((14.,0.),pickup=3)
    A=(Visit(a,survey=True),u,Visit(b,survey=True),w);B=(Visit(c,survey=True),u,Visit(d,survey=True),w)
    def price(seq):
     path=((0.,0.),)+tuple(v.point for v in seq)
     cost=JointOmniSearch.forecast(p,(0.,0.),seq,radi,{})
     return cost,sum(dist(i,j)/5. for i,j in zip(path,path[1:]))+120*sum(v.survey for v in seq)
    def covers(f):return bool({a,c}&f) and bool({b,d}&f)
    choice,meta=splice_whole((0.,0.),[A,B],B,set(radi),covers,price)
    assert choice[0]!=B[0] and meta[3]=="splice" and price(choice)[0]<min(price(A)[0],price(B)[0])
    assert covers({v.point for v in choice if v.survey}) and not sim.result()["actions"]
    print("native v1 scorer certifies different first, no simulation queries:", [round(price(s)[0],3) for s in (A,B,choice)])

def test_official_session():
    from flatbread_active import TARGETS
    from test_flatbread_q3_session import test_trace
    assert TARGETS[3]=="flatbread_q3_native_splice.solve_course_q3"
    return test_trace(direct_solver=solve_course_q3,expected_id=POLICY_ID)

if __name__=="__main__":
    test_splice();test_native_scorer()
    print(test_official_session())
