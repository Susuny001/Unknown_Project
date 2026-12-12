"""Q3 course referee worker: inherited request/response pipes only; no connect or hardware API."""
import json
import math
import os
import stat
import sys

from flatbread_simulator import Reading

PROTOCOL = "flatbread-course"
MAX_LINE = 2048

def _number(x):
    return type(x) in (int, float) and math.isfinite(x)

def _point(x):
    if not isinstance(x,(list,tuple)) or len(x)!=2 or not all(map(_number,x)):
        raise ValueError("invalid course point")
    return tuple(x)

def _channel(x):
    if type(x) is not int or not 1<=x<=20:
        raise ValueError("invalid course channel")
    return x

def _null(x):
    if x is not None: raise ValueError("expected empty course reply")

def _bad_constant(_):
    raise ValueError("nonfinite course frame")

class CourseQ3Session:
    """Opens only the dedicated course protocol on stdin/stdout, with no injected transport."""
    __slots__=("_in","_out","_closed")

    def __init__(self):
        a,b=os.fstat(0),os.fstat(1)
        if not all(stat.S_ISFIFO(s.st_mode) for s in (a,b)) or (a.st_dev,a.st_ino)==(b.st_dev,b.st_ino):
            raise ValueError("two distinct referee pipes are required")
        self._in,self._out=sys.__stdin__.buffer,sys.__stdout__.buffer
        if self._in.fileno()!=0 or self._out.fileno()!=1:
            raise ValueError("referee pipes are not standard fds")
        self._closed=False
        reply=self._request("hello",PROTOCOL,1,3)
        if type(reply) is not list or len(reply)!=4 or reply[:2]!=["ready",PROTOCOL] or any(type(x) is not int for x in reply[2:]) or reply[2:]!=[1,3]:
            raise ValueError("wrong course, version or question")

    def _request(self,*parts):
        if self._closed: raise ValueError("course session has ended")
        payload=json.dumps(parts,separators=(",",":"),allow_nan=False).encode()+b"\n"
        if len(payload)>MAX_LINE: raise ValueError("long course request")
        self._out.write(payload); self._out.flush()
        line=self._in.readline(MAX_LINE+1)
        if len(line)>MAX_LINE or not line.endswith(b"\n"): raise ValueError("truncated course reply")
        return json.loads(line.decode("utf-8"),parse_constant=_bad_constant)

    def position(self): return _point(self._request("position"))
    def channel(self): return _channel(self._request("channel"))
    def move(self,p): return _null(self._request("move",_point(p)))
    def elapsed_seconds(self):
        x=self._request("elapsed")
        if not _number(x) or x<0: raise ValueError("invalid course time")
        return x
    def listen(self,ch):
        x=self._request("listen",_channel(ch))
        if type(x) is not list or len(x)!=2: raise ValueError("invalid course reading")
        kind,bearing=x
        if kind=="bearing" and _number(bearing) and 0<=bearing<360:
            return Reading(kind,bearing)
        if kind in ("strong","absent") and bearing is None: return Reading(kind)
        raise ValueError("invalid course reading")
    def identify(self,ch):
        x=self._request("identify",_channel(ch))
        return None if x is None else _point(x)
    def eat(self,ch):
        x=self._request("eat",_channel(ch))
        if type(x) is not bool: raise ValueError("invalid course result")
        return x
    def finish(self):
        try: _null(self._request("done"))
        finally: self._closed=True

def run_judged_q3():
    # Pin to exactly the same built-in policy as the game; no module/URL supplied over IPC.
    from flatbread_active import TARGETS
    target=TARGETS.get(3)
    if target=="flatbread_q3_candidate.solve_course_q3":
        from flatbread_q3_candidate import CourseQ3 as Policy, _run_and_receipt
    elif target=="flatbread_q3_native_splice.solve_course_q3":
        from flatbread_q3_native_splice import FamilySpliceQ3 as Policy, _run_and_receipt
    elif target=="flatbread_q3_missed_contact.solve_course_q3":
        from flatbread_q3_missed_contact import MissedContactQ3 as Policy, POLICY_ID
        from flatbread_q3 import field_covered
        from flatbread_simulator import MAX_FLATBREADS
        def _run_and_receipt(policy):
            if type(policy) is not Policy:raise ValueError("wrong built-in Q3 course policy")
            policy.run()
            covered=field_covered(policy.scouted)
            cap=len(set(policy.eaten)|set(policy.tracks))>=MAX_FLATBREADS
            return dict(id=POLICY_ID,coverage_certificate=covered,count_cap_reached=cap,
                count_cap_unruled_out=cap and not covered,families_compared=policy.splice_calls,
                changed_first=policy.splice_change,change_types=policy.splice_kind,
                fixed_order_calls=policy.fixed_order_calls,eligible_lists=policy.exact_calls,
                chain_dp_lists=policy.chain_calls,certified_shortcuts=policy.shortcuts,
                contradictions=policy.contradictions)
    else:
        raise ValueError("unregistered course Q3 policy")
    session=CourseQ3Session()
    receipt=_run_and_receipt(Policy(session))
    session.finish()
    return receipt
