"""Artificial action logs only. Does not import or run the game or contact any host."""
import contextlib
import hashlib
import hmac
import io
import json
import math
from pathlib import Path
import secrets
import tempfile
import subprocess
import sys
import unittest
import verify_receipts as v

SHA = 'a'*40
FIRST = 40  # artificial scenario identifier

def replay(q,i,kind="full"):
    # Mock ring scan, with 16 mock items. Some fixtures stop immediately after
    # the 16th mock eat so count-only success must not pass.
    foods = [{"channel":c,"position":[0.,0.],"reception_radius":1000.,"direction_deg":None} for c in range(1,17)]
    acts = []
    pos, tuned, t = (0.,0.), 1, 0.
    def add(action, sec, **kw):
        nonlocal t
        t += sec
        acts.append(dict(action=action,duration_s=sec,elapsed_s=t,position_m=pos,**kw))
    def move(p):
        nonlocal pos
        ds = math.dist(pos,p)
        if ds:
            pos=p
            add("move",ds/5,distance_m=ds)
    for c in range(1, 17):
        add("identify",3.,channel=c,result=[0.,0.])
        add("eat",2.,channel=c,result=True)
    final_bite = t
    def ring(radius, n, offset):
        return [(round(radius*math.cos(math.tau*(j+offset)/n), 8),
                 round(radius*math.sin(math.tau*(j+offset)/n), 8)) for j in range(n)]
    points = [(0.,0.)]
    if kind != "early":
        if q == 3:
            points += ring(1230, 7, 0)
        else:
            points += ring(970, 12, 0) + ring(1865, 12, .5)
        for p in points:
            move(p)
            for c in range(17,21):
                if c != tuned:
                    tuned=c
                    add("switch",1.,channel=c)
                add("listen",5.,channel=c,result="absent")
    if kind == "slow":
        move((17000,17000))
    res=dict(question=q,seed=FIRST+i-1,eaten=16,total=16,complete=True,collection_time_s=final_bite,
             time_until_strategy_stops_s=t,seconds_per_flatbread_until_stop=t/16,
             seconds_per_flatbread=1.,passes=True,uneaten_channels=[],actions=acts)
    return dict(id=f'{q*100+i:032x}',scenario=dict(question=q,seed=FIRST+i-1,flatbreads=foods),
                algorithm_commit=SHA,result=res)

def encode(obj):
    return json.dumps(obj,separators=(',',':')).encode()

class Test(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.root=Path(self.temp.name)
        self.key=secrets.token_bytes(32)
        (self.root/'capture.key').write_bytes(self.key)
        (self.root/'private.txt').write_text(str(FIRST))
        self.records=[]
    def tearDown(self): self.temp.cleanup()
    def add(self,q,i,kind='full',mut=None):
        g=replay(q,i,kind)
        if mut: mut(g)
        p=self.root/f'q{q}';p.mkdir(exist_ok=True)
        b=encode(g);(p/f'{i:02}.json').write_bytes(b)
        self.records.append(dict(question=q,round=i,replay_sha256=hashlib.sha256(b).hexdigest()))
    def attest(self):
        m=dict(schema=v.SCHEMA,origin=v.SITE,verified_runtime_commit=SHA,mode='original-series',records=self.records)
        b=encode(m)
        (self.root/'capture.json').write_bytes(b)
        (self.root/'capture.hmac').write_text(hmac.new(self.key,b,'sha256').hexdigest())
    def runcheck(self,extras=()):
        out,err=io.StringIO(),io.StringIO()
        args=['--sha',SHA,'--bundle',str(self.root),'--first-seed-file',str(self.root/'private.txt'),
              '--capture-key',str(self.root/'capture.key'),*extras]
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err): code=v.main(args)
        return code,out.getvalue(),err.getvalue()
    def test_full_20_and_chart(self):
        for q,i in sorted(v.KEYS):self.add(q,i)
        self.attest()
        self.assertEqual(self.runcheck()[0],0)
        self.assertFalse((self.root/'chart.csv').exists())
        args=['--csv',str(self.root/'chart.csv')]
        self.assertEqual(self.runcheck(args)[0],0)
        lines=(self.root/'chart.csv').read_text().splitlines()
        self.assertEqual(lines[0],'question,round,seconds_per_item,stop_seconds');self.assertEqual(len(lines),21)
        self.assertEqual(self.runcheck(args)[0],2) # no overwrite
    def test_early_16(self):
        for i in range(1,11): self.add(3,i,kind='early' if i==4 else 'full')
        self.attest()
        _,out,_=self.runcheck()
        self.assertIn("第3问 ≤250 秒/枚：无法验收",out)
    def test_overlimit_despite_flag(self):
        self.add(3,1,kind='slow');self.attest()
        self.assertIn("第3问 ≤250 秒/枚：不通过",self.runcheck()[1])
    def test_one_q4_trace_four_tiers(self):
        records={(4,i):('f'*32,4300,10,True,True) for i in range(1,11)}
        self.assertEqual([v.grade(records,4,l) for l in v.LIMITS[4]], ['通过','通过','不通过','不通过'])
        for i in range(1,11):records[4,i]=('f'*32,3500,10,True,True)
        self.assertEqual(v.grade(records,4,350),'通过')
        records[4,9]=('f'*32,3500.000000001,10,True,True)
        self.assertEqual(v.grade(records,4,350),'不通过')
    def test_q4_inward_receivers_cannot_cover_outward(self):
        ring=[(round(1200*math.cos(j*math.tau/8),6),round(1200*math.sin(j*math.tau/8),6)) for j in range(8)]
        ps=tuple([(0.,0.)]+ring)
        self.assertTrue(v.coverage(3,ps,()))
        self.assertFalse(v.coverage(4,ps,()))
    def test_coverage_required_per_unknown_channel(self):
        for i in range(1,11):
            def swap(g):
                for a in g['result']['actions']:
                    if a['action'] in ('listen','switch') and a.get('channel')==20:
                        a['channel']=1
                        if a['action']=='listen': a['result']='absent'
            self.add(3,i,mut=swap if i==6 else None)
        self.attest()
        self.assertIn('第3问 ≤250 秒/枚：无法验收',self.runcheck()[1])
    def test_reject_mixed_sha_seed_custom_clock(self):
        for k,mut in enumerate([
            lambda g:g.update(algorithm_commit='b'*40),
            lambda g:g['scenario'].update(seed=FIRST+777),
            lambda g:g.update(custom=True),
            lambda g:g['result'].update(time_until_strategy_stops_s=0),
            lambda g:g['result'].update(actions=[]),
            lambda g:g['result']['actions'][-1].update(elapsed_s=0)
        ],1):
            self.add(3,k,kind='slow',mut=mut)
        self.attest()
        self.assertNotIn('：不通过',self.runcheck()[1])
    def test_accept_known_miss_only_from_authenticated_actions(self):
        records={(3,2):('c'*32,1000,16,False,False)}
        self.assertEqual(v.grade(records,3,250),'不通过')
    def test_bad_signature_or_changed_replay(self):
        self.add(3,1,'slow');self.attest()
        p=self.root/'q3'/'01.json';old=p.read_bytes()
        p.write_bytes(old+b' ')
        self.assertNotIn('：不通过',self.runcheck()[1])
        p.write_bytes(old)
        (self.root/'capture.hmac').write_text('0'*64)
        self.assertNotIn('：不通过',self.runcheck()[1])
    def test_missing_raw_export_or_duplicate(self):
        self.add(3,1,'slow')
        self.assertNotIn('：不通过',self.runcheck()[1])
        self.records+=self.records
        self.attest()
        self.assertNotIn('：不通过',self.runcheck()[1])
        csvfile=self.root/'x.csv'
        self.runcheck(['--csv',str(csvfile)])
        self.assertFalse(csvfile.exists())
    def test_real_cli_entrypoint(self):
        for q,i in sorted(v.KEYS): self.add(q,i)
        self.attest()
        run=subprocess.run([sys.executable, "-B", str(Path(v.__file__).resolve()), "--sha", SHA,
                            "--bundle",str(self.root),"--first-seed-file",str(self.root/"private.txt"),
                            "--capture-key",str(self.root/"capture.key")],capture_output=True,text=True,timeout=30)
        self.assertEqual(run.returncode,0,run.stderr)
        self.assertEqual(run.stdout.count("：通过"),5)
        self.assertNotIn("seed",run.stdout)
        self.assertEqual(run.stderr,"")
    def test_non_json_duplicate_key_and_nan(self):
        for val in (b'{"q":1,"q":2}',b'{"x":NaN}'):
            with self.assertRaises(ValueError):v.parse(val)

if __name__=='__main__':unittest.main()
