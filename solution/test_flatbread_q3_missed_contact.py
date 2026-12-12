import math,unittest
from flatbread_q3_missed_contact import one_stop,supports,solve_course_q3
class TestMissedContact(unittest.TestCase):
    def test_miss_is_necessary(self):
        P=[(-30.,-1.),(30.,-1.),(30.,1.),(-30.,1.)];p=(-12.,0.);b=(22.,0.)
        self.assertIsNone(one_stop(p,b,P,[]));q=one_stop(p,b,P,[p]);self.assertIsNotNone(q)
        self.assertLess(q[0],b[0]-10);self.assertTrue(any(math.dist(q,x)>20 for x in P))
        for j in range(601):
            for y in (-1.,0.,1.):
                x=(-30.+j/10,y)
                if math.dist(x,p)>20:self.assertLessEqual(math.dist(q,x),20)
    def test_separated_survivors_reject(self):
        P=[(-70.,-1.),(70.,-1.),(70.,1.),(-70.,1.)]
        self.assertIsNone(one_stop((0.,0.),(50.,0.),P,[(0.,0.)]))
    def test_prior_circles_intersect(self):
        P=[(-23.,-23.),(23.,-23.),(23.,23.),(-23.,23.)];miss=[(-13.,0.),(13.,0.),(0.,15.)]
        pts=supports(P,miss)
        self.assertTrue(any(abs(x)<1e-7 and y<0 and -16<y<-15 for x,y in pts))
        for q in ((17.,8.),(-7.,23.),(12.,-3.)):
            upper=max(math.dist(q,w) for w in pts)
            for x in range(-23,24):
                for y in range(-23,24):
                    if all(math.dist((x,y),m)>20 for m in miss):
                        self.assertLessEqual(math.dist(q,(x,y)),upper+1e-7)
    def test_reject_zero_area_or_no_unscanned_residual(self):
        self.assertIsNone(one_stop((0,0),(19,0),[(0,0),(3,0),(8,0)],[(0,0)]))
        self.assertIsNone(one_stop((0,0),(19,0),[(0,0),(3,0),(0,8)],[(0,0)]))
