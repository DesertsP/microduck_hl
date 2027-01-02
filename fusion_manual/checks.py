"""Deterministic interface regressions, independent of closed-loop scoring."""
import ctypes as c
import unittest
from . import run as r

I, T, D = c.c_int, c.c_longlong, c.c_double


class Pad(c.Structure):
    _fields_ = [(k,T) for k in ("now","sent","seq")] + [
        (k,I) for k in ("owner","authorized","stop","emergency")] + [("v",D*3)]


class Gate(c.Structure):
    _fields_ = [(k,T) for k in ("clock","sent","seq","barrier")] + [
        (k,I) for k in ("owner","armed","fault")] + [("target",D*3)]


class Session(c.Structure):
    _fields_ = [("pad",Gate),("seat",D*4096),("sitting",I),("button",I),("up",I)]


class TestManual(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        r.load()
        r.mod.manual_step.argtypes=[r.P]*6+[I]*3+[r.P]*2

    def setUp(self):
        self.pad=Pad(20,20,1,7,1,0,0)
        self.ctx=Session()
        self.s=(D*4096)()
        self.o=(D*61)()
        self.o[5]=-1
        self.u=(D*14)(*([99]*14))

    def step(self,flags=31,button=0,grant=0):
        return r.mod.manual_step(c.byref(self.ctx),r.lab.rt.params.ctypes.data,
            self.s,self.o,self.u,c.byref(self.pad),flags,button,grant,
            r.seat.duck_action,r.seat.brake_transfer)

    def gate(self,t,v=0,seq=None,sent=None,rc=0):
        a=self.pad
        a.now=t
        a.sent=t if sent is None else sent
        a.seq=t if seq is None else seq
        a.v[0]=v
        self.assertEqual(r.mod.gate_only(c.byref(self.ctx.pad),c.byref(a),0),rc)
        return self.ctx.pad.target[0]

    def test_hold_timeout_neutral(self):
        self.gate(20)
        self.assertEqual(self.gate(40,.2),.2)
        self.assertEqual(self.gate(100,-.1,40,40),.2)
        self.assertEqual(self.gate(120,-.1,39,30),.2)
        self.assertEqual(self.gate(140,.2,40,40),0)
        self.assertEqual(self.gate(160,.2),0)
        self.assertEqual(self.gate(180,0,sent=130),0)
        self.assertEqual(self.gate(200,.2),0)
        self.gate(220)
        self.assertEqual(self.gate(240,.2),.2)

    def test_boundary(self):
        self.gate(20)
        for t in range(120,2120,100):
            self.assertEqual(self.gate(t,.2),.2)

    def test_owner_stop_and_revocation(self):
        self.gate(20)
        for key,value in (("stop",1),("authorized",0),("owner",8)):
            t=self.pad.now
            self.assertEqual(self.gate(t+20,.2),.2)
            setattr(self.pad,key,value)
            self.assertEqual(self.gate(t+40,.2),0)
            self.pad.stop=0
            self.pad.authorized=1
            self.assertEqual(self.gate(t+60,.2),0)
            self.gate(t+80)

    def test_emergency_locked(self):
        self.pad.emergency=1
        self.assertEqual(self.step(),2)
        self.pad.emergency=0
        self.assertEqual(self.step(),2)
        self.assertEqual(list(self.u),[99]*14)

    def test_bad_input(self):
        for v in (float("nan"),float("inf"),.9):
            self.setUp()
            self.gate(20,v,rc=2)
            self.gate(40,rc=2)
        self.setUp()
        self.gate(20,sent=21,rc=2)
        self.setUp()
        self.gate(40)
        self.gate(20,rc=2)

    def test_imu(self):
        self.o[5]=0
        self.assertEqual(self.step(),2)
        self.assertEqual(list(self.u),[99]*14)

    def test_denied_rise(self):
        self.gate(20)
        self.s[0]=1
        self.assertEqual(self.step(),1)
        self.assertEqual(self.s[3750],0)
        self.assertEqual(list(self.u),[99]*14)

    def test_post_recovery_neutral(self):
        self.gate(20)
        self.s[0]=6
        self.s[3753]=self.s[3606]=1
        for t,v,expected in [(40,.2,0),(60,.2,0),(80,0,0),(100,.2,1)]:
            self.pad.now=self.pad.sent=self.pad.seq=t
            self.pad.v[0]=v
            self.assertEqual(self.step(127 if t==40 else 31),0)
            self.assertEqual(int(self.s[3613]>0),expected)

    def test_seat_revocation(self):
        self.assertEqual(self.step(95,1,1),0)
        self.assertEqual(self.ctx.sitting,1)
        self.assertEqual(self.step(95,0,0),2)
        self.assertEqual(self.step(95,0,1),2)


if __name__=="__main__":
    unittest.main()
