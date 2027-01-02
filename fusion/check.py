"""Regression checks for protocol denominators, candidate choice and missing events."""
from .audit import *
import unittest
def check_history():
    for v in ['screen','review']:
        history=root/'history'
        answer=json.loads(((history/'decision.json') if v=='screen' else (root/'selection.json')).read_bytes())
        arms=json.loads(((history if v=='screen' else root)/'arms.json').read_bytes())['ks']
        assert answer['k']==arms[answer['winner']]
        assert min(range(1,len(arms)),key=lambda t:answer['values'][t]['rank'])==answer['winner']
        def read_metrics(title):
            with gzip.open(history/(v+'-'+title+'.gz'),'rt')as f:
                return list(map(json.loads,f))
        a,b,c=[read_metrics(n)for n in ['long','seat','short']]
        for ix,expected in enumerate(answer['values']):
            m=[r[ix]for job,r in a if r[ix]['north']!=None]
            f=[r[ix]for job,r in a if job[1][-1]!='again' and r[ix]['north']!=None and r[ix]['stable']>=0]
            q=[r[ix]for job,r in c if job[1][1]not in ('stand','stop') and job[1][-1]>0]
            def mean(values):
                x=list(values);return sum(x)/len(x)
            vals=dict(north=mean(r['north']for r in m),resume=mean(r['continued']for r in m if r['continued']!=None),
                up=mean(r['stable']>=0 for r in m if r['fall']>=0),repeat=mean(r['relapse']>=0 for r in f),
                replay=sum(r['replay']for r in m),h95=quant([r['peaks'][0]for r in m],95),
                t95=quant([r['peaks'][2]for r in m],95),fall=mean(r['fall']for r in q),
                strict=mean(r['success']for r in q),chair=mean(r[ix]['done']for job,r in b))
            for key,x in vals.items():assert x==expected[key],(v,ix,key,x)
class Check(unittest.TestCase):
    def test_history(self):
        check_history()
    def test_lifecycle(self):
        rows=load('long')
        self.assertEqual(len(rows),4332)
        for (_,job),g in rows:
            for v in g:
                eligible=job[-1] in ('live','again','cancel','halt')
                self.assertEqual(eligible,v['north']!=None)
                if v['north']:
                    self.assertTrue(v['stable_end'])
                    self.assertEqual(v['relapse'],-1)
                    if job[-1] in ('live','again'):
                        self.assertGreaterEqual(min(v['gain'],v['last_gain']),.4)
                        if v['fall']>=0:self.assertTrue(v['continued'])
                if job[-1] in ('cancel','halt'):self.assertEqual(v['replay'],0)
                if v['relapse']>=0:self.assertTrue(0<=v['stable']<v['relapse'])
            if job[-1]=='denied':self.assertEqual(g[1]['attempt'],-1)
    def test_frozen(self):
        locked=json.loads((root/'frozen/lock.json').read_bytes())
        self.assertEqual(locked['k'],json.loads((root/'selection.json').read_bytes())['k'])
        for name,h in locked['scripts'].items():self.assertEqual(sha(root/name),h)
    def test_recomputed(self):
        self.assertEqual(compute(),json.loads((root/'results.json').read_bytes()))
if __name__=='__main__':unittest.main()
