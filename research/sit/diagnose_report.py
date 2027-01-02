from .rescue import *
def analyze():
    records=json.loads((HERE/'diagnostic.json').read_bytes())
    old=list(pairs())
    assert len(records)==len(old)==129
    for sign in ('front','back'):
        group=[]
        for (k,b,a),(key,name,g) in zip(old,records):
            assert k==key and g['ONNX']==[0,int(effect(a)),int(a['refused'])]
            if sign==name:group.append((a,g))
        print(sign,len(group),
            'tilt30/refused/neck>1/all three',
            *[sum(pred(a) for a,g in group) for pred in (
                lambda a:a['tilt']>=30,lambda a:a['refused'],lambda a:a['limit_peak'][5]>1,
                lambda a:a['tilt']>=30 and a['refused'] and a['limit_peak'][5]>1)])
        for key in ('ONNX','parent','0','20','35','50'):
            print(key,np.sum([g[key] for a,g in group],axis=0))
if __name__=='__main__':analyze()
