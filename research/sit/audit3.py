from .score3 import *
def check():
    known={}
    for name in ['nndev','nnconfirm','nnextra','nnconfirm3']:
        h,data=nn(name)
        assert h['model']['sha256']=='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
        for k,g in data:
            assert tuple(k) not in known
            known[tuple(k)]=[g]
    for k,v in json.loads((root/'guarded.json').read_bytes()):
        record=known[tuple(k)]
        assert v['ONNX']==[int(record[0]['fall']),int(effect(record[0])),int(record[0]['refused'])]
        record.append(v)
    for name in ['mapped','damp','damp2','front','combined','tight3','extra','confirm3']:
        p,rows=read(name)
        assert p['walk_parent']=='unified'
        for k,g in rows:
            v=known[tuple(k)]
            assert len({r['start_hash'] for r in g.values()})==1
            assert len({r['prepare_hash'] for r in g.values()})==1
            for key in ['stock','parent']:
                if len(v)>=2:
                    a=v[-1][key]
                    r=g[key]
                    if type(a)==list:
                        assert a==[int(r['fall']),int(effect(r)),int(r['refused'])]
                    else:assert a['trajectory']==r['trajectory']
            v.append(g)
    assert all(len(v)>1 for v in known.values())
    print(len(known),'audited condition keys')
if __name__=='__main__':check()
