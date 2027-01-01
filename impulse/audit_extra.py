"""Read-only verification of supplemental evidence, standard library only."""
from audit import load,digest,folder,lines,Counter
def verify():
    if not __debug__:raise RuntimeError('Run without -O')
    counts=Counter()
    for name in ['extended','sensitivity','sensitivity_neighbourhood','sensitivity_task','blind_aftershock','blind_blocked']:
        for row in lines(name):
            counts[name]+=1
            if name=='extended':
                for k,r in row[1].items():counts[k+'_late']+=r['late']
            if name=='sensitivity':
                c,r=row
                if r['full_test']['fall'] and not r['full_base']['fall']:
                    assert c==load(folder/name/'counterexample.json')['case']
                    counts['new']+=1
            if name=='sensitivity_task':
                c,k,f,p=row
                z=p['test']
                counts['relapse']+=z['relapse']>=0
                counts['post_stop']+=0<=z['halt']<z['relapse']
                counts['jump']+=z['jump']>.3901
            if name=='blind_aftershock':
                for r in row[2]:
                    assert not (r['retry'] or r['wrote_after_lock'] or r['unexpected_go'])
                    counts['repeats']+=1
            if name=='blind_blocked':
                counts['blocked']+=len(row[2])
                assert all(r['active'] and r['fall']==r['locked'] for r in row[2])
    for k,v in dict(extended=9072,sensitivity=12960,sensitivity_neighbourhood=231,sensitivity_task=5184,
           base_late=3,test_late=5,execution_late=0,new=1,relapse=9,post_stop=6,jump=5,repeats=3210,blocked=948).items():
        assert counts[k]==v,(k,counts[k],v)
    sent=folder/'sensitivity_task/sentinels'
    for item in load(sent/'index.json'):
        assert digest(sent/(str(item['case'][0])+'.npz'))==item['sha256']
    assert digest(folder/'sensitivity/counterexample.npz')==load(folder/'sensitivity/counterexample.json')['sha256']
    print(counts)
if __name__=='__main__':verify()
