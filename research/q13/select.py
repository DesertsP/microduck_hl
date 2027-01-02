"""Decision panel on development-validation individuals. Not an independent test."""
from . import rank as R,challenge as C,shape as H,panel as D
from .arena import *
def pick():
    rows=json.load(open(TMP/'rank01.json'))
    names=rows['names']
    s=rows['summary']
    chosen=list(dict.fromkeys([names[0],min(names,key=lambda n:s[n][0]['f']),
        min(names,key=lambda n:s[n][1]['f']),min(names,key=lambda n:s[n][2]['f']),names[1]]))
    bank=R.branches()
    opts={n:H.add(bank[n][0]) for n in chosen}
    main=bank[names[0]][0]
    for n in dict.fromkeys([names[0],'runner2']):
        if n in bank:opts[n+'Settle']=H.add(bank[n][0][:55]+[70,.06,.4,10,0])
    for d,u,h in [(.2,0,0),(.3,0,0),(.42,0,0),(.3,.04,0),(.3,0,.5),(.42,.04,0)]:
        opts[f'mix_{d}_{u}_{h}']=H.add(main,d,u,h)
    return opts
def test(workers,count,repeat=False):
    src=H.composite()
    variants=pick()
    tags=[]
    start=12710000 if repeat else 12700000
    prefix='select02' if repeat else 'select01'
    for group,keys in [('original',design(start,count)),('fir',design(start+2000,count)),
                      ('push',C.disturbances(start+4000,count))]:
        tag=prefix+group
        tags.append(tag)
        D.launch_panel(tag,keys,src,variants,workers,'fir' if group=='fir' else 'original')
    names,report=R.ranking(tags)
    with (TMP/(prefix+'.json')).open('x') as f:json.dump(dict(names=names,summary=report),f,indent=1)
def pooled():
    tables=[json.load(open(TMP/(v+'.json')))['summary'] for v in ['select01','select02']]
    names=list(pick())
    report={}
    for name in names+BASES+['teacher_joint']:
        report[name]=[{k:sum(t[name][i][k] for t in tables) for k in ['n','f','new','done']} for i in range(3)]
    def score(name):
        return (sum(w*(v['f']+.15*v['new'])/v['n'] for w,v in zip([.48,.22,.30],report[name])),
                -sum(v['done'] for v in report[name]))
    names.sort(key=score)
    with (TMP/'pooled.json').open('x') as f:json.dump(dict(names=names,summary=report),f,indent=1)
    for n in names+BASES+['teacher_joint']:print(n,[x['f'] for x in report[n]],round(score(n)[0],6))
if __name__=='__main__':
    if sys.argv[1]=='pool':pooled()
    else:test(int(sys.argv[1]),int(sys.argv[2]),len(sys.argv)>3)
