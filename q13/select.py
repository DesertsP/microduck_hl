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
def test(workers,count):
    src=H.composite()
    variants=pick()
    tags=[]
    for group,keys in [('original',design(12700000,count)),('fir',design(12702000,count)),
                      ('push',C.disturbances(12704000,count))]:
        tag='select01'+group
        tags.append(tag)
        D.launch_panel(tag,keys,src,variants,workers,'fir' if group=='fir' else 'original')
    names,report=R.ranking(tags)
    with (TMP/'select01.json').open('x') as f:json.dump(dict(names=names,summary=report),f,indent=1)
if __name__=='__main__':test(int(sys.argv[1]),int(sys.argv[2]))
