from .review import *
def analyze(rows):
    c=report(rows)
    flips=[k for k,g in rows if all(v['fall'] for v in g.values()) and (g['stock']['fall_pitch']<0)!=(g['candidate']['fall_pitch']<0)]
    print(*[c[x] for x in 'n Aok Bok Afall Bfall Aback Bback saved full new extra lost changed on Aref Bref Alimit Blimit Astable Bstable'.split()],len(flips))
if __name__=='__main__':
    d=json.loads((root/'qlock.json').read_bytes())
    dev={k[0] for name in ('qdev','rapid','hold','screen','windows','cross') for k,g in read(name)[1]}
    for name in ('qhold','qmain'):
        p,rows=read(name)
        assert {k[0] for k,g in rows}==set(range(d['start'],d['start']+d['n']))
        assert len(rows)==28*d['n'] and not dev.intersection(k[0] for k,g in rows)
        assert hashlib.sha256((root/name/'assist.c').read_text().encode()).hexdigest()==d['sha']
        assert p['params']['candidate']==d['params']
        if name=='qhold':keys=p['keys']
        else:assert keys==p['keys']
        print(report(rows))
        for index in (4,5):
            for label in sorted({k[index] for k,g in rows},key=str):
                print(label,end=' ')
                analyze([(k,g) for k,g in rows if k[index]==label])
        for stress in (False,True):
            print('stress',stress,end=' ')
            analyze([(k,g) for k,g in rows if k[4]=='wood' and (k[5] in ('grid','near'))==stress])
        for k,g in rows:
            a,b=g.values()
            if (not a['fall'] and b['fall']) or (a['success'] and not b['success']):
                print('regression',k,b['on'],b['fall_pitch'])
