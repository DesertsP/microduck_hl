"""Last developer ablation before paired selection. No holdout access."""
from .crosscheck import *
def candidates():
    opts=json.loads((OUT/'phase01/plan.json').read_bytes())['options']
    cfg={key:opts[key] for key in ['A4t104','A5r','B5t104','A13t104']}
    cfg.update(ranked('pulse01',[8,11,13,15,16]))
    for name,k in list(cfg.items()):
        if name in ('A13','A15','A16','B16','B15'):
            cfg[name+'later']=[90]+k[1:]
    return cfg
def launch(n):
    while not (OUT/'pulse01/end.json').exists():time.sleep(7)
    run('late01',[k for k,g in read('phase01',OUT)],candidates(),n,ref='phase01',module='reflex3.c')
if __name__=='__main__':launch(int(sys.argv[1]))
