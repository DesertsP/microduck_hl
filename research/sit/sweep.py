from .bench import *
if __name__=="__main__":
    cfg={"stock":[0]*6}
    for i,axes in enumerate([( .30,-.115,-.087,0),(.40,-.20,-.12,0),(.32,0,0,0),(.22,-.12,.09,0),
                        (0,0,.15,0),(0,0,-.15,0),(.2,-.15,-.08,-.18),(.2,-.15,-.08,.18),
                        (-.18,.06,.09,0),(0,.14,0,0),(0,-.14,0,0),(.30,-.055,-.16,0)]):
        for level in (.055,.085):
            cfg[f"p{i}_{level}"]=[*axes[:3],level,axes[3],13]
    keys=[k for k,g in map(json.loads,gzip.open(HERE/"screen/stats.gz")) if g["stock"]["fall"] or g["shift"]["active"] or g["hip"]["active"]]
    launch("pulse",list(map(tuple,keys)),cfg,(HERE/"pulse.c").read_text())
