from .bench import *
if __name__=="__main__":
    cfg={"stock":[0]*6}
    for i,(x,y,z,h,d) in enumerate([(.20,-.15,-.08,.18,13),(.30,-.115,-.087,.16,13),
            (.25,-.12,-.09,.26,11),(.30,-.115,-.087,0,13),(.16,-.1,-.07,.10,10),
            (.20,-.10,-.08,.12,8),(.25,-.12,-.065,.21,15)]):
        for level in (.058,.063,.068,.073,.078):
            cfg[f"r{i}_{level}"]=[x,y,z,level,h,d]
    keys=[tuple(k) for k,g in map(json.loads,gzip.open(HERE/"pulse/stats.gz")) if g["p7_0.055"]["active"]]
    launch("tune",keys,cfg,(HERE/"pulse.c").read_text())
