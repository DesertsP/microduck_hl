"""Exploratory structured cross of forecast threshold, intervention time and speed."""
import sys
from .bridge import run,source

def sweep():
    cfg={}
    for ix,(th,blend,lp) in enumerate([(.080,0.,.65),(.091,0.,.65),(.10,0.,.65),(.085,.32,.55)]):
        for j,(amp,keep,fade,slow,drag) in enumerate([(1.,100,15,0.,0.),(.8,80,20,0.,0.),
                        (.82,80,20,.32,0.),(.96,45,12,.46,.10),(.86,120,20,.62,0.),(1.,80,20,.22,.08)]):
            cfg[f"g{ix}{j}"]=[th,.032,slow,blend,amp,lp,keep,fade,.38,1.,0.,drag]
    return cfg

if __name__=="__main__":
    run(sys.argv[1],sweep(),source(),5,"train",sys.argv)
