"""Additional validation within development. Not the blind holdout."""
from .combine import *
def configs():
    a=get('joint1',40)
    b=make(a,-.01,.052,.97,.62,.18,1.48,.19,.06,.03)
    c=variant(b,.46,.084,0.,-.445)
    m=sweep()[4]
    return {'m40':variant(a,.5,.09,0.,-.5),'t40':b,'mt40':c,'ms40':variant(m,.5,.09,0.,-.5),'s40':m,
            's54':make(get('joint1',54),-.01,.052,.97,.62,.18,1.48,.19,.06,.03),
            'mt54':variant(make(get('joint1',54),-.01,.052,.97,.62,.18,1.48,.19,.06,.03),.46,.084,0.,-.445),
            'track23':get('tracking',23),'track45':get('tracking',45)}
def cross():
    activate_guard()
    tags=configs()
    verify_trials(91060000,'audit',[(tag,tags[tag]) for tag in ('mt40','ms40','t40','s40','mt54','m40','track45','track23','s54')],4)
if __name__=='__main__':cross()
