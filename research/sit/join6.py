from .pulse6 import *
def joint():
    text=(HERE/'pulse6/assist.c').read_text()
    early=read('early6')[0]['params']
    rear=read('pulse6')[0]['params']
    def table(name,data):
        return 'static const double '+name+'[][6]='+json.dumps([[0]*6]+data).replace('[','{').replace(']','}')+';\n'
    header=table('front6',[early['e'+str(i)] for i in [10,17,36,38,45,58,65]])+table('rear6',[rear['p'+str(i)] for i in [10,20,46,5]])
    text=text.replace('j<20||j>=90','j<18||j>=90').replace('    if(j==20){','''
    const double *f=front6[(int)gains[0]],*b6=rear6[(int)gains[1]];
    if(j==18 && gains[0] && o[3]>gains[2])s[926]=1;
    if(j==20 && gains[1] && !s[926]){''').replace('x< -gains[0]','x< -gains[3]').replace('if(!s[920]||j>=43)','if((!s[920]&&!s[926])||j>=43)').replace('double a=j<36?', 'double a=s[926]?(j<18+f[4]?f[i]*gains[4]:0.):j<36?').replace('*gains[i+1]','*b6[i+1]')
    return header+text
if __name__=='__main__':
    xy,rows,x=data()
    cfg=controls()
    for i in range(1,8):
        for h in (.05,.07):cfg[f'f{i}-{h}']=[i,0,h,14,1,1]
    for i in range(1,5):cfg[f'b{i}']=[0,i,.07,14,1,1]
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if xy[i,0,18,3]>.0499 or x[i]<-13.99 or g['parent'][0]]
    print(len(keys),flush=True)
    launch('join6',keys,cfg,joint(),16,'unified')
