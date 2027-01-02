"""Reconstruct only the reviewed pure-C payload without simulator or private data."""
from .candidate import ROOT,HERE,build,sha
import argparse,json

EXPECTED='b67bc4e0d44f109ba8940ccf20719378d332d46b6e0bdfb349bfa87d79c1c7da'

def reconstruct():
    base=(ROOT/'v2/g37/original/merged.c').read_text(encoding='utf8')
    impulse=(ROOT/'impulse/frozen/impulse.c').read_text(encoding='utf8')
    if not impulse.startswith(base):
        raise ValueError('impulse parent differs')
    joint=build()+'''
API int adaptive(const double*p,double*s,const double*o,double*u){
    return control(p,s,o,u);
}
'''+impulse[len(base):]
    folder=HERE/'balance/lock'
    lock=json.loads((folder/'lock.json').read_bytes())
    ext=(folder/'student.c').read_text(encoding='utf8')
    if lock['weights'] or sha(joint)!=lock['parent'] or sha(ext)!=lock['ext']:
        raise ValueError('expected the frozen no-weights variant')
    entry='API int duck_action('
    parent=joint.replace(entry,'static int joint_action(')
    params='static const double params[]={'+','.join(map(str,lock['params']))+'};\n'
    student=ext.replace('duck_action(','joint_action(').replace('static int student(',entry)
    code=parent+'\n'+params+student
    if not sha(code)==lock['source']==EXPECTED:
        raise ValueError('reconstruction does not match the reviewed payload')
    return code.encode('utf8')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true',help='Create local/balance3h/frozen.c exclusively')
    args=parser.parse_args()
    data=reconstruct()
    print(EXPECTED,len(data),'bytes')
    if args.write:
        path=ROOT/'local/balance3h/frozen.c'
        path.parent.mkdir(exist_ok=True,parents=True)
        with path.open('xb') as f:f.write(data)

if __name__=='__main__':main()
