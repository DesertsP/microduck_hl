"""Check clean committed C against the full pre-freeze diagnostics, no refit."""
import subprocess
from .finalsuite import *
def main():
    src=subprocess.check_output(['git','show','85ba5d3:impulse/frozen/impulse.c'])
    assert src==restore().encode()
    # Last return-only tweak has no effect on the ordinary walk API.
    rows=read('dress')
    execute('replay_dev',[c for c,r in rows],['test'],['full'],8,src.decode())
    new=read('replay_dev')
    assert all(c==d and a['full_test']==b['full_test'] for (c,a),(d,b) in zip(rows,new,strict=True))
    summary=dict(source=sha(src),equal_scores_and_hashes=len(new),contracts=contracts(src.decode()))
    (OUT/'replay_dev/confirmation.json').write_text(dump(summary))
    print(summary)
if __name__=='__main__':main()

