from pathlib import Path
import gzip
D=Path(__file__).resolve().parent


def overlay():
    manual=(D/'manual.c').read_text()
    assert manual.count('return rise_flow(')==1
    return (D/'brake.c').read_text()+manual.replace('return rise_flow(', 'return damped_rise(')


def source():
    bench=(D/'bench.c').read_text().replace('if(b.actor==3){','''if(b.actor>=3){
        /* Mirror field_handoff: clear controller and pad after RECOVERED.
           The engine retains the last delivered actions. */
        if(s[3753]){
            memset(s,0,4096*sizeof(double));
            memset(c,0,sizeof(*c));
        }''')
    frozen=gzip.decompress((D.parent/'research/fusion/frozen/walk.c.gz').read_bytes())
    code=overlay().replace('return damped_rise(', 'return (brake_enabled?damped_rise:rise_flow)(')
    bench=bench.replace('b.actor=actor;', 'brake_enabled=actor==4;b.actor=actor;')
    return frozen+b'\nstatic int brake_enabled;\n'+(code+bench).encode()


if __name__=='__main__':
    (D.parent/'local/manual-board/brake.c').write_bytes(source())
