from .student import *
if __name__=='__main__':
    from .teacher import launch_nn
    d=json.loads((HERE/'student_lock.json').read_bytes())
    code=render()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['n']))
    launch_nn('nnfinal',keys,'unified')
    launch('studentfinal',keys,cfg([d['gain']]),code,8,'unified')
