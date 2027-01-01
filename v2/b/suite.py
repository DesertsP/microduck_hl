"""Single-process campaign. Keep the startup ABI for each panel separate."""
from . import serial,screen
from importlib import import_module
import sys,time
groups = [['b','x','y'],['z','w'],['n'],['motor','e','p']]
aliases = {'b':'baseline','n':'bank_novel','p':'bank_pressure','motor':'bank_motor','e':'bank_endurance'}
def main(label,g,wait_for):
    if label.startswith('b'): raise ValueError('use numeric suffix only')
    while not all((screen.OUT/name/'complete.json').is_file() for name in wait_for.split(',')):
        time.sleep(1)
    for tag in groups[int(g)]:
        serial.main(tag+label,'b'+label,aliases.get(tag,'b'+tag+'_cache'))
if __name__=='__main__':main(*sys.argv[1:])
