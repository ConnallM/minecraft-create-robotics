"""Run a Lua script under Lua 5.2 (closest to CC:Tweaked's Cobalt) with the drone code on the path.
   python -I runlua.py <script.lua> [args...]      (needs `pip install lupa`)"""
import os, sys
import lupa.lua52 as lupa

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.abspath(os.path.join(here, '..', '..'))
src = os.path.join(root, 'src', 'drone')
L = lupa.LuaRuntime(unpack_returned_tuples=True)
g = L.globals()
paths = [os.path.join(here, '?.lua'), os.path.join(src, '?.lua'), os.path.join(root, 'src', 'station', '?.lua')]
g.package.path = ';'.join(p.replace('\\', '/') for p in paths) + ';' + g.package.path
g.SRCDIR = src.replace('\\', '/') + '/'
g.SIMDIR = here.replace('\\', '/') + '/'
args = L.table(*sys.argv[2:])
g.arg = args
with open(sys.argv[1], encoding='utf-8') as f:
    code = f.read()
fn = L.execute('return function(code, name) return assert(load(code, "@" .. name)) end')(code, os.path.basename(sys.argv[1]))
fn(*sys.argv[2:])
