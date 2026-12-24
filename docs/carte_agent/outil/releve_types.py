import sys,json,runpy,collections,itertools
sys.path.insert(0,'src')
D='/solutions/agent_slam/'; M='agent_slam'
from swarm_rescue.simulation.gui_map.playground import Playground
def g(self,uid):
    e=self._registry.get_entity_from_uid(uid)
    if e is None: raise KeyError(uid)
    return e
Playground.get_entity_from_uid=g
mon=sys.monitoring;T=mon.PROFILER_ID;mon.use_tool_id(T,'ty')
loc=collections.defaultdict(set);attr=collections.defaultdict(set);ret=collections.defaultdict(set);cnt=collections.Counter()
def cl(o):
    t=type(o)
    return t.__qualname__ if M in (t.__module__ or '') and 'def' not in t.__name__ else None
def kinds(o,d=0):
    c=cl(o)
    if c: return {c}
    if d<2 and isinstance(o,(list,tuple,set,dict,collections.deque)) and o:
        it=o.values() if isinstance(o,dict) else o
        r=set()
        for x in itertools.islice(it,4): r|={'*'+k for k in kinds(x,d+1)}
        return r
    return set()
def names(o):
    for a in getattr(o,'__dict__',{}): yield a
    for k in type(o).__mro__:
        s=k.__dict__.get('__slots__',());yield from ([s] if isinstance(s,str) else s)
def end(code,off,rv):
    if D not in code.co_filename: return mon.DISABLE
    cnt[code]+=1
    n=cnt[code]
    if n>25 and n%97: return
    if n>5000: return
    k=code.co_filename.split(D)[1]+'::'+code.co_qualname.replace('<locals>.','')
    f=sys._getframe(1)
    for v,o in list(f.f_locals.items()):
        ks=kinds(o)
        if ks: loc[k+'::'+v]|=ks
        c=cl(o)
        if c:
            for a in set(names(o)):
                try: x=getattr(o,a)
                except AttributeError: continue
                kk=kinds(x)
                if kk: attr[c+'.'+a]|=kk
    r=kinds(rv)
    if r: ret[k]|=r
mon.register_callback(T,mon.events.PY_RETURN,end);mon.set_events(T,mon.events.PY_RETURN)
out=sys.argv[1];sys.argv=sys.argv[2:]
try: runpy.run_path(sys.argv[0],run_name='__main__')
except SystemExit: pass
finally:
    mon.set_events(T,0)
    json.dump(dict(loc={k:sorted(v) for k,v in loc.items()},attr={k:sorted(v) for k,v in attr.items()},ret={k:sorted(v) for k,v in ret.items()}),open(out,'w'),indent=0)
