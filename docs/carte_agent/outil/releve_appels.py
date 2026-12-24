import sys,json,runpy,collections,os
D='/solutions/agent_slam/'
pairs=collections.Counter(); mon=sys.monitoring; T=mon.PROFILER_ID; mon.use_tool_id(T,'cg')
skip={'<listcomp>','<genexpr>','<dictcomp>','<setcomp>','<lambda>'}
def key(c): return (c.co_filename.split(D)[1], c.co_qualname.replace('<locals>.',''))
def start(code,off):
    if D not in code.co_filename or code.co_name=='<module>': return mon.DISABLE
    f=sys._getframe(2) if False else sys._getframe(1)
    if f.f_code is not code: f=f.f_back
    f=f.f_back; n=0
    while f is not None and (D not in f.f_code.co_filename):
        if n>3: f=None;break
        f=f.f_back;n+=1
    if f is not None: pairs[(f.f_code,code)]+=1
    else: pairs[(None,code)]+=1
sys.path.insert(0,'src')
from swarm_rescue.simulation.gui_map.playground import Playground
def g(self,uid):
    e=self._registry.get_entity_from_uid(uid)
    if e is None: raise KeyError(uid)
    return e
Playground.get_entity_from_uid=g
mon.register_callback(T,mon.events.PY_START,start); mon.set_events(T,mon.events.PY_START)
out=sys.argv[1]; sys.argv=sys.argv[2:]
import signal
def bye(*_):
    mon.set_events(T,0)
    json.dump([[key(a) if a else None,key(b),n] for (a,b),n in pairs.items()],open(out,'w')); print('STOP au delai',len(pairs),flush=True); os._exit(0)
signal.signal(signal.SIGALRM,bye); signal.alarm(int(os.environ.get('LIM','330')))
try: runpy.run_path(sys.argv[0],run_name='__main__')
except SystemExit: pass
finally:
    mon.set_events(T,0)
    json.dump([[key(a) if a else None,key(b),n] for (a,b),n in pairs.items()],open(out,'w'))
    print('pairs',len(pairs))
