"""Graphe à la fonction d'agent_slam : appels, rappels, états partagés, radio. Statique (AST) + types et appels
observés en partie (types.json, g*.json). Usage : extract.py <agent_slam> <dossier traces> <sortie.json>"""
import ast,json,sys,re,collections,glob,os
SRC,TR,OUT=sys.argv[1:4]
dd=collections.defaultdict
ty=json.load(open(TR+'/types.json'))
files=sorted(os.path.relpath(p,SRC) for p in glob.glob(SRC+'/**/*.py',recursive=True) if '__pycache__' not in p)
T={f:ast.parse(open(f'{SRC}/{f}').read()) for f in files}
TXT={f:open(f'{SRC}/{f}').read().split('\n') for f in files}
modfile={f[:-3].replace('/','.'):f for f in files}; modfile['brains']='brains/__init__.py'
F={}; C={}      # fonctions, classes
def visit(f,body,q,cls,parent):
    for n in body:
        if isinstance(n,ast.ClassDef):
            C[n.name]=dict(f=f,bases=[b.id if isinstance(b,ast.Name) else getattr(b,'attr','') for b in n.bases],m={},node=n)
            visit(f,n.body,q+n.name+'.',n.name,None)
        elif isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)):
            k=f'{f}::{q}{n.name}'
            setter=any(ast.unparse(d).endswith('.setter') for d in n.decorator_list)
            if setter: k+='.setter'
            F[k]=dict(f=f,q=q+n.name,cls=cls,parent=parent,node=n,prop=any(ast.unparse(d) in('property',) for d in n.decorator_list),
                      static=any(ast.unparse(d)=='staticmethod' for d in n.decorator_list))
            if parent is None and cls: C[cls]['m'][n.name+('.setter' if setter else '')]=k
            inner=[]
            def walk(x):
                for c in ast.iter_child_nodes(x):
                    if isinstance(c,(ast.FunctionDef,ast.ClassDef)): inner.append(c)
                    elif not isinstance(c,ast.Lambda): walk(c)
            walk(n); visit(f,inner,q+n.name+'.',cls,k)
        elif isinstance(n,(ast.If,ast.Try)): visit(f,n.body+getattr(n,'orelse',[]),q,cls,parent)
for f in files: visit(f,T[f].body,'',None,None)
sub=dd(set)
def mro(c,seen=None):
    out=[c]
    for b in C.get(c,{}).get('bases',[]):
        if b in C: out+=[x for x in mro(b) if x not in out]
    return out
for c in C:
    for b in mro(c)[1:]: sub[b].add(c)
HOST={'MapEvents':'Slam','SlamComm':'Slam','WallDrop':'Hand','SemanticComm':'SemanticMap','Cuts':'SemanticMap','RegionShare':'SemanticMap'}
# imports et noms de module
IMP={}
for f in files:
    d={}; pkg=f.split('/')[:-1]
    for n in ast.walk(T[f]):
        if isinstance(n,ast.ImportFrom):
            base='.'.join(pkg[:len(pkg)-(n.level-1)]) if n.level else ''
            m='.'.join(x for x in(base,n.module or '') if x)
            if not n.level and 'agent_slam' not in (n.module or ''): continue
            for a in n.names:
                s='.'.join(x for x in(m,a.name) if x)
                if s in modfile: d[a.asname or a.name]=('mod',modfile[s])
                elif m in modfile or m=='': d[a.asname or a.name]=('sym',modfile.get(m,'brains/__init__.py'),a.name)
    IMP[f]=d
def sym(f,name,depth=0):
    """nom dans le fichier -> ('fn',clé)|('cls',nom)|None"""
    if f'{f}::{name}' in F: return ('fn',f'{f}::{name}')
    if name in C and C[name]['f']==f: return ('cls',name)
    i=IMP[f].get(name)
    if i and i[0]=='sym' and depth<4: return sym(i[1],i[2],depth+1)
CONV=dict(body='Body',nav='Navigator',slam='Slam',net='Net',world='World',sem='SemanticMap',zones='Zones',tracker='Tracker',planner='RoutePlanner',hand='Hand')
def ann(f,a):
    if a is None: return set()
    if isinstance(a,ast.Constant) and isinstance(a.value,str):
        try: a=ast.parse(a.value,mode='eval').body
        except SyntaxError: return set()
    if isinstance(a,ast.Name):
        s=sym(f,a.id); return {s[1]} if s and s[0]=='cls' else set()
    if isinstance(a,ast.BinOp): return ann(f,a.left)|ann(f,a.right)
    if isinstance(a,ast.Subscript):
        h=ast.unparse(a.value).lower()
        if 'optional' in h: return ann(f,a.slice)
        if 'dict' in h and isinstance(a.slice,ast.Tuple): return {'*'+x for x in ann(f,a.slice.elts[1])}
        if 'list' in h: return {'*'+x for x in ann(f,a.slice)}
    return set()
ATTR=dd(set)
for k,v in ty['attr'].items(): ATTR[k]|=set(v)
RET=dd(set)
for k,v in ty['ret'].items(): RET[k]|=set(v)
for k,x in F.items(): RET[k]|=ann(x['f'],x['node'].returns)
for c,x in C.items():
    for n in x['node'].body:
        if isinstance(n,ast.AnnAssign) and isinstance(n.target,ast.Name): ATTR[f'{c}.{n.target.id}']|=ann(x['f'],n.annotation)
def elem(s): return {x[1:] for x in s if x[0]=='*'}
def find(c,name):
    out=set()
    for d in ({c}|(sub[c] if c in ('BrainBase','AuctionBase','Pilot','Rapide','Porteur') or c in HOST else set())):
        for b in mro(d):
            if name in C[b]['m']: out.add(C[b]['m'][name]); break
    return out
class Env:
    def __init__(s,k):
        s.k=k;s.f=F[k]['f'];s.v=dd(set);s.cls=F[k]['cls'];n=F[k]['node']
        if F[k]['parent']: s.v.update({a:set(b) for a,b in env(F[k]['parent']).v.items()})
        a=n.args; al=a.posonlyargs+a.args+a.kwonlyargs
        for i,x in enumerate(al):
            s.v[x.arg]|=ann(s.f,x.annotation)
            if not i and s.cls and x.arg=='self': s.v['self']={s.cls}
            if not s.v[x.arg] and x.arg in CONV: s.v[x.arg]={CONV[x.arg]}
        p=k+'::'
        for q,t in LOC.get(k,{}).items():
            if q!='self': s.v[q]|=set(t)
        for _ in range(3):
            for m in own(n):
                if isinstance(m,ast.Assign):
                    for t in m.targets: s.bind(t,m.value)
                elif isinstance(m,ast.NamedExpr): s.bind(m.target,m.value)
                elif isinstance(m,(ast.For,ast.comprehension)): s.it(m.target,m.iter)
                elif isinstance(m,ast.AnnAssign) and isinstance(m.target,ast.Name): s.v[m.target.id]|=ann(s.f,m.annotation)
    def bind(s,t,v):
        if isinstance(t,ast.Name): s.v[t.id]|=s.t(v)
        elif isinstance(t,ast.Tuple) and isinstance(v,ast.Tuple) and len(t.elts)==len(v.elts):
            for a,b in zip(t.elts,v.elts): s.bind(a,b)
        elif isinstance(t,ast.Attribute):
            for c in s.t(t.value):
                if c in C: ATTR[f'{c}.{t.attr}']|=s.t(v)
    def it(s,t,i):
        if isinstance(i,ast.Call) and isinstance(i.func,ast.Name) and isinstance(t,ast.Tuple):
            if i.func.id=='enumerate' and i.args and len(t.elts)==2: return s.it(t.elts[1],i.args[0])
            if i.func.id=='zip' and len(t.elts)==len(i.args):
                for a,b in zip(t.elts,i.args): s.it(a,b)
                return
        if isinstance(i,ast.Call) and isinstance(i.func,ast.Attribute) and i.func.attr=='items' and isinstance(t,ast.Tuple):
            if isinstance(t.elts[1],ast.Name): s.v[t.elts[1].id]|=elem(s.t(i.func.value))
            return
        if isinstance(t,ast.Name): s.v[t.id]|=elem(s.t(i))
    def t(s,e):
        if isinstance(e,ast.Name): return set(s.v.get(e.id,()))
        if isinstance(e,ast.Attribute):
            r=set()
            for c in s.t(e.value):
                if c in C:
                    for b in {c}|set(mro(c))|sub[c]: r|=ATTR.get(f'{b}.{e.attr}',set())
                    for m in find(c,e.attr):
                        if F[m]['prop']: r|=RET[m]
            return r
        if isinstance(e,ast.Subscript): return s.t(e.value) if isinstance(e.slice,ast.Slice) else elem(s.t(e.value))
        if isinstance(e,ast.IfExp): return s.t(e.body)|s.t(e.orelse)
        if isinstance(e,ast.BoolOp): return set().union(*map(s.t,e.values))
        if isinstance(e,ast.BinOp) and isinstance(e.op,ast.Add): return {x for x in s.t(e.left)|s.t(e.right) if x[0]=='*'}
        if isinstance(e,(ast.List,ast.Tuple,ast.Set)): return {'*'+x for y in e.elts for x in s.t(y)}
        if isinstance(e,(ast.ListComp,ast.GeneratorExp,ast.SetComp)): return {'*'+x for x in s.t(e.elt)}
        if isinstance(e,ast.NamedExpr): return s.t(e.value)
        if isinstance(e,ast.Call):
            fn=e.func
            if isinstance(fn,ast.Name):
                if fn.id in('min','max','next') and e.args: return elem(s.t(e.args[0]))
                if fn.id in('list','sorted','tuple','set','reversed','deque') and e.args: return s.t(e.args[0])
                if fn.id=='getattr' and len(e.args)>1 and isinstance(e.args[1],ast.Constant):
                    return s.t(ast.Attribute(e.args[0],e.args[1].value,ast.Load()))
            if isinstance(fn,ast.Attribute):
                if fn.attr in('get','pop') and elem(s.t(fn.value)): return elem(s.t(fn.value))
                if fn.attr in('values','copy'): 
                    x=s.t(fn.value)
                    if elem(x): return x
            r=set()
            for kind,x in s.res(fn): r|={x} if kind=='cls' else RET[x]
            return r
        return set()
    def res(s,e):
        """expression appelable -> [('fn',clé)|('cls',nom)]"""
        if isinstance(e,ast.Name):
            p=s.k
            while p:
                q=f'{p}.{e.id}'
                if q in F: return [('fn',q)]
                p=F[p]['parent']
            if s.v.get(e.id): return [('fn',m) for c in s.v[e.id] if c in C for m in find(c,'__call__')]
            x=sym(s.f,e.id); return [x] if x else []
        if isinstance(e,ast.Attribute):
            if isinstance(e.value,ast.Name):
                i=IMP[s.f].get(e.value.id)
                if i and i[0]=='mod':
                    x=sym(i[1],e.attr); return [x] if x else []
                if e.value.id in C and not s.v.get(e.value.id): return [('fn',m) for m in find(e.value.id,e.attr)]
            if isinstance(e.value,ast.Call) and isinstance(e.value.func,ast.Name) and e.value.func.id=='super':
                for b in mro(s.cls)[1:]:
                    if e.attr in C[b]['m']: return [('fn',C[b]['m'][e.attr])]
                return []
            out=set()
            for c in s.t(e.value):
                if c in C:
                    out|={('fn',m) for m in find(c,e.attr)}
                    for a in ATTR.get(f'{c}.{e.attr}',()):
                        if a in C: out|={('fn',m) for m in find(a,'__call__')}
            return sorted(out)
        return []
def own(n):
    """nœuds de la fonction, sans les fonctions imbriquées (les lambdas comptent pour la fonction)"""
    st=list(ast.iter_child_nodes(n))
    while st:
        x=st.pop(0)
        if isinstance(x,(ast.FunctionDef,ast.ClassDef)): continue
        yield x; st=list(ast.iter_child_nodes(x))+st
LOC=dd(dict)
for k,v in ty['loc'].items():
    a,b=k.rsplit('::',1); LOC[a][b]=v
E_={}
def env(k):
    if k not in E_: E_[k]=None; E_[k]=Env(k)
    return E_[k]
for _ in range(3):
    E_.clear()
    for k in F: env(k)
# ---- crochets : attribut -> fonctions
HOOK=dd(set)
def refs(e,node):
    out=set()
    if isinstance(node,ast.Lambda):
        for x in ast.walk(node.body):
            if isinstance(x,ast.Call): out|={y for y in e.res(x.func) if y[0]=='fn'}
    elif isinstance(node,ast.IfExp): return refs(e,node.body)|refs(e,node.orelse)
    elif isinstance(node,(ast.Name,ast.Attribute)): out|={y for y in e.res(node) if y[0]=='fn' and not F[y[1]]['prop']}
    return {y[1] for y in out}
HL={}   # lambdas de crochet -> attribut lu
for k in F:
    e=env(k)
    for n in own(F[k]['node']):
        if isinstance(n,ast.Assign):
            for t in n.targets:
                if isinstance(t,ast.Attribute):
                    r=refs(e,n.value)
                    for c in e.t(t.value):
                        if r and c in C and (isinstance(n.value,(ast.Lambda,ast.Attribute,ast.Name))): HOOK[f'{c}.{t.attr}']|=r
E=dd(lambda: dd(set))     # (a,b)->{kind:set(lines/labels)}
by=dd(list)
for k,x in F.items():
    if x['cls'] and not x['parent']: by[x['q'].split('.')[-1]].append(k)
COMMON=set(dir(list)+dir(dict)+dir(str)+dir(set)+dir(float))|{'step','update','reset','apply','near','dist','state','get','copy','at','path','build','plan','rotation','command'}
unres=collections.Counter(); byname=set()
W=dd(lambda:dd(set)); R=dd(lambda:dd(set))
MUT={'append','extend','add','update','pop','popleft','appendleft','remove','discard','clear','insert','setdefault','fill','sort','popitem','difference_update','intersection_update'}
ALL=set()
for c in C:
    for k in C[c]['m'].values():
        for n in ast.walk(F[k]['node']):
            if isinstance(n,ast.Attribute) and isinstance(n.value,ast.Name) and n.value.id=='self' and isinstance(n.ctx,ast.Store): ALL.add((c,n.attr))
    for n in C[c]['node'].body:
        if isinstance(n,ast.AnnAssign) and isinstance(n.target,ast.Name): ALL.add((c,n.target.id))
        if isinstance(n,ast.Assign):
            for t in n.targets:
                if isinstance(t,ast.Name): ALL.add((c,t.id))
def canon(c,a):
    c=HOST.get(c,c); r=None
    for b in mro(c):
        if (b,a) in ALL: r=HOST.get(b,b)
    return f'{r or c}.{a}'
SKIPC={'Params'}
JOURNAL={'log','events','stats','timing','tsec','ms','dbg','sem_ms','time_ms','comm_ms','last_ms','tr_dbg','n_join','n_fold','n_flip','n_opt','last_u'}
fields={c:[n.target.id for n in C[c]['node'].body if isinstance(n,ast.AnnAssign) and isinstance(n.target,ast.Name)] for c in C}
HOOKR=dd(set)
for k in F:
    e=env(k)
    for n in own(F[k]['node']):
        if isinstance(n,ast.Assign) and isinstance(n.value,ast.Lambda) and isinstance(n.targets[0],ast.Attribute):
            for c in e.t(n.targets[0].value):
                for x in ast.walk(n.value.body):
                    if isinstance(x,ast.Attribute):
                        for o in e.t(x.value):
                            if o in C and o!='Params' and not find(o,x.attr): HOOKR[f'{c}.{n.targets[0].attr}'].add(canon(o,x.attr))
for k in F:
    e=env(k); nd=F[k]['node']; calls=set()
    def st(attr,kind,line):
        for c in e.t(attr.value):
            if c in C and c not in SKIPC and not find(HOST.get(c,c),attr.attr) and attr.attr not in JOURNAL:
                (W if kind=='w' else R)[canon(c,attr.attr)][k].add(line)
    def root(x):
        while isinstance(x,ast.Subscript): x=x.value
        return x
    for n in own(nd):
        if isinstance(n,ast.Call):
            calls.add(id(n.func)); fn=n.func
            if isinstance(fn,ast.Name) and fn.id=='getattr' and len(n.args)>1 and isinstance(n.args[1],ast.Constant):
                st(ast.Attribute(n.args[0],n.args[1].value,ast.Load()),'r',n.lineno)
            r=e.res(fn)
            for kind,x in r:
                if kind=='cls':
                    for m in find(x,'__init__')&set(C[x]['m'].values()) or find(x,'__init__'): E[k,m]['a'].add(n.lineno)
                    if x not in SKIPC and fields[x]:
                        names=[a for a,_ in zip(fields[x],n.args)]+[w.arg for w in n.keywords if w.arg]
                        for a in names: W[canon(x,a)][k].add(n.lineno)
                else: E[k,x]['a'].add(n.lineno)
            if not r and isinstance(fn,ast.Attribute):
                hk=set()
                for c in e.t(fn.value): hk|=HOOK.get(f'{c}.{fn.attr}',set())
                for x in hk: E[k,x]['h'].add(n.lineno)
                for c in e.t(fn.value):
                    for a in HOOKR.get(f'{c}.{fn.attr}',()): R[a][k].add(n.lineno)
                if not hk:
                    if fn.attr in MUT:
                        t=root(fn.value)
                        if isinstance(t,ast.Attribute): st(t,'w',n.lineno)
                    if not e.t(fn.value) and fn.attr in by and fn.attr not in COMMON and len(by[fn.attr])==1 and ast.unparse(fn.value) not in('np','math','os','time','cv2','ndi'):
                        E[k,by[fn.attr][0]]['a'].add(n.lineno); byname.add((k,by[fn.attr][0]))
                    elif fn.attr in by and not e.t(fn.value): unres[(k,ast.unparse(fn)[:60],n.lineno)]+=1
        if isinstance(n,ast.AnnAssign) and n.value and isinstance(n.target,ast.Attribute): st(n.target,'w',n.lineno)
        if isinstance(n,(ast.Assign,ast.AugAssign,ast.Delete)):
            for t in (n.targets if not isinstance(n,ast.AugAssign) else [n.target]):
                for t in (t.elts if isinstance(t,(ast.Tuple,ast.List)) else [t]):
                    u=root(t)
                    if isinstance(u,ast.Attribute):
                        st(u,'w',n.lineno)
                        for c in e.t(u.value):
                            if c in C:
                                for m in find(c,u.attr+'.setter'): E[k,m]['a'].add(n.lineno)
        if isinstance(n,ast.Attribute):
            if isinstance(n.ctx,ast.Load):
                st(n,'r',n.lineno)
                r=e.res(n)
                if id(n) not in calls:
                    for kind,x in r:
                        if kind=='fn': E[k,x]['a' if F[x]['prop'] else 'h'].add(n.lineno)
        elif isinstance(n,ast.Name) and isinstance(n.ctx,ast.Load) and id(n) not in calls:
            for kind,x in e.res(n):
                if kind=='fn' and not (e.v.get(n.id)) : E[k,x]['h'].add(n.lineno)
        # variable locale contenant un crochet : h = getattr(self.brain,"on_item"); h(...)
        if isinstance(n,ast.Assign) and isinstance(n.value,ast.Call) and ast.unparse(n.value.func)=='getattr' and len(n.value.args)>1 and isinstance(n.value.args[1],ast.Constant):
            for c in e.t(n.value.args[0]):
                if c in C:
                    for x in find(c,n.value.args[1].value): E[k,x]['a'].add(n.lineno)
        # boucle « for step in (self.a, self.b) »
# ---- appels observés
seen=collections.Counter(); called=collections.Counter(); games=[]
def norm(p): 
    k=p[0].replace('\\','/')+'::'+p[1]
    return re.sub(r'\.<(lambda|listcomp|genexpr|dictcomp|setcomp)>.*','',k)
for p in sorted(glob.glob(TR+'/g*.json')):
    games.append(os.path.basename(p)[:-5])
    for a,b,n in json.load(open(p)):
        if b[1].startswith('<'): continue
        lam='<lambda>' in b[1]; la=bool(a) and '<lambda>' in a[1]; b=norm(b)
        if b not in F: continue
        if lam: continue
        called[b]+=n
        if a and la and b.split('.')[-1]=='comm_in': seen['net.py::Net.dispatch',b]+=n   # abonnés passés par une lambda (_wire_net)
        elif a and not la:
            a=norm(a)
            if a in F and a!=b: seen[a,b]+=n
stat={p for p in E if 'a' in E[p] or 'h' in E[p]}
miss=[p for p in seen if p not in stat]
json.dump(dict(F={k:dict(f=x['f'],q=x['q'],cls=x['cls'],parent=x['parent'],prop=x['prop'],l=x['node'].lineno,e=x['node'].end_lineno,doc=ast.get_docstring(x['node']) or '',sig=ast.unparse(x['node'].args)) for k,x in F.items()},
  E=[[a,b,{t:sorted(v) for t,v in d.items()}] for (a,b),d in E.items() if a!=b],
  W={a:{k:sorted(v) for k,v in d.items()} for a,d in W.items()},R={a:{k:sorted(v) for k,v in d.items()} for a,d in R.items()},
  seen=[[a,b,n] for (a,b),n in seen.items()],called=called,byname=sorted(byname),games=games),open(OUT,'w'))
if __name__=='__main__':
    print(len(F),'fonctions',len(stat),'liens statiques',len(byname),'par nom',len(seen),'observés; observés sans statique:',len(miss))
    for a,b in miss[:70]: print('  MISS',a,'->',b)
    print('non résolus',len(unres)); 
    for u in list(unres)[:60]: print('  UNRES',u)
    print('états',len(W),len(R)); print('hooks',{k:sorted(v) for k,v in HOOK.items()})
