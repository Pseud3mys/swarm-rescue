import json,sys,collections,re
import os;ICI=os.path.dirname(os.path.abspath(__file__));sys.path.insert(0,ICI)
from desc import *
OVER={'body.py::Body.act':'Décide et agit : secours, zones, binôme, main, route, cerveau, conduite, dans cet ordre','body.py::Body.step':'Un pas complet : percevoir puis agir','drone.py::SlamDrone.control':D['drone.py::SlamDrone.control']}
import subprocess
REV=subprocess.run(['git','-C',sys.argv[2],'log','-1','--format=%h','--','.'],capture_output=True,text=True,check=True).stdout.strip()   # dernier commit de l'agent
g=json.load(open(sys.argv[1]));F=g['F'];S=sys.argv[2]
def sub(k):
    x=F[k]; r=x['parent'] or k
    while F[r]['parent']: r=F[r]['parent']
    return O.get(r) or F2S[x['f']]
bad=[k for k in O if k not in F]; assert not bad,bad
bad=[k for k in D if k not in F]; assert not bad,bad
def first(d):
    d=re.sub(r'\s+',' ',d).strip()
    m=re.match(r'(.{25,}?[.;])(\s|$)',d)
    d=(m.group(1) if m else d).rstrip(' ;.')
    return (d if len(d)<230 else d[:225].rsplit(' ',1)[0]+' …')
mine=set();N=[];K=list(F)
for k in K:
    x=F[k];d=x['doc']
    if d.startswith('->'):
        m=re.match(r'->\s*(\(.*?\)|\[.*?\]|[^.;:]*)[.;:]?\s*(.*)',re.sub(r'\s+',' ',d)); d=m.group(2) if len(m.group(2))>20 else 'Renvoie '+d[2:].strip()
    d=first(d); d=d[:1].upper()+d[1:]
    if d.startswith('('): d='Renvoie '+d
    if k in OVER: d=OVER[k];mine.add(k)
    if not d and k in D: d=D[k];mine.add(k)
    if not d:
        n=x['q'].split('.')[-1]
        if n=='__init__': d='Prépare '+x['cls']+' : état de départ.';mine.add(k)
        elif n in('_wrap','wrap'): d='Ramène un angle entre −π et π.';mine.add(k)
        elif n=='_lap': d='Mesure le temps d’une étape.';mine.add(k)
        else:
            t=open(f"{S}/{x['f']}").read().split('\n')[x['l']-1]
            if '#' in t: d=t.split('#',1)[1].strip()
    N.append(dict(k=k,s=sub(k),d=d.rstrip('.')))
print('sans description',[n['k'] for n in N if not n['d']])
ix={k:i for i,k in enumerate(K)}
seen={(a,b):n for a,b,n in g['seen']}
E={}   # (a,b,type) -> [étiquettes, vu]
for a,b,d in g['E']:
    if 'a' in d: E[a,b,'a']=[d['a'],seen.get((a,b),0)]
    elif 'h' in d: E[a,b,'h']=[d['h'],seen.get((a,b),0)]
for (a,b),n in seen.items():
    if (a,b,'a') not in E and (a,b,'h') not in E: E[a,b,'h']=[[],n]
init=lambda k:F[k]['q'].endswith('__init__')
P=collections.defaultdict(set)
for at,w in g['W'].items():
    for x in w:
        for y in g['R'].get(at,{}):
            if at.split('.')[0] in('Item','Packet','Beacon') and F[y]['f']!='net.py': continue   # reçu d'un autre drone : flux radio
            if x!=y and not init(x) and not init(y): P[x,y].add(at)
for (a,b),v in P.items(): E[a,b,'d']=[sorted(v),0]
R=collections.defaultdict(list)
for ch,nom,src,dst in RADIO:
    for a in src:
        for b in dst:
            assert a in F and b in F,(a,b); R[a,b].append(f'{ch} : {nom}')
for (a,b),v in R.items(): E[a,b,'r']=[v,0]
agg=collections.defaultdict(collections.Counter)
for (a,b,t) in E: 
    sa,sb=sub(a),sub(b)
    if sa!=sb: agg[sa,sb][t]+=1
if __name__=='__main__':
    c=collections.Counter(t for *_,t in E);print(c,len(N),collections.Counter(n['s'] for n in N))
    for p,v in sorted(agg.items(),key=lambda z:-sum(z[1].values())): print(p[0],'->',p[1],dict(v),end=' | ')
    from layout import *
    label=[F[k]['q']+(' (écrire)' if k.endswith('.setter') else '') for k in K]
    inn=collections.defaultdict(set)
    for (a,b,t) in E:
        if t in 'ah' and sub(a)==sub(b): inn[sub(a)].add((ix[a],ix[b]))
    T={s[0]:territory([ix[k] for k in K if sub(k)==s[0]],sorted(inn[s[0]]),label) for s in SS}
    print({s:(round(v[1]),round(v[2])) for s,v in T.items()})
    COLS=[[['boucle'],['loc'],['corps'],['radio','monde'],['mur']],[['carte'],['sem'],['zones'],['cerveau']],[['route'],['conduite'],['main'],['base','pair'],['front','trafic','banc']]]
    PAD=26;HEAD=84;GAP=80;pos={};bx={};X=0
    for col in COLS:
        y=0;cw=0
        for r in col:
            x=X;h=max(T[s][2] for s in r)+HEAD+2*PAD
            for s in r:
                o,w,hh=T[s];w=max(w,330);bx[s]=[round(x),round(y),round(w+2*PAD),round(h)]
                for n,(p,q) in o.items(): pos[n]=(round(x+PAD+p,1),round(y+PAD+HEAD+q,1))
                x+=w+2*PAD+GAP
            cw=max(cw,x-X-GAP);y+=h+GAP
        X+=cw+GAP*1.6
    # ---- vue d'ensemble : ce qui circule, chaque flèche appuyée sur des liens relevés (dans un sens ou l'autre)
    FL=[('loc','carte','scans recalés'),('loc','corps','pose, mesures'),('loc','radio','sous-cartes','r2'),('carte','route','murs, portes'),('carte','sem','murs'),('carte','zones','passages de drones'),
     ('corps','monde','blessés vus'),('corps','main','blessé visé'),('corps','zones','drones vus'),('sem','zones','cellules de zone'),('sem','radio','passages, zones','r2'),
     ('zones','route','zones à éviter'),('zones','monde','soupçons'),('monde','radio','blessés, épaves…','r2'),('monde','cerveau','blessés connus'),
     ('route','front','carte de route'),('front','cerveau','cibles à explorer'),('cerveau','radio','offres','r2'),('cerveau','route','but'),('cerveau','main','prendre, livrer'),('cerveau','base','rentrer'),
     ('route','conduite','chemin'),('trafic','conduite','vitesse corrigée'),('main','conduite','allure de portage'),('mur','main','poste au mur'),('pair','main','relais du blessé'),
     ('base','radio','places, routes','r2'),('pair','radio','porteur, aide','r2')]
    ex={s[0]:s for s in SS}
    CHK=[]
    for f in FL:
        a,b=f[:2];n=sum(agg[a,b].values())+sum(agg[b,a].values());CHK.append((a,b,n)); assert n,(a,b)
    n2=collections.Counter(n['s'] for n in N)
    BW,BH=206,104;DX,DY=338,170
    AT=dict(loc=(0,0),carte=(1,0),sem=(2,0),corps=(0,1),zones=(2,1),route=(3,1),monde=(1,2),cerveau=(2,2),front=(3,2),base=(0,3),mur=(1,3),main=(2,3),conduite=(3,3),radio=(0,4),pair=(2,4),trafic=(3,4))
    LOCF=[f for f in FL if len(f)==3]
    src='digraph{splines=true;esep="+9";sep="+12";node[shape=box,fixedsize=true,width=%.3f,height=%.3f];'%(BW/72,BH/72)
    for s,(x,y) in AT.items(): src+=f'{s}[pos="{x*DX},{-y*DY}!"];'
    for q,f in enumerate(LOCF): src+=f'{f[0]}->{f[1]}[id="{q}"];'
    r=subprocess.run(['neato','-n2','-Tjson'],input=src+'}',capture_output=True,text=True,check=True); j=json.loads(r.stdout)
    fy=lambda p:[round(float(p[0]),1),round(-float(p[1]),1)]
    P0=next(o for o in j['objects'] if o['name']=='loc')['pos'].split(','); ox,oy=float(P0[0]),float(P0[1])
    fy=lambda p:[round(float(p[0])-ox,1),round(oy-float(p[1]),1)]
    ov=dict(x=-BW/2,y=-BH/2,w=3*DX+BW+44,h=4*DY+BH,n={o['name']:fy(o['pos'].split(',')) for o in j['objects']},e=[],radio={f[0]:f[2] for f in FL if len(f)>3})
    def bez(P,t):
        n=(len(P)-1)//3;u=min(int(t*n),n-1);v=t*n-u;p=P[3*u:3*u+4]
        return [sum(c*q[d] for c,q in zip(((1-v)**3,3*v*(1-v)**2,3*v*v*(1-v),v**3),p)) for d in(0,1)]
    LB=[];boxes=[(x,y,BW/2,BH/2) for x,y in ov['n'].values()];PE=[]
    for e in j['edges']:
        f=LOCF[int(e['id'])];pts=[];end=None
        for q in e['pos'].split():
            if q[0]=='e': end=fy(q[2:].split(','))
            else: pts.append(fy(q.split(',')))
        PE.append((f,pts,end,[bez(pts,z/40) for z in range(1,40)]))
    for f,pts,end,_ in sorted(PE,key=lambda p:len(p[1])):
        best=None
        for t in [.5,.45,.55,.4,.6,.35,.65,.3,.7,.25,.75,.2,.8]:
            for dy in (0,-14,14):
                x,y0=bez(pts,t);y1=y0+dy;w=len(f[2])*4+5
                over=sum(max(0,w+c-abs(x-a))*max(0,14+h-abs(y1-b)) for a,b,c,h in boxes+LB)
                near=sum(1 for g in PE if g[0]!=f for q in g[3] if abs(q[0]-x)<w and abs(q[1]-y1)<11)
                sc=over+near*60+abs(t-.5)*40+abs(dy)*4
                if best is None or sc<best[0]: best=(sc,x,y1,w)
        LB.append((best[1],best[2],best[3],10))
        ov['e'].append(dict(a=f[0],b=f[1],t=f[2],p=pts,end=end,l=[round(best[1],1),round(best[2],1)]))
    STEP=[('perçoit','slam.py::Slam.step'),('lit et répond à la radio','body.py::Body._radio_in'),('surveille les zones','body.py::Body._watch_zones'),('écarte les blessés fantômes','body.py::Body._ghosts'),('aide un porteur','pair.py::Pair.help_step'),('porte','body.py::Body._hand_step'),('refait la route','base.py::Navigator.replan'),('décide','brains/enchere.py::EnchereBrain.decide'),('laisse passer','body.py::Body._yield_check'),('conduit','base.py::Navigator._command_pilots')]
    # ---- sortie
    ED=[]
    for (a,b,t),(v,n) in E.items(): ED.append([ix[a],ix[b],t,v,n])
    si={s[0]:i for i,s in enumerate(SS)}
    called={**g['called'],**{k:-1 for k in K if k.endswith('.setter')}}   # -1 : relevé confondu avec la lecture
    data=dict(rev=REV,S=[dict(id=s[0],nom=s[1],bande=s[2],but=s[3],box=bx[s[0]],n=n2[s[0]],f=sorted({F[k]['f'] for k in K if sub(k)==s[0]})) for s in SS],
      N=[[label[i],si[n['s']],n['d'],F[n['k']]['f'],F[n['k']]['l'],F[n['k']]['e'],F[n['k']]['sig'][:260],*pos[i],called.get(n['k'],0),int(n['k'] in mine),round(W(label[i]))] for i,n in enumerate(N)],
      E=ED,ov=ov,step=[[t,ix[k]] for t,k in STEP],games=g['games'])
    json.dump(data,open(ICI+'/data.json','w'),ensure_ascii=False,separators=(',',':'))
    json.dump(dict(revision=REV,sous_systemes=[dict(id=s[0],nom=s[1],but=s[3]) for s in SS],
      fonctions=[dict(id=n['k'],sous_systeme=n['s'],role=n['d'],role_ecrit_par='agent' if n['k'] in mine else 'code',ligne=F[n['k']]['l'],executions_observees=called.get(n['k'],0)) for n in N],
      liens=[dict(de=a,vers=b,flux={'a':'appel','h':'rappel','d':'donnée','r':'radio'}[t],detail=v if t in 'dr' else ['ligne %d'%x for x in v],executions_observees=n) for (a,b,t),(v,n) in E.items()]),open(ICI+'/../graphe_fonctions.json','w'),ensure_ascii=False,indent=1)
    print(ov['w'],ov['h'],len(json.dumps(data)))
