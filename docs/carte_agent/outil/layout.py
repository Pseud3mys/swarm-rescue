import subprocess,collections,json
def dot(src,eng='dot'):
    return json.loads(subprocess.run([eng,'-Tjson'],input=src,capture_output=True,text=True,check=True).stdout)
W=lambda s:len(s)*7.0+18
H=24
def comp_layout(nodes,edges,label):
    """un composant : dot de gauche à droite ; -> {n:(x,y)}, w, h (coin haut gauche = 0,0 ; x,y = centre)"""
    s='digraph{rankdir=LR;ranksep=0.55;nodesep=0.11;node[shape=box,fixedsize=true];'
    for n in nodes: s+=f'n{n}[width={W(label[n])/72:.3f},height={H/72:.3f}];'
    for a,b in edges: s+=f'n{a}->n{b};'
    j=dot(s+'}'); bb=[float(v) for v in j['bb'].split(',')]
    p={int(o['name'][1:]):[float(v) for v in o['pos'].split(',')] for o in j['objects']}
    return {n:(x-bb[0],bb[3]-y) for n,(x,y) in p.items()},bb[2]-bb[0],bb[3]-bb[1]
def shelf(items,width,gap):
    """[(w,h,id)] -> {id:(x,y)},w,h ; range par rangées"""
    pos={};x=y=rh=mw=0
    for w,h,i in items:
        if x and x+w>width: x=0;y+=rh+gap;rh=0
        pos[i]=(x,y);x+=w+gap;rh=max(rh,h);mw=max(mw,x-gap)
    return pos,mw,y+rh
def territory(nodes,edges,label):
    par={n:n for n in nodes}
    def f(a):
        while par[a]!=a: a=par[a]
        return a
    for a,b in edges: par[f(a)]=f(b)
    C=collections.defaultdict(list)
    for n in nodes: C[f(n)].append(n)
    comps=[c for c in C.values() if len(c)>1]; alone=[c[0] for c in C.values() if len(c)==1]
    L=[]
    for i,c in enumerate(comps):
        s=set(c); L.append(comp_layout(c,[e for e in edges if e[0] in s and e[1] in s],label))
    order=sorted(range(len(L)),key=lambda i:-L[i][2])
    area=sum((l[1]+30)*(l[2]+30) for l in L)+sum((W(label[n])+14)*34 for n in alone)
    width=max([l[1] for l in L]+[260,(area*1.7)**.5])
    P,w,h=shelf([(L[i][1],L[i][2],i) for i in order],width,34)
    out={}
    for i,(x,y) in P.items():
        for n,(a,b) in L[i][0].items(): out[n]=(x+a,y+b)
    if alone:
        P,w2,h2=shelf([(W(label[n]),H,n) for n in sorted(alone,key=lambda n:label[n])],max(w,width),10)
        y0=h+(34 if L else 0)
        for n,(x,y) in P.items(): out[n]=(x+W(label[n])/2,y0+y+H/2)
        w=max(w,w2);h=y0+h2
    return out,w,h
