"""Évalue l'état de vie (cv) des pistes de drones contre la vérité : épaves vs vivants."""
import json, sys, math, collections
def rd(p):
    out=[]
    for l in open(p):
        try: out.append(json.loads(l))
        except Exception: break
    return out
for path in sys.argv[1:]:
    S=[s for s in rd(path) if 't' in s]
    dead_t={}
    for s in S:
        for d in s['dr']:
            if d[4] and d[0] not in dead_t: dead_t[d[0]]=s['t']
    first=collections.defaultdict(dict)  # dead id -> {'glisse':t,'o15':t,'o40':t}
    alive_ep=collections.defaultdict(set)  # kind -> set((obs, true id, t//50))
    alive_rows=collections.Counter()
    for s in S:
        t=s['t']; tr={d[0]:d for d in s['dr']}
        for o,a in s.get('ag',{}).items():
            o=int(o)
            for x,y,etat,obs,gl,qui in a.get('cv',[]):
                best=None
                for k,d in tr.items():
                    if k==o: continue
                    dd=math.hypot(d[1]-x,d[2]-y)
                    if dd<35 and (best is None or dd<best[1]): best=(k,dd)
                if best is None: continue
                k=best[0]; dead=tr[k][4]
                if dead:
                    f=first[k]
                    if gl and 'glisse' not in f: f['glisse']=(t,o)
                    if etat=='arrêt' and obs>=15 and 'o15' not in f: f['o15']=(t,o)
                    if etat=='arrêt' and obs>=40 and 'o40' not in f: f['o40']=(t,o)
                else:
                    alive_rows['total']+=1
                    if gl: alive_rows['glisse']+=1; alive_ep['glisse'].add((o,k,t//50))
                    if etat=='arrêt' and obs>=15: alive_rows['o15']+=1; alive_ep['o15'].add((o,k,t//50))
                    if etat=='arrêt' and obs>=40: alive_rows['o40']+=1; alive_ep['o40'].add((o,k,t//50))
    print(path.split('/')[-1], 'morts', dead_t)
    for k,td in sorted(dead_t.items(), key=lambda x:x[1]):
        f=first.get(k,{})
        print('  D%d mort %d : glissade vue %s | arrêt sans preuve 15 pas %s | 40 pas %s'%(k,td,
              f.get('glisse') and (f['glisse'][0]-td, 'par D%d'%f['glisse'][1]),
              f.get('o15') and (f['o15'][0]-td,'par D%d'%f['o15'][1]), f.get('o40') and (f['o40'][0]-td,'par D%d'%f['o40'][1])))
    print('  vivants : lignes', alive_rows['total'], '| glissade', alive_rows['glisse'], 'épisodes', len(alive_ep['glisse']),
          '| arrêt sans preuve >=15', alive_rows['o15'], 'épisodes', len(alive_ep['o15']), '| >=40', alive_rows['o40'], 'épisodes', len(alive_ep['o40']))
