"""Sensibilité : oranges posés sur des vivants (nombre, durée), pas en témoin, morts, rouges vrais/faux."""
import json,sys,math,collections
for p in sys.argv[1:]:
    tem=collections.Counter(); orange_live=collections.Counter(); orange_dead=collections.Counter(); red_false=set(); red_true=set()
    ep=collections.defaultdict(list)
    for l in open(p):
        try: s=json.loads(l)
        except: break
        if 't' not in s: continue
        t=s['t']; tr={d[0]:d for d in s['dr']}
        for o,a in s['ag'].items():
            if a.get('k')=='temoin': tem[o]+=1
            for w in a.get('zw',[]):
                b=min((math.hypot(d[1]-w[0],d[2]-w[1]),k,d[4]) for k,d in tr.items())
                key=(o,b[1])
                if w[4]:
                    (red_true if (b[0]<40 and b[2]) else red_false).add((o,round(w[0]/30),round(w[1]/30)))
                elif w[3]:
                    if b[0]<40 and not b[2]:
                        orange_live[o]+=1; ep[key].append(t)
                    else: orange_dead[o]+=1
    eps=[]
    for k,ts in ep.items():
        st=ts[0]; pv=ts[0]
        for x in ts[1:]+[10**9]:
            if x-pv>5: eps.append(pv-st+1); st=x
            pv=x
    eps.sort()
    print(p)
    print("  pas-drone en témoin", sum(tem.values()), dict(tem))
    print("  orange sur vivant : pas", sum(orange_live.values()), "épisodes", len(eps), "durées max", eps[-5:])
    print("  orange sur épave/vide : pas", sum(orange_dead.values()))
    print("  rouges (drone,case) vrais", len(red_true), "faux", len(red_false), sorted(red_false)[:5])
