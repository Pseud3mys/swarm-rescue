import json,sys,math
for p in sys.argv[1:]:
    seen=set(); out=[]
    for l in open(p):
        try: s=json.loads(l)
        except: break
        if 't' not in s: continue
        tr={d[0]:d for d in s['dr']}
        for o,a in s.get('ag',{}).items():
            for z in a.get('zl',[]) if isinstance(a.get('zl'),list) else []:
                if 'confirm' in str(z) and (z[0],o) not in seen:
                    seen.add((z[0],o)); q=z[2]
                    b=min((math.hypot(d[1]-q[0],d[2]-q[1]),k,d[4]) for k,d in tr.items())
                    out.append(f"{z[0]} D{o} {q} -> D{b[1]} {b[0]:.0f}px mort={b[2]}")
    print(p); print("  "+"\n  ".join(out[:10]))
