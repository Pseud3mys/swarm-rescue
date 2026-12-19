import json,sys,math
p,who,t0,t1,ev=sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5])
for l in open(p):
    try: s=json.loads(l)
    except: break
    t=s.get('t')
    if t is None or t<t0 or t>t1 or t%ev: continue
    tr={d[0]:d for d in s['dr']}; me=tr[int(who)]
    a=s['ag'].get(who)
    if a is None: print(t,'(mort)'); continue
    dead=[(k,round(d[1]),round(d[2])) for k,d in tr.items() if d[4]]
    cv=[(round(x),round(y),e[0],o,int(g)) for x,y,e,o,g,q in a.get('cv',[]) if e!='vivant']
    print(t,'pos',round(me[1]),round(me[2]),'k',a.get('k'),a.get('h'),'| zd',[(round(x),round(y),int(c)) for x,y,r,c in a.get('zd',[])],'| cv',cv,'| morts',dead)
