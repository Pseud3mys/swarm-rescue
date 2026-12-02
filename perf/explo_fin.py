"""Explorations de fin de partie et reprises de zones, d'après la boîte noire et le journal (record_debug --bb).

    python perf/explo_fin.py "debug_export/<dossier>/bb_*.npz"

Par partie : départs en exploration ; dont vers un endroit (moins de 60 px) déjà visé par un autre drone hors du réseau radio du
preneur (vraies positions, 250 px) ; distance parcourue en exploration ; pas de la dernière exploration ; drone-pas
d'exploration après le dernier sauvetage (départs de fin de partie).
"""
import numpy as np,json,sys,glob,os
for f in sorted(glob.glob(sys.argv[1])):
    L=json.load(open(f.replace('bb_','log_').replace('.npz','.json'))); s=L['summary']; z=np.load(f)
    t=z['t'].reshape(-1,10)[:,0].astype(int); G=lambda k:z[k].reshape(-1,10); X,Y,C,TX,TY=map(G,('true_x','true_y','comm','tgt_x','tgt_y'))
    ex=np.array([str(v)=='EXPLORE' for v in z['kind__vocab']])[G('kind')]&(G('kind')>=0)
    def linked(r,a,b):
        P=[i for i in range(10) if np.isfinite(X[r,i]) and C[r,i]>0]; seen={a};st=[a]
        while st:
            u=st.pop()
            for v in P:
                if u in P and v not in seen and np.hypot(X[r,u]-X[r,v],Y[r,u]-Y[r,v])<250: seen.add(v);st.append(v)
        return b in seen
    take=hors=0
    for r in range(1,len(t)):
        for i in range(10):
            if ex[r,i] and not ex[r-1,i]:      # nouveau départ en exploration
                take+=1
                h=[j for j in range(10) if j!=i and ex[r-1,j] and np.hypot(TX[r-1,j]-TX[r,i],TY[r-1,j]-TY[r,i])<60 and not linked(r-1,i,j)]
                hors+=bool(h)
    last=s['rescues'][-1] if s['rescues'] else 0
    Xn=np.nan_to_num(X);Yn=np.nan_to_num(Y); dist=np.hypot(np.diff(Xn,axis=0),np.diff(Yn,axis=0)); exd=(dist*ex[1:]).sum()
    # première et dernière exploration
    e=np.flatnonzero(ex.any(1)); late=ex[t>last]
    print(os.path.basename(f)[3:-4],'score',s['score']['final'],'sauves %d/%d'%(s['rescued'],s['total']),'dernier',last,'pas',s['steps'],'explo',s['explo'],'morts',s['dead'],'pv',int(sum(h[2] for h in L['hits'])),'| departs EXPLORE',take,'dont zone deja visee par un drone hors reseau',hors,'| px en exploration %d'%exd,'| derniere explo t=%d'%(t[e[-1]] if len(e) else 0),'drone-pas apres dernier sauvetage',int(late.sum()))
