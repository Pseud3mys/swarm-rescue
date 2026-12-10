"""Une décision de groupe radio (horizon glissant : seul ce qui commence maintenant est exécuté). Même enchaînement pour
toutes les versions (reglages.VERSIONS) ; une version ne fait qu'activer ou non certaines étapes.

  0. navettes et messagers revenus (rencontre faite ou manquée)
  1. prédiction des absents (leur règle rejouée : trajectoires, ce qu'ils verront)         si pred, nav ou tb
  2. transport : ordonnancement des blessés connus ; avec tb, chemin critique, absents comme porteurs futurs et
     engagements (seul le groupe responsable d'un blessé laissé peut le confier)
  3. exploration : frontières réparties (hongrois) ; coût en px (profondeur d'abord, bonus par case) ou, avec info, en
     pas (trajet - inconnu à portée que personne n'aura vu avant mon arrivée / vitesse de découverte) ; avec pred=1,
     sans celles qu'un absent aura vues
  4. mise à jour (nav) : des drones restés libres vont rejoindre les absents qui ignorent un blessé ou vont vers une zone
     déjà explorée (rencontre au plus tôt avec leur trajectoire prédite) ; avec pred, les autres drones libres vont
     rejoindre les absents dont on a les plus vieilles nouvelles (échange de cartes)
  5. position : suiveurs derrière les explorateurs les plus prometteurs (suiv), puis postes sur les chemins vers la base
  6. le reste rentre à la base
"""
from __future__ import annotations

from . import navette, prediction, salles
from .exploration import explorer, postes, suiveurs
from .monde import dist
from .relais import libres_a_la_base, relais
from .transport import transport


def decide(P, g):
    p = P.p
    if p.get("nav") or p.get("tb"):
        navette.revenues(P, g)
    pred = prediction.predire(P, g) if (p.get("pred") or p.get("nav") or p.get("tb")) else None
    if p.get("salles"):                                 # V10 : salles fermées, relais, retour par le coût global
        salles.decider(P, g, pred)
    elif p.get("rt"):                                   # relais topologique (V9) : exploration d'abord, relais aux croisements
        relais(P, g, pred)
    else:
        transport(P, g, pred)
    rest, _ = explorer(P, g, pred[0] if pred is not None and (p.get("pred") or p.get("info")) else None)
    if p.get("salles"):                                 # V10 : où chacun explore (le relais revient à celui qui en sort)
        lab = salles.salles(P.ar)["lab"]
        for i in g:
            if P.st[i] == "EXPLORE":
                P.salle_explo[i] = int(lab[P.tgt[i]])
    if p.get("rt") and p.get("rlib") and rest:          # V9b : les drones sans frontière ramènent les blessés qui attendent
        rest = libres_a_la_base(P, g, rest)
    if p.get("nav"):
        while rest:                                     # plusieurs mises à jour possibles, une par absent
            n = len(rest)
            rest = navette.lancer(P, g, rest, pred)
            if len(rest) == n:
                break
    st, tgt, pos = P.st, P.tgt, P.pos
    if p.get("suiv"):
        for i, c in suiveurs(P, g, rest):
            st[i], tgt[i], P.q_of[i] = "RELAY", c, None
            rest.remove(i)
    if p.get("nav") and p.get("pred"):                  # frontières couvertes par des absents : aller les rejoindre
        rest = navette.rejoindre(P, g, rest, pred)
    pl = postes(P, g, rest)
    while pl and rest:
        c, i = min(((c, i) for c in pl for i in rest), key=lambda x: dist(P.ar, pos[x[1]], x[0]))
        pl.remove(c)
        rest.remove(i)
        st[i], tgt[i], P.q_of[i] = "RELAY", c, None
    for i in rest:
        st[i], tgt[i], P.q_of[i] = "IDLE", P.starts[i], None
    for i in g:
        for j in g:
            P.last[i][j] = (P.t, pos[j], st[j], tgt[j], P.q_of[j])
