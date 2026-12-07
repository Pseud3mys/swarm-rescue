"""Réglages du modèle réel (les mêmes sur toutes les cartes). Distances en px, durées en pas.

Transport
  opp     pénalité d'un explorateur qui prend un blessé : opp x (trajet base -> sa zone) / vitesse d'exploration
  wm      poids du sauvetage moyen à côté du dernier, dans l'ordonnancement
  keep    garde de la tâche en cours (px) : pas de changement pour un rien
Exploration
  dfs     surcoût par px de remontée vers la base (profondeur d'abord)
  gs      bonus par case de frontière (30 au plus)          sp      frontières fusionnées à moins de sp px
  conf    bonus d'un rond vu au lidar à aller confirmer     xc      coût de ne pas explorer (1e9 : toujours explorer)
  lost, hold    frontière à moins de lost px de la cible d'un explorateur perdu de vue depuis moins de hold pas : ignorée
  own, oback, ohold, omarg   prise de branche (essai du 2026-12-04, moins bon : own=0)
Postes
  link    bonus d'un poste qui prolonge la radio            pmin    gain minimal pour quitter la base
Prédiction des coéquipiers hors contact (prediction.py)
  pred    0 ; 1 : je laisse une frontière qu'un absent aura vue avant mon arrivée (moins bon : drones sans tâche) ;
          2 : les frontières sont prises au bord de ma carte + ce que les absents auront vu (redirection) ; ph : horizon (pas) depuis le dernier contact ; pq : part des cases inconnues d'une frontière que les
          autres doivent voir avant mon arrivée pour que je la laisse
Temps par blessé (tb=1, transport.py) : l'ordonnancement compare la fin des blessés connus à celle des blessés PAS ENCORE
trouvés (chemin critique), au lieu de la pénalité opp :
  fin des inconnus = maintenant + cases inconnues / (r x explorateurs) + retour depuis les zones lointaines (quantile lq
                     des distances à la base des cases inconnues) ; r = cases découvertes par pas d'exploration, mesuré
                     pendant la partie (a priori r0, poids rw pas)
  un explorateur pris pour un transport repousse cette fin de (sa mission + retour à sa zone) / explorateurs
  abs     absents (machines « absentes ») : 0 = libres quand un drone du groupe aurait rejoint la base ; 1 = au contact
          naturel prévu sur leur trajectoire prédite, ou plus tôt par un MESSAGER (son détour compte s'il explorait)
  msg     1 : messager possible (abs=1) ; 0 : seulement le contact naturel prévu
  eng     engagement : un blessé laissé appartient au groupe qui l'a confié ; un autre groupe ne peut pas le relancer
  info    1 : frontière notée en pas = trajet / v0 - (cases inconnues praticables à portée de lidar que personne
          n'aura vues avant mon arrivée, d'après la prédiction) / r ; remplace le bonus par case (gs)
  loin    loin d'abord : une frontière coûte loin x (sa distance à la base) px de moins (un blessé lointain trouvé
          tard coûte un long retour ; un blessé proche trouvé tard, peu)
  poche   1 : finir la pièce. Calcul d'ombre sur la carte du groupe (murs connus = bords des cases vues) ; une frontière
          dont l'inconnu d'un seul tenant fait au plus pmax cases (coin de pièce) coûte pb px de moins au drone à moins de
          prange px : il la finit avant de partir. Si la poche s'ouvre, son morceau grandit et la règle s'éteint.
  fmin    > 0 : une frontière de 1 ou 2 cases compte si elle ouvre sur au moins fmin cases d'inconnu d'un seul tenant
          (0 : seulement quand il n'y a plus de frontière d'au moins 3 cases, l'ancienne règle)
  lpt     1 : un porteur fait ses blessés des plus lointains aux plus proches (0 : les plus proches d'abord)
  relais  1 : un explorateur qui porte un blessé le dépose et le confie au premier drone libre à portée radio
  carte_parfaite  contrôle : les cartes (pas les blessés) sont partagées par tous à chaque pas, quelle que soit la radio
Position (exploration.suiveurs)
  suiv    un drone libre se place à recul px derrière l'explorateur qui a le plus d'inconnu devant lui (branche d'au
          moins smin cases) : il porte ce que l'explorateur trouve
Navette (navette.py)
  nav     0 / 1 ; ww : valeur d'un blessé orphelin porté à un drone qui peut le prendre (pas) ; wc : poids du trajet
          inutile évité (vers un faux front) ; nmin : gain net minimal ; nmax : navettes en route à la fois ;
          nwait : attente au point de rencontre au-delà du passage prévu
"""
import json
import os

MAPS = ["MapMedium02+zones", "MapFinal_2025_26_01", "MapFinal_2025_26_02+zones", "MapFinal_2025_26_03"]
P0 = dict(opp=1.0, wm=0.5, keep=60.0, dfs=1.0, gs=4.0, sp=100.0, conf=300.0, xc=1e9, lost=0.0, hold=400.0,
          link=150.0, pmin=150.0, own=0, oback=250.0, ohold=600.0, omarg=200.0,
          pred=0, ph=800.0, pq=0.8,
          nav=0, ww=600.0, wc=1.0, nmin=100.0, nmax=2, nwait=150.0,
          tb=0, r0=10.0, rw=50.0, lq=0.8, abs=0, msg=1, eng=0, suiv=0, smin=60, recul=150.0, info=0, relais=0, carte_parfaite=0, loin=0.0, lpt=0,
          poche=0, pmax=250, prange=400.0, pb=800.0, fmin=0)
# Versions : chacune est un modèle complet (mêmes étapes, decision.py), chaque version ajoute un principe à la précédente.
VERSIONS = {
    "V0": dict(),                                           # première version : pénalité opp, frontières, postes
    "V0-sans-profondeur": dict(dfs=0.0),                    # contrôle : le biais de profondeur sert-il ?
    "V1": dict(tb=1),                                       # chemin critique (fin des connus contre fin des inconnus)
    "V2": dict(tb=1, abs=1, eng=1, pred=1, nav=1, nmin=0.0, nmax=4),   # plan partagé : engagements, contact prévu,
                                                            # messager, frontières couvertes laissées, mises à jour
    "V3": dict(tb=1, abs=1, eng=1, pred=1, nav=1, nmin=0.0, nmax=4, suiv=1),   # + suiveurs derrière les explorateurs
    "V4": dict(tb=1, abs=1, msg=0, eng=1, suiv=1, info=1, dfs=0.0),   # tout en pas : chemin critique, contact
                                                            # naturel prévu (pas de messager), engagements, suiveurs,
                                                            # frontières notées en temps (info / trajet)
    "V5": dict(tb=1, abs=1, msg=0, eng=1, suiv=1, relais=1),   # exploration d'abord : chemin critique, suiveurs, et
                                                            # l'explorateur qui porte confie son blessé au premier
                                                            # drone libre à portée (relais), puis retourne explorer
    "V6": dict(tb=1, loin=1.0),                             # V1 + loin d'abord (frontières lointaines en premier)
    "V7": dict(tb=1, loin=1.0, poche=1),                    # V6 + finir la pièce (petites poches à côté d'abord)
    "V8": dict(tb=1, loin=1.0, fmin=20),                    # V6 + petites frontières (1-2 cases) comptées si elles ouvrent
                                                            # sur au moins 20 cases d'inconnu, comme l'agent réel
    "V3-sans-filtre": dict(tb=1, abs=1, eng=1, pred=0, nav=1, nmin=0.0, nmax=4, suiv=1),   # contrôle : V3 sans laisser
                                                            # les frontières prévues couvertes par des absents
}
STABLE = "V8"     # version stable du modèle : celle à laquelle on compare (agent, nouvelles versions). docs/README.md
BOUNDS = dict(opp=(0, 2), wm=(0, 1.5), dfs=(0, 3), gs=(0, 12), sp=(40, 300), xc=(500, 5000), lost=(0, 600), hold=(10, 1200),
              pmin=(0, 600))
FICHIER = "debug_export/reference/ref_reglage.json"


def charger(fichier=None):
    """P0 complété par le fichier de réglages (par défaut celui de la recherche, s'il existe)."""
    f = fichier or (FICHIER if os.path.exists(FICHIER) else None)
    return dict(P0, **json.load(open(f))["p"]) if f else dict(P0)
