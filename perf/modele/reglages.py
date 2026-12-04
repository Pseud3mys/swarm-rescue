"""Réglages du modèle de référence (les mêmes sur toutes les cartes). Distances en px, durées en pas.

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
  les absents sont des porteurs disponibles quand l'information leur parviendra : lv x (distance du groupe à la base) / v0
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
          tb=0, r0=10.0, rw=50.0, lq=0.8, lv=1.0)
BOUNDS = dict(opp=(0, 2), wm=(0, 1.5), dfs=(0, 3), gs=(0, 12), sp=(40, 300), xc=(500, 5000), lost=(0, 600), hold=(10, 1200),
              pmin=(0, 600))
FICHIER = "debug_export/reference/ref_reglage.json"


def charger(fichier=None):
    """P0 complété par le fichier de réglages (par défaut celui de la recherche, s'il existe)."""
    f = fichier or (FICHIER if os.path.exists(FICHIER) else None)
    return dict(P0, **json.load(open(f))["p"]) if f else dict(P0)
