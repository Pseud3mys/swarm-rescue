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
Relais topologique (relais.py, V9) : exploration d'abord, les blessés remontent de croisement en croisement
  rt      1 : un blessé dont la branche est finie est porté au croisement pas fini le plus proche (premier ancêtre, dans
          l'arbre des chemins depuis la base, dont la branche a encore au moins umin cases pas vues) ; branche finie
          jusqu'à la base : à la base ; tout exploré (pour le groupe) : transport de V8 vers la base
  rmin    distance minimale (px) au croisement pour lancer un relais     rmax    drones en relais à la fois par groupe
  rlib    1 : les drones sans frontière ramènent à la base les blessés qui attendent (au lieu d'attendre la fin)
  rprox   > 0 : seul un drone à moins de rprox px du blessé (celui qui quitte la zone finie) le relaie ; personne ne
          traverse la carte pour un relais
  rmsg    1 : le blessé posé au croisement est un message « la branche d'où je viens est finie » : un drone qui le voit
          ajoute cette branche à sa carte (dans l'agent : un blessé posé contre le mur de l'entrée, à reconnaître)
  finir   1 : finir les pièces avant d'en sortir. L'exploration (relais topo) n'est finie que sans frontière (avant :
          moins de 30 cases inconnues, qui laissait un coin avec un blessé) ; un explorateur à moins de rfin px d'une
          frontière n'est pas pris pour un relais
  salles  1 : V10 (salles.py). Salles = découpage topologique de l'agent sur la vraie carte ; une salle est finie
          quand le groupe n'y a plus de case inconnue ni de rond à confirmer. On ne prend aucun blessé d'une salle pas
          finie ; branche finie : le drone qui en sort pose ses blessés au croisement suivant (contre le mur) ; retour
          à la base tout le temps par le transport de V8 (coût global, chemin critique) sur les blessés sortables
  rdiv    1 : relais topo : le blessé est porté jusqu'où la route du porteur (vers la frontière la plus proche du
          blessé) quitte la route du blessé vers la base, si c'est plus loin que le croisement (même trajet pour lui)
  rfin    px : un explorateur à moins de rfin d'une frontière n'est pas pris pour un relais ; < 0 : tant qu'une
          frontière est plus près de lui que le trajet du relais
  fbr     1 : finir sa branche avant d'en sortir : une branche est pas finie tant qu'elle contient une frontière ou un
          rond (relais, sans umin) ; une frontière hors de la plus petite branche pas finie du drone coûte le retour
          à faire plus tard (2 x profondeur de la plus loin laissée sous la racine, px)
  cdon    1 : une cible d'exploration donnée à un drone absent (sa dernière mission connue) n'est pas reprise
  fpb     px : bonus d'une frontière dans la salle où est le drone (finir sa salle avant d'en sortir ; avec salles)
  coh     rester groupés : une frontière à plus de 0,8 x la portée radio de tout coéquipier du groupe coûte coh x
          l'excès (px par px) ; sans effet en radio infinie
Position (exploration.suiveurs)
  suiv    un drone libre se place à recul px derrière l'explorateur qui a le plus d'inconnu devant lui (branche d'au
          moins smin cases) : il porte ce que l'explorateur trouve
Navette (navette.py)
  nav     0 / 1 ; ww : valeur d'un blessé orphelin porté à un drone qui peut le prendre (pas) ; wc : poids du trajet
          inutile évité (vers un faux front) ; nmin : gain net minimal ; nmax : navettes en route à la fois ;
          nwait : attente au point de rencontre au-delà du passage prévu
"""
import json

MAPS = ["MapMedium02+zones", "MapFinal_2025_26_01", "MapFinal_2025_26_02+zones", "MapFinal_2025_26_03"]
# Les valeurs d'opp, wm, dfs, gs, sp et pmin viennent de la recherche commune du 2026-12-04 (`cherche`, 4 cartes, radio
# 250). Elles vivaient dans debug_export/reference/ref_reglage.json, hors dépôt : tout est ici désormais.
P0 = dict(opp=1.6575518823671849, wm=0.5088698350877889, keep=60.0, dfs=0.8638634210261432, gs=0.1349156087513368, sp=127.94114016344496, conf=300.0, xc=1e9, lost=0.0, hold=400.0,
          link=150.0, pmin=449.99964392956105, own=0, oback=250.0, ohold=600.0, omarg=200.0,
          pred=0, ph=800.0, pq=0.8,
          nav=0, ww=600.0, wc=1.0, nmin=100.0, nmax=2, nwait=150.0,
          tb=0, r0=10.0, rw=50.0, lq=0.8, abs=0, msg=1, eng=0, suiv=0, smin=60, recul=150.0, info=0, relais=0, carte_parfaite=0, loin=0.0, lpt=0,
          poche=0, pmax=250, prange=400.0, pb=800.0, fmin=0, rt=0, umin=20, rmin=100.0, rmax=99, coh=0.0, rlib=0, rprox=0.0, rmsg=0, finir=0, rfin=300.0, salles=0, fpb=0.0, rdiv=0, fbr=0, cdon=0)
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
    "V9": dict(tb=1, loin=1.0, fmin=20, rt=1),             # V8 + relais topologique (2026-12-09, essai) : exploration
                                                            # d'abord, blessés relayés au croisement pas fini le plus
                                                            # proche, à la base seulement quand tout est exploré
    "V9g": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0),   # V9 + rester groupés (radio 250)
    "V9b": dict(tb=1, loin=1.0, fmin=20, rt=1, rlib=1),    # V9 + les drones sans frontière ramènent les blessés qui
                                                            # attendent, sans attendre la fin de l'exploration
    "V9bg": dict(tb=1, loin=1.0, fmin=20, rt=1, rlib=1, coh=1.0),   # V9b + rester groupés
    "V9m": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1),   # V9g, mais c'est le drone qui quitte
                                                            # la zone finie qui emporte ses blessés au croisement, et le
                                                            # blessé posé dit aux drones qui passent que la branche est finie
    "V9f": dict(tb=1, loin=1.0, fmin=20, rt=1, finir=1),   # V9 + finir les pièces avant d'en sortir
    "V9mf": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1),   # V9m + finir les pièces
    "V9mf2": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1),   # V9mf + le
                                                            # plus long d'abord + les drones libres ramènent (2026-12-10)
    "V9mf3": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, rdiv=1),   # V9mf2
                                                            # + dépose là où la route du porteur quitte celle du blessé
    "V11a": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, fbr=1),   # V9mf2 + finir sa branche
    "V11c": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, fbr=2),   # V11a, la branche = la salle
    "V11d": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, rfin=-1.0),   # V9mf2, explorateur retenu
                                                            # tant qu'une frontière est plus près que le relais
    "V11e": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, rfin=-1.0, cdon=1),   # V11d + cdon
    "V11b": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, cdon=1),  # V9mf2 + cible donnée pas reprise
    "V11": dict(tb=1, loin=1.0, fmin=20, rt=1, coh=1.0, rprox=400.0, rmsg=1, finir=1, lpt=1, rlib=1, fbr=1, cdon=1),   # les deux (2026-12-10)
    "V10": dict(tb=1, loin=1.0, fmin=20, salles=1, coh=1.0, rprox=400.0, rmsg=1, fpb=200.0),   # ARCHIVÉE (2026-12-10) :
                                                            # salles fermées, relais par celui qui sort, retour par le coût
                                                            # global ; la prévision de fin d'exploration est biaisée et
                                                            # utilise la taille de la vraie carte (ETAT.md, « V10 »)
    "V3-sans-filtre": dict(tb=1, abs=1, eng=1, pred=0, nav=1, nmin=0.0, nmax=4, suiv=1),   # contrôle : V3 sans laisser
                                                            # les frontières prévues couvertes par des absents
}
STABLE = "V8"     # version stable du modèle : celle à laquelle on compare (agent, nouvelles versions). docs/ESSAIM_ETAT.md
BOUNDS = dict(opp=(0, 2), wm=(0, 1.5), dfs=(0, 3), gs=(0, 12), sp=(40, 300), xc=(500, 5000), lost=(0, 600), hold=(10, 1200),
              pmin=(0, 600))
FICHIER = "debug_export/reference/ref_reglage.json"     # sortie de `cherche` ; jamais relu sans --p


def charger(fichier=None):
    """Les réglages du dépôt (P0) ; avec un fichier (.json avec la clé p, --p), complétés par lui."""
    return dict(P0, **json.load(open(fichier))["p"]) if fichier else dict(P0)
