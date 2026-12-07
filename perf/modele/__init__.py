"""MODÈLE RÉEL de l'essaim (ancien nom : modèle de référence), SANS simulateur (lancement : python perf/modele_ref.py ..., voir modele/cli.py).

Même monde que perf/reference.py : vrais murs, lidar 300 px, sémantique 130 px, vitesses mesurées, trajectoires parfaites,
pas de bouchons. Mêmes informations que l'agent : carte inconnue, blessés à découvrir, radio 250 px (chaque groupe relié
met tout en commun), zone mortelle inconnue jusqu'au premier mort (alors connue de tous, sans vérification).

Fichiers, dans l'ordre d'une décision :
  monde.py        la carte (Arena + distances en cache), distances, chemins, score, journal pour perf/compare_runs.py
  reglages.py     réglages par défaut (P0), bornes de la recherche, cartes
  partie.py       l'état d'une partie et la boucle : capteurs, radio (mise en commun), déplacements, mort
  decision.py     une décision de groupe : navettes revenues -> transport -> exploration -> navettes -> postes
  transport.py    1. ordonnancement des blessés sur les drones (disponibilités, longs d'abord, déplacements, échanges)
  exploration.py  2. frontières, affectation hongroise en profondeur ; 3. postes
  prediction.py   ce que font et voient les coéquipiers hors contact (leur règle rejouée depuis leur dernier état connu)
  navette.py      un drone libre va porter les nouvelles à un coéquipier hors contact quand ça vaut le détour
  dessin.py       vidéo aux couleurs du debug
  cli.py          commandes : compare, cherche, video, log
"""
import os
import sys

_PERF = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PERF not in sys.path:
    sys.path.insert(0, _PERF)

from .reglages import P0  # noqa: E402,F401
